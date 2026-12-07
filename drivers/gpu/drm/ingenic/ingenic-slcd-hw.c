// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * X1000 SLCD hardware transport: register access, PIO, descriptors, DMA
 * ownership and completion.
 */

#include <linux/regmap.h>

#include "slcd-private.h"

/* PIO/DMA busy-wait timing, in microseconds. */
#define SLCD_BUSY_POLL_US		1
#define SLCD_BUSY_TIMEOUT_US		(200 * USEC_PER_MSEC)
#define SLCD_START_POLL_US		100
#define SLCD_START_TIMEOUT_US		(500 * USEC_PER_MSEC)
#define SLCD_QD_POLL_US			200
#define SLCD_QD_TIMEOUT_US		USEC_PER_SEC
#define SLCD_EOF_POLL_US		50
#define SLCD_EOF_TIMEOUT_US		(50 * USEC_PER_MSEC)

/* Default PIO clock when the device tree does not provide one. */
#define SLCD_DEFAULT_PIO_CLOCK_HZ	4687500

/* Iteration cap for the direct-MMIO PIO write busy-wait. */
#define SLCD_PIO_BUSY_ITERATIONS	1000000

/* Byte-order conversions from the ingenic,sequence-format property. */
#define SLCD_SEQ_FMT_16BIT_BE		1
#define SLCD_SEQ_FMT_16BIT_LE		2

/* Two 16-bit pixels are packed into one 32-bit DMA word. */
#define SLCD_16BPP_PIXELS_PER_WORD	2

/* 0x2c (write memory start) repeated across a 32-bit command word. */
#define SLCD_DMA_WRITE_MEM_CMD		0x2c2c2c2c

void ingenic_slcd_quick_enable(struct ingenic_slcd_drm *priv)
{
	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL, JZ_LCD_CTRL_ENABLE,
			   JZ_LCD_CTRL_ENABLE);
}

void ingenic_slcd_quick_disable(struct ingenic_slcd_drm *priv)
{
	regmap_update_bits(priv->map, JZ_REG_LCD_CTRL, JZ_LCD_CTRL_ENABLE, 0);
}

int ingenic_slcd_poll_busy_timeout(struct ingenic_slcd_drm *priv)
{
	u32 var;

	return regmap_read_poll_timeout(priv->map, JZ_REG_SLCD_MSTATE, var,
					(var & JZ_SLCD_MSTATE_BUSY) == 0,
					SLCD_BUSY_POLL_US,
					SLCD_BUSY_TIMEOUT_US);
}

int ingenic_slcd_poll_busy(struct ingenic_slcd_drm *priv)
{
	int ret = ingenic_slcd_poll_busy_timeout(priv);

	if (ret) {
		dev_warn_ratelimited(priv->dev,
				     "SLCD busy wait timed out\n");
	}

	return ret;
}

static int ingenic_slcd_wait_start_clear(struct ingenic_slcd_drm *priv)
{
	u32 var;

	return regmap_read_poll_timeout(priv->map, JZ_REG_SLCD_MCTRL, var,
					(var & JZ_SLCD_MCTRL_DMASTART) == 0,
					SLCD_START_POLL_US,
					SLCD_START_TIMEOUT_US);
}

static void ingenic_slcd_poll_disable(struct ingenic_slcd_drm *priv)
{
	u32 var;

	regmap_read_poll_timeout(priv->map, JZ_REG_LCD_STATE, var,
				 var & JZ_LCD_STATE_QD,
				 SLCD_QD_POLL_US, SLCD_QD_TIMEOUT_US);

	regmap_update_bits(priv->map, JZ_REG_LCD_STATE, JZ_LCD_STATE_QD, 0);
}

void ingenic_slcd_pio_write_command(struct ingenic_slcd_drm *priv, u16 cmd)
{
	u8 sf = priv->disp.sequence_format;
	u32 reg;

	/* cmd = cpu_to_be16(cmd); */

	/* Commands are tagged with bit 30 in MDATA; data writes are not. */
	if (sf == SLCD_SEQ_FMT_16BIT_BE) {
		ingenic_slcd_poll_busy(priv);
		reg = ((cmd >> 8) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
		ingenic_slcd_poll_busy(priv);
		reg = ((cmd >> 0) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
	} else if (sf == SLCD_SEQ_FMT_16BIT_LE) {
		ingenic_slcd_poll_busy(priv);
		reg = ((cmd >> 0) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
		ingenic_slcd_poll_busy(priv);
		reg = ((cmd >> 8) & 0xff) | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
	} else {
		ingenic_slcd_poll_busy(priv);
		reg = cmd | (1 << 30);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, reg);
	}
}

void ingenic_slcd_pio_write_data(struct ingenic_slcd_drm *priv, u16 dat)
{
	u8 sf = priv->disp.sequence_format;

	if (sf == SLCD_SEQ_FMT_16BIT_BE) {
		ingenic_slcd_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA,
			     ((dat >> 8) & 0xff));
		ingenic_slcd_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA,
			     ((dat >> 0) & 0xff));
	} else if (sf == SLCD_SEQ_FMT_16BIT_LE) {
		ingenic_slcd_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA,
			     ((dat >> 0) & 0xff));
		ingenic_slcd_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA,
			     ((dat >> 8) & 0xff));
	} else {
		ingenic_slcd_poll_busy(priv);
		regmap_write(priv->map, JZ_REG_SLCD_MDATA, dat);
	}
}

int ingenic_slcd_pio_write_data_fast(struct ingenic_slcd_drm *priv, u32 dat)
{
	unsigned int timeout = SLCD_PIO_BUSY_ITERATIONS;

	while (readl(priv->base + JZ_REG_SLCD_MSTATE) & JZ_SLCD_MSTATE_BUSY) {
		if (!--timeout) {
			return -ETIMEDOUT;
		}
		cpu_relax();
	}
	writel(dat, priv->base + JZ_REG_SLCD_MDATA);
	return 0;
}

void ingenic_slcd_set_clock_rate(struct ingenic_slcd_drm *priv,
				 unsigned long rate, const char *what)
{
	int ret = clk_set_rate(priv->clk_lcd, rate);

	if (ret) {
		dev_warn_ratelimited(priv->dev,
				     "failed to set %s clock: %d\n", what, ret);
	}
}

void ingenic_slcd_set_pio_mode(struct ingenic_slcd_drm *priv)
{
	unsigned long rate;

	/*
	 * Reduce clock speed when PIO mode.
	 * See the comments in ingenic_slcd_configure_hardware() for reason.
	 */
	rate = priv->disp.pio_clock_hz;
	if (!rate) {
		rate = SLCD_DEFAULT_PIO_CLOCK_HZ;
	}
	ingenic_slcd_set_clock_rate(priv, rate, "PIO");

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_NOT_USE_TE |
			   JZ_SLCD_MCTRL_GATE_MASK,
			   JZ_SLCD_MCTRL_NOT_USE_TE);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW,
			   JZ_SLCD_MCFGNEW_DTIMES_MASK |
			   JZ_SLCD_MCFGNEW_FMT_CONV,
			   JZ_SLCD_MCFGNEW_DTIMES_1 |
			   JZ_SLCD_MCFGNEW_FMT_CONV);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMATXEN,
			   JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMATXEN);
	if (priv->disp.bus_speed_advantage) {
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_FAST_MODE,
				   JZ_SLCD_MCTRL_FAST_MODE);
	}

	priv->rt_data.in_dma_mode = false;
}

static void ingenic_slcd_set_dma_mode(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_runtime_data *rt_data = &priv->rt_data;

	if (rt_data->in_dma_mode) {
		return;
	}

	ingenic_slcd_poll_busy(priv);

	/*
	 * Peripheral clock speed is double of bus speed.
	 * See X1000_PM.pdf p.87.
	 */
	ingenic_slcd_set_clock_rate(priv, priv->disp.bus_clock_hz * 2, "DMA");

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_NOT_USE_TE,
			   priv->disp.use_te ? 0 : JZ_SLCD_MCTRL_NOT_USE_TE);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW,
			   JZ_SLCD_MCFGNEW_DTIMES_MASK |
			   JZ_SLCD_MCFGNEW_FMT_CONV, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW,
			   JZ_SLCD_MCFGNEW_DTIMES_MASK |
			   JZ_SLCD_MCFGNEW_FMT_CONV,
			   rt_data->dtimes_dma | JZ_SLCD_MCFGNEW_FMT_CONV);

	rt_data->in_dma_mode = true;
}

void ingenic_slcd_configure_hwdesc(struct ingenic_slcd_drm *priv)
{
	struct ingenic_dma_hwdescs *dma_hwdescs = priv->dma_hwdescs;
	struct ingenic_dma_hwdesc *hd = &dma_hwdescs->hwdesc[0];
	struct ingenic_slcd_display *disp = &priv->disp;
	u32 write_cmd;
	/*
	 * 0x05000000 is an undocumented stock cpos value from the vendor
	 * DMA chain.
	 */
	u32 cpos_dd = (disp->bpp_vram == 32 ? JZ_LCD_CPOS_BPP_18_24 :
					      JZ_LCD_CPOS_BPP_15_16) |
		      0x05000000;
	u32 descsize_dd = (0xffu << JZ_LCD_DESSIZE_ALPHA_OFFSET) |
			  (disp->width - 1) |
			  ((disp->height - 1) << JZ_LCD_DESSIZE_HEIGHT_OFFSET);
	u32 len = disp->width * disp->height;
	u16 sf = disp->sequence_format;

	/* This magic comes from Ingenic folks; needs revisit. */
	if (priv->disp.bpp_vram == 16) {
		len = DIV_ROUND_UP(len, SLCD_16BPP_PIXELS_PER_WORD);
	}

	write_cmd = disp->write_cmd;

	if (sf == SLCD_SEQ_FMT_16BIT_BE) {
		write_cmd = (u16)be16_to_cpu((__force __be16)(u16)write_cmd);
		hd[0].cpos = 2;
	} else if (sf == SLCD_SEQ_FMT_16BIT_LE) {
		hd[0].cpos = 2;
	} else {
		/*
		 * Live stock jzfb chain: command descriptor has cpos/CNUM=1
		 * and cmd=0x24000001, so the DMA chain itself emits the
		 * 0x2C2C2C2C write-memory command before the pixel data.
		 */
		hd[0].cpos = 1;
		write_cmd = SLCD_DMA_WRITE_MEM_CMD;
	}

	dma_hwdescs->command[0] = write_cmd;

	/* Descriptor IDs are stock-jzfb compatibility tags. */
	hd[0].next = dma_hwdesc_addr(priv, 1);
	hd[0].addr = dma_command_addr(priv, 0);
	hd[0].id = 0x00da0da2;
	hd[0].cmd = 0x24000001;
	hd[0].offsize = 0;
	hd[0].pagewidth = 0;

	hd[1].next = dma_hwdesc_addr(priv, 2);
	hd[1].addr = 0;
	hd[1].id = 0x00da0da0;
	hd[1].cmd = JZ_LCD_CMD_FRM_ENABLE | JZ_LCD_CMD_EOF_IRQ | len;
	hd[1].offsize = 0;
	hd[1].pagewidth = 0;
	hd[1].cpos = cpos_dd;
	hd[1].descsize = descsize_dd;

	/*
	 * Stock U-Boot sends the 0x2C command once, then loops
	 * data -> null -> data -> null.
	 */
	hd[2].next = dma_hwdesc_addr(priv, 1);
	hd[2].addr = 0;
	hd[2].id = 0x00da0da1;
	hd[2].cmd = JZ_LCD_CMD_IS_CMD | JZ_LCD_CMD_FRM_ENABLE;
	hd[2].offsize = 0;
	hd[2].pagewidth = 0;
	hd[2].cpos = 0;
	hd[2].descsize = 0;
}

void ingenic_slcd_update_hwdesc_fb_phys(struct ingenic_slcd_drm *priv,
					dma_addr_t fb_phys)
{
	priv->dma_hwdescs->hwdesc[1].addr = fb_phys;
}

void ingenic_slcd_dma_pause(struct ingenic_slcd_drm *priv)
{
	/*
	 * Set DMAMODE to 1 (stop when one descriptor finished), then clear
	 * DMASTART and DMATXEN.
	 */
	u32 mask = JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMASTART |
		   JZ_SLCD_MCTRL_DMATXEN;
	u32 val = JZ_SLCD_MCTRL_DMAMODE;

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL, mask, val);
	ingenic_slcd_poll_busy(priv);
	priv->rt_data.dma_running = false;
}

static int ingenic_slcd_wait_eof(struct ingenic_slcd_drm *priv)
{
	u32 var;

	return regmap_read_poll_timeout(priv->map, JZ_REG_LCD_STATE, var,
					var & JZ_LCD_STATE_EOF_IRQ,
					SLCD_EOF_POLL_US,
					SLCD_EOF_TIMEOUT_US);
}

int ingenic_slcd_run_transaction(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;
	u32 state;
	u64 t_start = 0;
	unsigned long stat_flags;
	int ret;

	mutex_lock(&priv->tx_lock);

	/*
	 * Any register access requires the SLCD clock; clear a previous
	 * automatic idle gate before touching the controller.
	 */
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_GATE_MASK, 0);

	/* 1. Freeze the inherited/previous transfer. */
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	ret = ingenic_slcd_poll_busy_timeout(priv);
	if (ret) {
		dev_err(priv->dev, "tx: pre-idle timeout\n");
		goto out_stop;
	}
	rt->dma_running = false;

	/*
	 * 2/3. Stock model: do not replay the PIO window/0x2C preparation
	 * here. The stock jzfb_pan_display only does MCTRL |= 6 on the
	 * existing chain; the bridge state comes from the U-Boot init.
	 * Enter DMA mode and load our descriptors once.
	 */
	rt->in_dma_mode = false;
	ingenic_slcd_set_dma_mode(priv);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	ingenic_slcd_quick_disable(priv);
	ingenic_slcd_poll_disable(priv);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCFG_NEW,
			   JZ_SLCD_MCFGNEW_DTIMES_MASK | JZ_SLCD_MCFGNEW_FMT_CONV,
			   rt->dtimes_dma | JZ_SLCD_MCFGNEW_FMT_CONV);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_NOT_USE_TE, JZ_SLCD_MCTRL_NOT_USE_TE);

	/*
	 * 4. Rockbox start order: MODE|START, wait BUSY, TX_EN, DA0,
	 * ENABLE.
	 */
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMASTART,
			   JZ_SLCD_MCTRL_DMAMODE | JZ_SLCD_MCTRL_DMASTART);
	ret = ingenic_slcd_poll_busy_timeout(priv);
	if (ret) {
		dev_err(priv->dev, "tx: start BUSY timeout\n");
		goto out_stop;
	}
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMATXEN, JZ_SLCD_MCTRL_DMATXEN);
	regmap_write(priv->map, JZ_REG_LCD_STATE, 0);
	regmap_write(priv->map, JZ_REG_LCD_DA0, dma_hwdesc_addr(priv, 0));
	dma_wmb();
	ingenic_slcd_quick_enable(priv);
	t_start = ktime_get_ns();

	/*
	 * A stale EOF means the pre-start clear did not latch; the poll
	 * below would then return immediately and prove nothing.
	 */
	regmap_read(priv->map, JZ_REG_LCD_STATE, &state);
	if (state & JZ_LCD_STATE_EOF_IRQ) {
		spin_lock_irqsave(&rt->stat_lock, stat_flags);
		rt->stat_eof_early++;
		spin_unlock_irqrestore(&rt->stat_lock, stat_flags);
	}

	/* 5. Wait for the frame and its bus traffic to drain. */
	ret = ingenic_slcd_wait_start_clear(priv);
	if (ret) {
		dev_err(priv->dev, "tx: DMASTART never cleared\n");
		goto out_stop;
	}

	/*
	 * DMASTART is a single-mode restart control, not a frame fence.
	 * When enabled, also require a freshly latched pixel-frame EOF.
	 */
	if (rt->completion_mode) {
		ret = ingenic_slcd_wait_eof(priv);
		if (ret) {
			spin_lock_irqsave(&rt->stat_lock, stat_flags);
			rt->stat_eof_timeouts++;
			spin_unlock_irqrestore(&rt->stat_lock, stat_flags);
			dev_warn_once(priv->dev,
				      "tx: pixel EOF timeout, falling back to drain\n");
		} else {
			u32 eof_us = (u32)(ktime_get_ns() - t_start) /
				     NSEC_PER_USEC;

			spin_lock_irqsave(&rt->stat_lock, stat_flags);
			rt->stat_eof_ok++;
			rt->stat_eof_us = eof_us;
			spin_unlock_irqrestore(&rt->stat_lock, stat_flags);
		}
	}

	ret = ingenic_slcd_poll_busy_timeout(priv);
	if (ret) {
		dev_err(priv->dev, "tx: post-frame drain timeout\n");
		goto out_stop;
	}

	rt->dma_running = true;
	rt->tx_owned = true;
	if (rt->idle_gate) {
		regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
				   JZ_SLCD_MCTRL_GATE_MASK,
				   JZ_SLCD_MCTRL_GATE_MASK);
	}
	mutex_unlock(&priv->tx_lock);
	return 0;

out_stop:
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	rt->tx_owned = false;
	dev_err(priv->dev, "tx: aborted, engine stopped\n");
	mutex_unlock(&priv->tx_lock);
	return ret;
}

void ingenic_slcd_controller_enable(struct ingenic_slcd_drm *priv)
{
	u32 da0 = priv->dma_hwdescs_phys;

	ingenic_slcd_poll_busy(priv);
	/*
	 * Always start with the command descriptor: the X1000 DMA engine
	 * requires the chain's first descriptor to be a command.
	 */
	regmap_write(priv->map, JZ_REG_LCD_DA0, da0);
	ingenic_slcd_quick_enable(priv);
}

void ingenic_slcd_controller_disable(struct ingenic_slcd_drm *priv)
{
	ingenic_slcd_dma_pause(priv);
	ingenic_slcd_quick_disable(priv);
	ingenic_slcd_poll_disable(priv);
}

irqreturn_t ingenic_slcd_irq_handler(int irq, void *arg)
{
	struct ingenic_slcd_drm *priv = drm_device_get_priv(arg);
	static u64 last_time;
	u64 now_time;
	unsigned int state;

	regmap_read(priv->map, JZ_REG_LCD_STATE, &state);

	regmap_update_bits(priv->map, JZ_REG_LCD_STATE,
			   JZ_LCD_STATE_EOF_IRQ, 0);

	if (state & JZ_LCD_STATE_EOF_IRQ) {
		now_time = ktime_get_ns();
		x1000_slcdc_debug(priv->dev, "EOF, %llu ns\n",
				  now_time - last_time);
		last_time = now_time;
		drm_crtc_handle_vblank(&priv->pipe.crtc);
	}

	return IRQ_HANDLED;
}
