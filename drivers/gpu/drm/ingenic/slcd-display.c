// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * X1000 SLCD display protocol: typed sequence parsing/execution and the
 * PIO command/frame helpers.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/limits.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "slcd-private.h"

#define INGENIC_SLCD_SEQ_MAX_STEPS		4096
#define INGENIC_SLCD_SEQ_MAX_DELAY_MS		1000
#define INGENIC_SLCD_SEQ_MAX_TOTAL_DELAY_MS	5000

/* 24-bit RGB payload mask for XRGB8888 source pixels. */
#define INGENIC_SLCD_RGB_MASK			0x00ffffff

/* Panel memory-write command (0x2c opcode on both byte lanes). */
#define INGENIC_SLCD_PIO_CMD_MEMWRITE		0x2c2c

void ingenic_slcd_sequence_free(struct ingenic_slcd_sequence *seq)
{
	kfree(seq->steps);
	seq->steps = NULL;
	seq->count = 0;
}

int ingenic_slcd_sequence_parse(struct device *dev, const char *prop,
				struct ingenic_slcd_sequence *seq)
{
	struct ingenic_slcd_seq_step *steps;
	unsigned int total_delay = 0;
	unsigned int i;
	u32 *values;
	int count;
	int ret;

	memset(seq, 0, sizeof(*seq));

	if (!device_property_present(dev, prop)) {
		return 0;
	}

	count = device_property_count_u32(dev, prop);
	if (count < 0) {
		return dev_err_probe(dev, count, "%s: invalid cell count\n",
				     prop);
	}
	if (!count) {
		return 0;
	}
	if (count % 2) {
		return dev_err_probe(dev, -EINVAL,
				     "%s: odd cell count %d\n", prop, count);
	}
	if (count / 2 > INGENIC_SLCD_SEQ_MAX_STEPS) {
		return dev_err_probe(dev, -E2BIG,
				     "%s: too many records\n", prop);
	}

	values = kmalloc_array(count, sizeof(*values), GFP_KERNEL);
	if (!values) {
		return -ENOMEM;
	}

	ret = device_property_read_u32_array(dev, prop, values, count);
	if (ret) {
		dev_err(dev, "%s: cannot read sequence\n", prop);
		goto out_free_values;
	}

	steps = kmalloc_array(count / 2, sizeof(*steps), GFP_KERNEL);
	if (!steps) {
		ret = -ENOMEM;
		goto out_free_values;
	}

	for (i = 0; i < count; i += 2) {
		struct ingenic_slcd_seq_step *step = &steps[i / 2];
		u32 type = values[i];
		u32 value = values[i + 1];

		switch (type) {
		case INGENIC_SLCD_SEQ_COMMAND16:
		case INGENIC_SLCD_SEQ_DATA16: {
			if (value > U16_MAX) {
				dev_err(dev,
					"%s: record %u: 16-bit value 0x%x is too large\n",
					prop, i / 2, value);
				ret = -EINVAL;
				goto out_free_steps;
			}
			if (type == INGENIC_SLCD_SEQ_COMMAND16) {
				step->op = INGENIC_SLCD_STEP_CMD16;
			} else {
				step->op = INGENIC_SLCD_STEP_DATA16;
			}
			break;
		}
		case INGENIC_SLCD_SEQ_DELAY_MS: {
			step->op = INGENIC_SLCD_STEP_DELAY_MS;
			if (value > INGENIC_SLCD_SEQ_MAX_DELAY_MS) {
				dev_err(dev,
					"%s: record %u: delay %u exceeds %u ms\n",
					prop, i / 2, value,
					INGENIC_SLCD_SEQ_MAX_DELAY_MS);
				ret = -EINVAL;
				goto out_free_steps;
			}
			total_delay += value;
			if (total_delay > INGENIC_SLCD_SEQ_MAX_TOTAL_DELAY_MS) {
				dev_err(dev, "%s: total delay exceeds %u ms\n",
					prop,
					INGENIC_SLCD_SEQ_MAX_TOTAL_DELAY_MS);
				ret = -EINVAL;
				goto out_free_steps;
			}
			break;
		}
		default: {
			dev_err(dev, "%s: record %u: invalid opcode %u\n",
				prop, i / 2, type);
			ret = -EINVAL;
			goto out_free_steps;
		}
		}

		step->value = value;
	}

	seq->steps = steps;
	seq->count = count / 2;
	kfree(values);
	return 0;

out_free_steps:
	kfree(steps);
out_free_values:
	kfree(values);
	return ret;
}

int ingenic_slcd_sequence_execute(struct ingenic_slcd_drm *priv,
				  const struct ingenic_slcd_sequence *seq)
{
	unsigned int i;

	if (!seq->count) {
		return 0;
	}

	ingenic_slcd_set_pio_mode(priv);

	for (i = 0; i < seq->count; i++) {
		const struct ingenic_slcd_seq_step *step = &seq->steps[i];

		switch (step->op) {
		case INGENIC_SLCD_STEP_CMD16: {
			ingenic_slcd_pio_write_command(priv, step->value);
			x1000_slcdc_debug(priv->dev, "command: %x\n",
					  step->value);
			break;
		}
		case INGENIC_SLCD_STEP_DATA16: {
			ingenic_slcd_pio_write_data(priv, step->value);
			x1000_slcdc_debug(priv->dev, "data: %x\n",
					  step->value);
			break;
		}
		case INGENIC_SLCD_STEP_DELAY_MS: {
			x1000_slcdc_debug(priv->dev, "sleep: %x\n",
					  step->value);
			msleep(step->value);
			break;
		}
		default: {
			return -EINVAL;
		}
		}
	}

	return 0;
}

void ingenic_slcd_reset_panel(struct ingenic_slcd_drm *priv)
{
	struct ingenic_slcd_display *disp = &priv->disp;

	if (disp->gpio_rd) {
		gpiod_set_value_cansleep(disp->gpio_rd, 1);
	}

	if (!disp->gpio_reset) {
		return;
	}

	x1000_slcdc_debug(priv->dev, "resetting panel...\n");

	/* Panel reset timing taken from the vendor sequence. */
	gpiod_set_value_cansleep(disp->gpio_reset, 1);
	msleep(50);
	gpiod_set_value_cansleep(disp->gpio_reset, 0);
	msleep(120);
}

static void ingenic_slcd_pio_set_window(struct ingenic_slcd_drm *priv)
{
	u16 x2 = priv->disp.width - 1;
	u16 y2 = priv->disp.height - 1;

	/* Panel-specific window setup command sequence. */
	ingenic_slcd_pio_write_command(priv, 0xbc00);
	ingenic_slcd_pio_write_data(priv, 0x0400);
	ingenic_slcd_pio_write_command(priv, 0xbd00);
	ingenic_slcd_pio_write_data(priv, 0x0000);
	ingenic_slcd_pio_write_command(priv, 0x2a00);
	ingenic_slcd_pio_write_data(priv, 0x0000);
	ingenic_slcd_pio_write_data(priv, x2);

	ingenic_slcd_pio_write_command(priv, 0xbc00);
	ingenic_slcd_pio_write_data(priv, 0x0400);
	ingenic_slcd_pio_write_command(priv, 0xbd00);
	ingenic_slcd_pio_write_data(priv, 0x0000);
	ingenic_slcd_pio_write_command(priv, 0x2b00);
	ingenic_slcd_pio_write_data(priv, 0x0000);
	ingenic_slcd_pio_write_data(priv, y2);
}

int ingenic_slcd_pio_fill(struct ingenic_slcd_drm *priv, u32 color)
{
	struct ingenic_slcd_runtime_data *rt = &priv->rt_data;
	unsigned int pixels;
	unsigned int i;
	u32 rgb = color & INGENIC_SLCD_RGB_MASK;
	int ret = 0;

	mutex_lock(&priv->tx_lock);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	ingenic_slcd_poll_busy_timeout(priv);

	rt->in_dma_mode = false;
	ingenic_slcd_set_pio_mode(priv);
	ingenic_slcd_pio_set_window(priv);
	ingenic_slcd_pio_write_command(priv, INGENIC_SLCD_PIO_CMD_MEMWRITE);
	pixels = (unsigned int)priv->disp.width * priv->disp.height;
	for (i = 0; i < pixels; i++) {
		if (ingenic_slcd_pio_write_data_fast(priv, rgb)) {
			ret = -ETIMEDOUT;
			break;
		}
	}
	if (!ret) {
		ret = ingenic_slcd_poll_busy_timeout(priv);
	}

	mutex_unlock(&priv->tx_lock);
	return ret;
}

int ingenic_slcd_pio_frame(struct ingenic_slcd_drm *priv)
{
	const u32 *src = priv->frame_cpu;
	unsigned int i;
	int ret = 0;

	mutex_lock(&priv->tx_lock);

	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMASTART | JZ_SLCD_MCTRL_DMATXEN, 0);
	regmap_update_bits(priv->map, JZ_REG_SLCD_MCTRL,
			   JZ_SLCD_MCTRL_DMAMODE, JZ_SLCD_MCTRL_DMAMODE);
	ingenic_slcd_poll_busy_timeout(priv);

	priv->rt_data.in_dma_mode = false;
	ingenic_slcd_set_pio_mode(priv);
	ingenic_slcd_pio_set_window(priv);

	ingenic_slcd_pio_write_command(priv, INGENIC_SLCD_PIO_CMD_MEMWRITE);
	{
		unsigned int W = priv->disp.width;
		unsigned int H = priv->disp.height;
		unsigned int rot = priv->disp.pio_rotation % 360;
		unsigned int ow = (rot == 90 || rot == 270) ? H : W;
		unsigned int oh = (rot == 90 || rot == 270) ? W : H;

		for (i = 0; i < ow * oh; i++) {
			unsigned int ox = i % ow;
			unsigned int oy = i / ow;
			unsigned int sx, sy;
			u32 p;

			switch (rot) {
			case 90: {
				sx = oy;
				sy = H - 1 - ox;
				break;
			}
			case 180: {
				sx = W - 1 - ox;
				sy = H - 1 - oy;
				break;
			}
			case 270: {
				sx = W - 1 - oy;
				sy = ox;
				break;
			}
			default: {
				sx = ox;
				sy = oy;
				break;
			}
			}
			p = src[sy * W + sx] & INGENIC_SLCD_RGB_MASK;
			if (ingenic_slcd_pio_write_data_fast(priv, p)) {
				ret = -ETIMEDOUT;
				break;
			}
		}
	}
	if (!ret) {
		ret = ingenic_slcd_poll_busy_timeout(priv);
	}

	mutex_unlock(&priv->tx_lock);
	return ret;
}
