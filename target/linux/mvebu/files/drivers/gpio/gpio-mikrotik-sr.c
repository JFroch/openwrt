// SPDX-License-Identifier: GPL-2.0-only
// SPI shift register chain of MikroTik CRS3xx switches
//
// 74HC595 style output registers and parallel-in registers share one SPI
// chip select: every transfer shifts the outputs out and the inputs in; the
// rising edge of the chip select latches the outputs. One byte each on the
// CRS326-24G-2S+ (SFP TX_DISABLE, SFP I2C mux / SFP status), two on the
// CRS305-1G-4S+ (DT property "registers-number", default 1).
//
// With n registers, GPIO lines 0..8n-1 are the outputs and 8n..16n-1 the
// inputs (read with a transfer that rewrites the current output state). The
// first byte on the wire carries the highest lines.
//
// Copyright (C) 2026 Jan Froch

#include <linux/bits.h>
#include <linux/gpio/driver.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/spi/spi.h>

#define SR_MAX_REGS	4

struct mikrotik_sr {
	struct spi_device *spi;
	struct gpio_chip gc;
	struct mutex lock;	/* outputs and the transfer buffers */
	unsigned int nregs;
	u32 out;		/* output lines, bit n = line n */
	u8 tx[SR_MAX_REGS] ____cacheline_aligned;
	u8 rx[SR_MAX_REGS];
};

/* one full duplex transfer: write the outputs, sample the inputs */
static int mikrotik_sr_xfer(struct mikrotik_sr *sr, u32 *in)
{
	struct spi_transfer t = {
		.tx_buf = sr->tx,
		.rx_buf = sr->rx,
		.len = sr->nregs,
	};
	unsigned int i, last = sr->nregs - 1;
	int ret;

	for (i = 0; i < sr->nregs; i++)
		sr->tx[i] = sr->out >> (8 * (last - i));
	ret = spi_sync_transfer(sr->spi, &t, 1);
	if (ret || !in)
		return ret;
	*in = 0;
	for (i = 0; i < sr->nregs; i++)
		*in |= (u32)sr->rx[i] << (8 * (last - i));
	return 0;
}

static int mikrotik_sr_get(struct gpio_chip *gc, unsigned int offset)
{
	struct mikrotik_sr *sr = gpiochip_get_data(gc);
	unsigned int nout = 8 * sr->nregs;
	u32 in;
	int ret;

	mutex_lock(&sr->lock);
	if (offset < nout) {
		ret = !!(sr->out & BIT(offset));
	} else {
		ret = mikrotik_sr_xfer(sr, &in);
		if (!ret)
			ret = !!(in & BIT(offset - nout));
	}
	mutex_unlock(&sr->lock);

	return ret;
}

static int mikrotik_sr_set(struct gpio_chip *gc, unsigned int offset,
			   int value)
{
	struct mikrotik_sr *sr = gpiochip_get_data(gc);
	int ret;

	if (offset >= 8 * sr->nregs)
		return -EINVAL;

	mutex_lock(&sr->lock);
	if (value)
		sr->out |= BIT(offset);
	else
		sr->out &= ~BIT(offset);
	ret = mikrotik_sr_xfer(sr, NULL);
	mutex_unlock(&sr->lock);

	return ret;
}

static int mikrotik_sr_get_direction(struct gpio_chip *gc,
				     unsigned int offset)
{
	struct mikrotik_sr *sr = gpiochip_get_data(gc);

	return offset < 8 * sr->nregs ? GPIO_LINE_DIRECTION_OUT :
					GPIO_LINE_DIRECTION_IN;
}

static int mikrotik_sr_direction_input(struct gpio_chip *gc,
				       unsigned int offset)
{
	struct mikrotik_sr *sr = gpiochip_get_data(gc);

	return offset < 8 * sr->nregs ? -EINVAL : 0;
}

static int mikrotik_sr_direction_output(struct gpio_chip *gc,
					unsigned int offset, int value)
{
	return mikrotik_sr_set(gc, offset, value);
}

static int mikrotik_sr_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct mikrotik_sr *sr;
	u32 nregs = 1;
	int ret;

	sr = devm_kzalloc(dev, sizeof(*sr), GFP_KERNEL);
	if (!sr)
		return -ENOMEM;

	device_property_read_u32(dev, "registers-number", &nregs);
	if (!nregs || nregs > SR_MAX_REGS)
		return dev_err_probe(dev, -EINVAL, "invalid registers-number %u\n",
				     nregs);
	sr->nregs = nregs;
	sr->spi = spi;
	ret = devm_mutex_init(dev, &sr->lock);
	if (ret)
		return ret;

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	/* all outputs low, as the 74x164 driver did */
	ret = mikrotik_sr_xfer(sr, NULL);
	if (ret)
		return ret;

	sr->gc.label = dev_name(dev);
	sr->gc.parent = dev;
	sr->gc.owner = THIS_MODULE;
	sr->gc.base = -1;
	sr->gc.ngpio = 16 * nregs;
	sr->gc.can_sleep = true;
	sr->gc.get = mikrotik_sr_get;
	sr->gc.set = mikrotik_sr_set;
	sr->gc.get_direction = mikrotik_sr_get_direction;
	sr->gc.direction_input = mikrotik_sr_direction_input;
	sr->gc.direction_output = mikrotik_sr_direction_output;

	return devm_gpiochip_add_data(dev, &sr->gc, sr);
}

static const struct of_device_id mikrotik_sr_of_match[] = {
	{ .compatible = "mikrotik,crs3xx-shift-register" },
	{ }
};
MODULE_DEVICE_TABLE(of, mikrotik_sr_of_match);

static const struct spi_device_id mikrotik_sr_spi_ids[] = {
	{ "crs3xx-shift-register" },
	{ }
};
MODULE_DEVICE_TABLE(spi, mikrotik_sr_spi_ids);

static struct spi_driver mikrotik_sr_driver = {
	.driver = {
		.name = "mikrotik-sr",
		.of_match_table = mikrotik_sr_of_match,
	},
	.probe = mikrotik_sr_probe,
	.id_table = mikrotik_sr_spi_ids,
};
module_spi_driver(mikrotik_sr_driver);

MODULE_DESCRIPTION("MikroTik CRS3xx SPI shift register GPIO driver");
MODULE_LICENSE("GPL");
