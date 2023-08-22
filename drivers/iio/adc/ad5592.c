// SPDX-License-Identifier: GPL-2.0
/*
 * Analog Devices AD5592 SPI ADC driver
 *
 * Copyright 2022 Analog Devices Inc.
 */

#include <linux/module.h>
#include <linux/spi/spi.h>
#include <linux/bitfield.h>
#include <linux/delay.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/iio/trigger_consumer.h>


#define AD5592_REG_READBACK	0x7

#define AD5592_CONFIG_ADC_CHAN	0x203F
#define AD5592_CONV_MASK	0x1000
#define AD5592_ADC_RES_MASK	GENMASK(11, 0)

#define AD5592_RDB_MASK_EN	BIT(6)
#define AD5592_RDB_MASK_REG	GENMASK(5, 2)

#define AD5592_VAL_MASK		GENMASK(10, 0)
#define AD5592_ADDR_MASK	GENMASK(14, 11)

#define AD5592_ADC_SEQ_REG	0x2
#define AD5592_MASK_SEQ_RD	0x3F

#define AD5592_ADC_ADDR_MASK	GENMASK(14, 12)
#define AD5592_DATA_SIZE	2

#define AD5592_ADC_BUF_MASK	GENMASK(5, 0)
#define AD5592_CONV_REP_MASK	BIT(9)

struct ad5592_state {
	struct spi_device *spi;
};

static int ad5592_spi_nop(struct ad5592_state *st, u16 *val)
{
	struct spi_transfer xfer = {
		.tx_buf = 0,
		.rx_buf = val,
		.len = AD5592_DATA_SIZE,
	};

	return spi_sync_transfer(st->spi, &xfer, 1);
}

static int ad5592_spi_read_ctl(struct ad5592_state *st, u16 reg, u16 *val)
{	
	u16 tx;
	u16 rx = 0;
	int ret;

	/**
	 * From Documentation:
	 * 
	 * The next SYNC falling edge initiates a conversion on the
	 * selected channel. The subsequent SYNC falling edge begins
	 * clocking out the ADC result and also initiates the next
	 * conversion. The ADC operates with one cycle latency.
	*/
	struct spi_transfer xfer = {
		.tx_buf = &tx,
		.len = AD5592_DATA_SIZE,
	};

	tx = cpu_to_be16(FIELD_PREP(AD5592_ADDR_MASK, AD5592_REG_READBACK) |
			 FIELD_PREP(AD5592_RDB_MASK_REG, reg) |
			 AD5592_RDB_MASK_EN);

	ret = spi_sync_transfer(st->spi, &xfer, 1);
	if (ret) {
		dev_err(&st->spi->dev, "WR failed");
		return ret;
	}
	ret = ad5592_spi_nop(st, &rx);
	if (ret) {
		dev_err(&st->spi->dev, "NOP failed");
		return ret;
	}
	*val = be16_to_cpu(rx);

	return 0;
}

static int ad5592_spi_write(struct ad5592_state *st, u16 reg, u16 val)
{
	int tx = cpu_to_be16(FIELD_PREP(AD5592_ADDR_MASK, reg) |
			     FIELD_PREP(AD5592_VAL_MASK, val));
	struct spi_transfer xfer = {
		.tx_buf = &tx,
		.len = AD5592_DATA_SIZE,
	};

	return spi_sync_transfer(st->spi, &xfer, 1);
}

static int ad5592_spi_read_adc(struct ad5592_state *st,
			       int channel,
			       int *val)
{
	int ret;
	u16 msg = 0;

	ret = ad5592_spi_write(st, AD5592_ADC_SEQ_REG, BIT(channel));
	if (ret)
		return ret;

	ret = ad5592_spi_nop(st, &msg);
	if (ret)
		return ret;

	msg = 0;
	ret = ad5592_spi_nop(st, &msg);
	if (ret)
		return ret;

	msg = be16_to_cpu(msg);

	if (channel != FIELD_GET(AD5592_ADC_ADDR_MASK, msg)) {
		dev_err(&st->spi->dev, "Channel request: %d\nChannel got: %ld", channel, FIELD_GET(AD5592_ADC_ADDR_MASK, msg));
		return -EINVAL;
	}

	*val = FIELD_GET(AD5592_ADC_RES_MASK, msg);

	return 0;
}

static int ad5592_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct ad5592_state *st;
	int ret;

	st = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = ad5592_spi_read_adc(st, chan->channel, val);
		if (ret)
			return ret;

		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		// Maximum value should be 2.5
		*val = 5;
		*val2 = 8192;

		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}

	return -EINVAL;
}

static irqreturn_t ad5592_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct ad5592_state *st = iio_priv(indio_dev);
	int ret;
	unsigned int channel;
	u16 buff[6] = {0};
	u16 val;
	u8 i = 0, j;

	for_each_set_bit (channel, indio_dev->active_scan_mask, 6) {
		ret = ad5592_spi_nop(st, &val);
		if (ret)
			return ret;

		val = be16_to_cpu(val);
		buff[i++] = val & AD5592_ADC_RES_MASK;

		u16 read_chan = val >> 12;

		// dev_info(&st->spi->dev, "Waiting for channel: %d\nGot channel: %d\n", channel, read_chan);
		// if (channel != read_chan) {
		// 	iio_inf
		// }
	}

	for (j = 0; j < 6; j++) {
		dev_info(&st->spi->dev, "buff[%d] = %d", j, buff[j]);
	}

	iio_push_to_buffers(indio_dev, buff);
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static int ad5592_buffer_preenable(struct iio_dev *indio_dev)
{
	struct ad5592_state *st = iio_priv(indio_dev);
	u16 tmp = 0;
	int ret;

	tmp |= FIELD_PREP(AD5592_ADC_BUF_MASK, *indio_dev->active_scan_mask);
	tmp |= AD5592_CONV_REP_MASK;

	ret = ad5592_spi_write(st, AD5592_ADC_SEQ_REG, tmp);
	if (ret)
		return ret;	

	return ad5592_spi_nop(st, &tmp);
}

static int ad5592_buffer_predisable(struct iio_dev *indio_dev)
{
	struct ad5592_state *st = iio_priv(indio_dev);

	return ad5592_spi_write(st, AD5592_ADC_SEQ_REG, 0);
}

static const struct iio_buffer_setup_ops ad5592_buffer_ops = {
	.preenable = ad5592_buffer_preenable,
	.predisable = ad5592_buffer_predisable,
};

#define AD5592_CHANNEL(index) {						\
	.type = IIO_VOLTAGE,						\
	.channel = index,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.indexed = 1,							\
	.scan_index = index,						\
	.scan_type = {							\
		.sign = 'u',						\
		.realbits = 12,						\
		.storagebits = 16,					\
		.shift = 0,						\
		.endianness = IIO_LE,					\
	}								\
}


static const struct iio_chan_spec ad5592_channels[] = {
	AD5592_CHANNEL(0),
	AD5592_CHANNEL(1),
	AD5592_CHANNEL(2),
	AD5592_CHANNEL(3),
	AD5592_CHANNEL(4),
	AD5592_CHANNEL(5),
};

static int ad5592_reg_access(struct iio_dev *indio_dev,
			      unsigned int reg,
			      unsigned int writeval,
			      unsigned int *readval)
{
	struct ad5592_state *st = iio_priv(indio_dev);

	if (readval)
		return ad5592_spi_read_ctl(st, reg, (u16*)readval);
	
	return ad5592_spi_write(st, reg, writeval);
}

static const struct iio_info ad5592_info = {
	.read_raw = &ad5592_read_raw,
	.write_raw = NULL,
	.debugfs_reg_access = &ad5592_reg_access,
};

static int ad5592_probe(struct spi_device *spi)
{
	struct iio_dev *indio_dev;
	struct ad5592_state *st;
	int ret;
  
	indio_dev = devm_iio_device_alloc(&spi->dev, sizeof(*st));
	dev_err(&spi->dev, "ad5592 probing...\n");
	if (!indio_dev) 
		return -ENOMEM;
	
	st = iio_priv(indio_dev);
	st->spi = spi;

	indio_dev->name = "ad5592"; 
	indio_dev->info = &ad5592_info;
	indio_dev->channels = ad5592_channels; 
	indio_dev->num_channels = ARRAY_SIZE(ad5592_channels);

	// Reset chip
	ret = ad5592_spi_write(st, 0xF, 0x5AC);
	if (ret)
		return ret;
	msleep(1);

	// Enable internal reference
	ret = ad5592_spi_write(st, 0xB, BIT(9));
	if (ret)
		return ret;
	
	// Configure ADC channels
	ret = ad5592_spi_write(st, 0x4, 0x3F);
	if (ret) {
		return ret;
	}

	ret = devm_iio_triggered_buffer_setup(&spi->dev, indio_dev, NULL,
					      &ad5592_trigger_handler,
					      &ad5592_buffer_ops);
	if (ret)
		return ret;
	
	return devm_iio_device_register(&spi->dev, indio_dev);
}

static struct spi_driver ad5592_driver = {
	.driver = {
		.name = "ad5592",
	},
	.probe = ad5592_probe,
};
module_spi_driver(ad5592_driver);


MODULE_AUTHOR("Daniel Matyas <daniel.matyas@analog.com>");
MODULE_DESCRIPTION("Analog Devices AD5592 ADC driver");
MODULE_LICENSE("GPL v2");
