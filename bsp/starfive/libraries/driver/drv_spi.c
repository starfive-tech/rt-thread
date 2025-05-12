/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <rtthread.h>
#include <rtdevice.h>

#include "drv_spi.h"

#define ARRAY_SIZE(x)       (sizeof(x) / sizeof((x)[0]))
#define BSP_SPI_MAX_HZ	50000000 /* Support Max 50Mhz */
#define SPI0_BUS_NAME	"spi0"
#define SPI0_BUS_DEVICE0_NAME	"spi00"
#define SPI1_BUS_NAME	"spi1"

static hal_spi_config_t hal_cfg;

static struct starfive_spi spi_instance[] = {
#ifdef BSP_USING_SPI0
	{
		.bus_name = "spi0",
		.spi_handle.index = 0,
	},
#endif
#ifdef BSP_USING_SPI1
	{
		.bus_name = "spi1",
		.spi_handle.index = 1,
	},
#endif
};

static void drv_spi_cs(uint32_t cs_num, uint8_t up_down)
{
	rt_pin_mode(cs_num, PIN_MODE_OUTPUT);

	if (up_down)
		rt_pin_write(cs_num, PIN_HIGH);
	else
		rt_pin_write(cs_num, PIN_LOW);
}

static rt_err_t spi_configure(struct rt_spi_device *device,
			      struct rt_spi_configuration *cfg)
{
	RT_ASSERT(cfg != RT_NULL);
	RT_ASSERT(device != RT_NULL);

	struct starfive_spi *spi = RT_NULL;

	//rt_kprintf("spi configure mode:%x, clk:%d\n", cfg->mode, cfg->max_hz);
	/* trans cfg to hal cfg */
	spi = (struct starfive_spi *)(device->parent.user_data);

	if (cfg->max_hz > BSP_SPI_MAX_HZ)
		cfg->max_hz = BSP_SPI_MAX_HZ;

	/* set default frequency */
	hal_cfg.max_freq = cfg->max_hz;

	if (cfg->mode & RT_SPI_CPHA)
		hal_cfg.cpha = 1;
	else
		hal_cfg.cpha = 0;

	if (cfg->mode & RT_SPI_CPOL)
		hal_cfg.cpol = 1;
	else
		hal_cfg.cpol = 0;

	if (cfg->mode & RT_SPI_SLAVE)
		hal_cfg.spi_role = SPI_AS_SLAVE;
	else
		hal_cfg.spi_role = SPI_AS_MASTER;

	hal_cfg.bits_per_word = 8;

	if (hal_spi_hw_config(&spi->spi_handle, &hal_cfg) != 0)
		return -RT_EIO;

	return RT_EOK;
}

static rt_ssize_t spi_xfer(struct rt_spi_device *device, struct rt_spi_message *message)
{
	int ret = 0;
	struct starfive_spi *spi = RT_NULL;
	rt_uint8_t *recv_buf;
	const rt_uint8_t *send_buf;

	RT_ASSERT(device != RT_NULL);
	RT_ASSERT(device->bus != RT_NULL);
	RT_ASSERT(device->parent.user_data != RT_NULL);

	spi = (struct starfive_spi *)(device->parent.user_data);

	if (message->cs_take && !(device->config.mode & RT_SPI_NO_CS))
		drv_spi_cs(spi->cs_num, 0);

	recv_buf = message->recv_buf;
	send_buf = message->send_buf;

	if (message->length > 0)
		ret = hal_spi_xfer(&spi->spi_handle, message->length * 8,
				   send_buf, recv_buf);

	if (message->cs_release && !(device->config.mode & RT_SPI_NO_CS))
		drv_spi_cs(spi->cs_num, 1);

	return message->length;
}

/**
 * Attach a spi device on bus, this function must be used after initialization.
 */
rt_err_t rt_hw_spi_device_attach(const char *bus_name, const char *device_name,
				 rt_base_t cs_pin)
{
	rt_err_t ret = RT_EOK;
	struct starfive_spi *spi = RT_NULL;
	struct rt_spi_device *spi_device;

	spi_device = (struct rt_spi_device *)rt_malloc(sizeof(struct rt_spi_device));
	RT_ASSERT(spi_device != RT_NULL);
#ifdef BSP_USING_SPI0
	if (!rt_strcmp(bus_name, SPI0_BUS_NAME))
		spi = &spi_instance[0];
	else
#endif
#ifdef BSP_USING_SPI1
	if (!rt_strcmp(bus_name, SPI1_BUS_NAME))
		spi = &spi_instance[1];
	else
#endif
	{
		return -RT_EIO;
	}

	ret = rt_spi_bus_attach_device_cspin(spi_device, device_name,
					     bus_name, cs_pin, spi);
	//rt_kprintf("rt_spi_bus_attach_device_cspin ret=%d\n", ret);
	return ret;
}

static const struct rt_spi_ops spi_ops =
{
	.configure = spi_configure,
	.xfer = spi_xfer,
};

int rt_hw_spi_init(void)
{
	rt_err_t ret = RT_EOK;
	uint32_t i;

	for (i = 0; i < ARRAY_SIZE(spi_instance); i++) {
		spi_plat_init(&spi_instance[i]);

		hal_spi_init(&spi_instance[i].spi_handle, spi_instance[i].core_clk);

		spi_instance[i].spi_bus.parent.user_data = (void *)&spi_instance[i];
		ret = rt_spi_bus_register(&spi_instance[i].spi_bus,
					  spi_instance[i].bus_name,
					  &spi_ops);
		if (ret != RT_EOK)
			rt_kprintf("%s register failed, status=%d\n",
				   spi_instance[i].bus_name, ret);
#if defined (BSP_USING_SPI0)
		rt_hw_spi_device_attach(SPI0_BUS_NAME, SPI0_BUS_DEVICE0_NAME,
					spi_instance[i].cs_num);
#endif
	}

	return ret;
}
