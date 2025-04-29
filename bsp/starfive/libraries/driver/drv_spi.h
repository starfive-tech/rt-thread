/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_SPI_H__
#define __DRV_SPI_H__

#include "hal_spi.h"

struct starfive_spi {
	char *bus_name;
	struct hal_spi spi_handle;
	struct rt_spi_bus spi_bus;
	unsigned int core_clk;
	unsigned int cs_num;
};

rt_err_t rt_hw_spi_device_attach(const char *bus_name, const char *device_name,
				 rt_base_t cs_pin);
void spi_plat_init(struct starfive_spi *spi);
int rt_hw_spi_init(void);

#endif /* __DRV_SPI_H__ */

