/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_I2C_H__
#define __DRV_I2C_H__

#include "hal_i2c.h"

struct starfive_i2c {
	struct rt_i2c_bus_device bus;
	i2c_regs_t *base;
	unsigned int core_clk;
	char *bus_name;
	int index;
};


void i2c_plat_init(struct starfive_i2c *i2c);
int rt_hw_i2c_init(void);

#endif /* __DRV_I2C_H__ */

