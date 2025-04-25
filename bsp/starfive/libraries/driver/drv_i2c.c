/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <rtdbg.h>

#ifdef BSP_USING_I2C
#include "drv_i2c.h"

#ifdef RT_USING_I2C

#define ARRAY_SIZE(x)       (sizeof(x) / sizeof((x)[0]))

static struct starfive_i2c i2c_instance[] = {
	{
		.base = STF_I2C0,
		.bus_name = "i2c0",
		.index = 0,
	},

/*
	{
		.base = STF_I2C1,
		.bus_name = "i2c1",
		.index = 1,
	},
	{
		.base = STF_I2C5,
		.bus_name = "i2c5",
		.index = 5,
	},
*/
};

static rt_ssize_t i2c_master_transfer(struct rt_i2c_bus_device *bus,
					struct rt_i2c_msg msgs[],
					rt_uint32_t num)
{
	RT_ASSERT(bus != RT_NULL);
	RT_ASSERT(msgs != RT_NULL);

	struct rt_i2c_msg *msg;
	struct starfive_i2c *i2c_info = (struct starfive_i2c *)bus;

	int ret;
	rt_size_t i;

	for (i = 0; i < num; i++) {
		msg = &msgs[i];
		if (msg->flags & RT_I2C_RD)
			ret = hal_i2c_master_read(i2c_info->base, msg->addr,
						  msg->buf, msg->len);
		else
			ret = hal_i2c_master_write(i2c_info->base, msg->addr,
						   msg->buf, msg->len);
	}

	return (ret == 0) ? i : 0;
}

struct rt_i2c_bus_device_ops i2c_ops =
{
	i2c_master_transfer,
	RT_NULL,
	RT_NULL
};

int rt_hw_i2c_init(void)
{
	rt_err_t ret = RT_EOK;
	uint32_t i;

	for (i = 0; i < ARRAY_SIZE(i2c_instance); i++) {
		i2c_plat_init(&i2c_instance[i]);

		hal_i2c_init(i2c_instance[i].base, i2c_instance[i].core_clk,
			     I2C_SPEED_MODE_STANDARD);

		i2c_instance[i].bus.ops = &i2c_ops;
		ret = rt_i2c_bus_device_register(&i2c_instance[i].bus,
						 i2c_instance[i].bus_name);
		if (ret != RT_EOK)
			rt_kprintf("%s register failed, status=%d\n",
				   i2c_instance[i].bus_name, ret);
	}

	return ret;
}

#endif /* RT_USING_I2C */
#endif /*BSP_USING_I2C*/
