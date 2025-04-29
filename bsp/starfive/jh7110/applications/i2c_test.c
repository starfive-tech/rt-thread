/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <stdio.h>

static rt_device_t device;

#define I2C_BUS_NAME	"i2c0"
#define DEV_ADDR	0x70	//The address of Sense HAT
struct rt_i2c_bus_device *i2c_bus;

static int i2c_test(int argc, char *argv[])
{
	struct rt_i2c_msg msgs;
	unsigned short buf[2] = {0};
	buf[0] = 0xefc8; // ID Register

	i2c_bus = (struct rt_i2c_bus_device *)rt_device_find(I2C_BUS_NAME);
	if (i2c_bus == RT_NULL) {
		printf("i2c0 can not be found!\n");
		return -1;
	}

	msgs.addr = DEV_ADDR;
	msgs.flags = RT_I2C_RD;
	msgs.buf = (rt_uint8_t *)buf;
	msgs.len = 2;

	if (rt_i2c_transfer(i2c_bus, &msgs, 1) == 1) {
		// The correct result: 0x8708
		printf("0x%x 0x%x\n", buf[0], buf[1]);
		return RT_EOK;
	}
	else
		return -RT_ERROR;
}
MSH_CMD_EXPORT(i2c_test, i2c device sample);
