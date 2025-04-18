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

int uart_init(void)
{
	rt_err_t ret = 0;
	struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;

	/* find uart device */
	device = rt_device_find("uart5");
	if (device == RT_NULL) {
		printf("can not find uart5\n");
		return -RT_ERROR;
	}

	config.baud_rate = BAUD_RATE_115200;
	config.data_bits = DATA_BITS_8;
	config.stop_bits = STOP_BITS_1;
	config.parity = PARITY_NONE;
	/* configure serial port parameters */
	rt_device_control(device, RT_DEVICE_CTRL_CONFIG, &config);

	ret = rt_device_open(device, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
	if (ret < 0) {
		printf("Failed to open uart5\n");
		return ret;
	}

	return RT_EOK;
}

static int uart_test(int argc, char *argv[])
{
	rt_err_t ret = 0;
	//char ch = 'c';

	ret = uart_init();
	if (ret) {
		printf("Failed to initialize UART5 ...\n");
		return -RT_ERROR;
	}

	while (1) {
		printf("Testing uart5\n");

		/* test tx data */
		rt_device_write(device, 0, "abcdefg\n", rt_strlen("abcdefg\n"));

		/* test rx data */
/*
		if (rt_device_read(device, 0, &ch, 1) == 1)
			printf("%c\n", ch);
*/

		rt_thread_mdelay(1000);
	}

	return 0;
}
MSH_CMD_EXPORT(uart_test, uart device sample);
