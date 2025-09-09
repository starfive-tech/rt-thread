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
#include "hal_timer.h"
#include "drv_timer.h"

#define HWTIMER_DEV_NAME	"timer0"

/* 定时器超时回调函数 */

static rt_err_t timeout_cb(rt_device_t dev, rt_size_t size)
{
	int ret;
	static rt_hwtimerval_t timeout_s;      /* 定时器超时值 */
	rt_hwtimerval_t t;
	ret = rt_device_read(dev, 0, &t, sizeof(t));
	if (ret != sizeof(t)) {
		rt_kprintf("read timeout value failed\n");
		return RT_ERROR;
	}
	rt_kprintf("Read: Sec = %d, Usec = %d\n", t.sec, t.usec);

	timeout_s.sec = 1;      /* 秒 */
	timeout_s.usec += 10;     /* 微秒 */
	if (rt_device_write(dev, 0, &timeout_s, sizeof(timeout_s)) != sizeof(timeout_s)) {
		rt_kprintf("set timeout value failed\n");
		return RT_ERROR;
	}

	// rt_kprintf("this is hwtimer timeout callback fucntion!\n");
	// rt_kprintf("tick is :%d !\n", rt_tick_get());
	return 0;
}

static int timer_sample(int argc, char *argv[])
{
	int i;
	rt_err_t ret = RT_EOK;
	rt_hwtimerval_t timeout_s;      /* 定时器超时值 */
	rt_device_t hw_dev = RT_NULL;   /* 定时器设备句柄 */
	rt_hwtimer_mode_t mode;         /* 定时器模式 */

	/* 查找定时器设备 */
	hw_dev = rt_device_find(HWTIMER_DEV_NAME);
	if (hw_dev == RT_NULL) {
		rt_kprintf("hwtimer sample run failed! can't find %s device!\n",
			   HWTIMER_DEV_NAME);
		return RT_ERROR;
	}

	/* 以读写方式打开设备 */
	ret = rt_device_open(hw_dev, RT_DEVICE_OFLAG_RDWR);
	if (ret != RT_EOK) {
		rt_kprintf("open %s device failed!\n", HWTIMER_DEV_NAME);
		return ret;
	}

	/* 设置超时回调函数 */
	rt_device_set_rx_indicate(hw_dev, timeout_cb);

	/* 设置模式为周期性定时器（若未设置，默认是HWTIMER_MODE_ONESHOT）*/
	mode = HWTIMER_MODE_PERIOD;	// 改为周期性模式
	ret = rt_device_control(hw_dev, HWTIMER_CTRL_MODE_SET, &mode);
	if (ret != RT_EOK) {
		rt_kprintf("set mode failed! ret is :%d\n", ret);
		return ret;
	}

	/* 设置定时器超时值为5s并启动定时器 */
	timeout_s.sec = 1;      /* 秒 */
	timeout_s.usec = 0;     /* 微秒 */
	if (rt_device_write(hw_dev, 0, &timeout_s, sizeof(timeout_s)) != sizeof(timeout_s)) {
		rt_kprintf("set timeout value failed\n");
		return RT_ERROR;
	}

	/* 延时3500ms */
	rt_thread_mdelay(5000);

	/* 读取定时器当前值 */
	//rt_device_read(hw_dev, 0, &timeout_s, sizeof(timeout_s));
	//rt_kprintf("Read: Sec = %d, Usec = %d\n", timeout_s.sec, timeout_s.usec);

	rt_device_close(hw_dev);

	return ret;
}

/* 导出到 msh 命令列表中 */
MSH_CMD_EXPORT(timer_sample, hwtimer sample);
