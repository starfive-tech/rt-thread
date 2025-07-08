/*
 * Copyright (c) 2006-2022, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       		Notes
 * 2025-5-16      Walker Chen      	first version
 */
#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include "board.h"
#include "drv_rtc.h"

static stf_rtc_t stf_rtc;

static void rtc_irq_handler(int vector, void *param)
{
	uint32_t irq_status = 0;

	irq_status = stf_rtc.regs->irq_status;

	//rt_kprintf("int status: 0x%x\n", irq_status);
}

static rt_err_t rtc_configure(void)
{
	hal_rtc_init(stf_rtc.regs);

	/* setup IRQ */
	rt_hw_interrupt_install(stf_rtc.irq_rtc, rtc_irq_handler, NULL, "rtc_irq");
	rt_hw_interrupt_umask(stf_rtc.irq_rtc);

	//rt_kprintf(">>>>>>>>>>rtc_configure.\n");
	return RT_EOK;
}

static rt_err_t rtc_get_secs(time_t *args)
{
	struct tm tm_new;

	rt_thread_mdelay(10);
	hal_rtc_get_datetime(stf_rtc.regs, (rtc_time_t *)&tm_new);
	*args = mktime(&tm_new);
	return RT_EOK;
}

static rt_err_t rtc_set_secs(time_t *args)
{
	rt_err_t ret = RT_EOK;
	struct tm tm, tm_new;
	int year, mon, mday, hour, min, sec;

	gmtime_r(args, &tm);

	year = tm.tm_year;
	mon = tm.tm_mon;
	mday = tm.tm_mday;
	hour = tm.tm_hour;
	min = tm.tm_min;
	sec = tm.tm_sec;

	//rt_kprintf(">>>>>>year: %d, month: %d, day: %d, hour: %d, min: %d, second: %d\n",
	//		year, mon, mday, hour, min, sec);

	tm_new.tm_year = year;		//2025 - 1900;
	tm_new.tm_mon = mon + 1;	//5;
	tm_new.tm_mday = mday;		//19;
	tm_new.tm_hour = hour + 8;	//13;
	tm_new.tm_min = min;		//29;
	tm_new.tm_sec = sec;		//35;

	if (hal_rtc_set_datetime(stf_rtc.regs, (rtc_time_t *)&tm_new))
		ret = -RT_ERROR;

	return ret;
}

static const struct rt_rtc_ops rtc_ops =
{
	.init = rtc_configure,
	.get_secs = rtc_get_secs,
	.set_secs = rtc_set_secs,
	RT_NULL,
	RT_NULL,
	RT_NULL,
	RT_NULL,
};

int rt_hw_rtc_init(void)
{
	rt_err_t ret;

	rtc_plat_init(&stf_rtc);

	stf_rtc.rtc_device.ops = &rtc_ops;
	ret = rt_hw_rtc_register(&stf_rtc.rtc_device, "rtc",
				 RT_DEVICE_FLAG_RDWR, RT_NULL);
	if (ret == RT_EOK)
		rt_kprintf("rtc register succes.\n");
	else
		rt_kprintf("rtc register error code: %d\n", ret);

	return ret;
}


/* The following code is test program. */
#define RTC_NAME		"rtc"

static int rtc_sample(int argc, char *argv[])
{
	rt_err_t ret = RT_EOK;
	time_t now;
	rt_device_t device = RT_NULL; /* rtc device handle */

	/* Search for RTC based on device name and obtain device handle */
	device = rt_device_find(RTC_NAME);
	if (!device) {
		rt_kprintf("find %s failed!\n", RTC_NAME);
		return RT_ERROR;
	}

	if (rt_device_open(device, 0) != RT_EOK) {
		rt_kprintf("open %s failed!", RTC_NAME);
		return RT_ERROR;
	}

	ret = set_date(2025, 5, 19);
	if (ret != RT_EOK) {
		rt_kprintf("set RTC date failed\n");
		return ret;
	}

	ret = set_time(13, 29, 35);
	if (ret != RT_EOK) {
		rt_kprintf("set RTC time failed\n");
		return ret;
	}

	rt_thread_mdelay(1000);

	/* get current time */
	now = time(RT_NULL);
	rt_kprintf("%s\n", ctime(&now));

	return ret;
}

MSH_CMD_EXPORT(rtc_sample, rtc sample);
