/*
 * Copyright (c) 2006-2022, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       		Notes
 * 2025-5-15      Walker Chen      	first version
 */
#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include "board.h"
#include "drv_wdt.h"

#define WDT_DEVICE_NAME    "wdt"

static stf_wdt_t stf_wdt;
static rt_uint32_t wdg_timeout = 0;	// unit is second

static rt_err_t wdg_init(rt_watchdog_t *wdt)
{
	wdg_timeout = 0;
	hal_watchdog_init();
	return RT_EOK;
}

static rt_err_t wdg_control(rt_watchdog_t *wdt, int cmd, void *arg)
{
	switch (cmd) {
	case RT_DEVICE_CTRL_WDT_SET_TIMEOUT:
		if (arg)
			wdg_timeout = *(rt_uint32_t *)arg;
		else {
			rt_kprintf("arg is NULL!");
			return -RT_EIO;
		}
		break;
	case RT_DEVICE_CTRL_WDT_GET_TIMEOUT:
		if (arg)
			*((rt_uint32_t *)arg) = wdg_timeout;
		else {
			rt_kprintf("arg is NULL!");
			return -RT_EIO;
		}
		break;
	case RT_DEVICE_CTRL_WDT_GET_TIMELEFT:
		rt_kprintf("not support RT_DEVICE_CTRL_WDT_GET_TIMELEFT on this platform!");
		if (arg)
			*((rt_uint32_t *)arg) = 0;
		else
			rt_kprintf("arg is NULL!");
		return -RT_EIO;
	case RT_DEVICE_CTRL_WDT_KEEPALIVE:
		hal_watchdog_keepalive(stf_wdt.regs, wdg_timeout);
		break;
	case RT_DEVICE_CTRL_WDT_START:
		hal_watchdog_start(stf_wdt.regs, wdg_timeout);
		break;
	case RT_DEVICE_CTRL_WDT_STOP:
		hal_watchdog_stop(stf_wdt.regs);
		break;
	default:
		return -RT_EIO;
	}

	return RT_EOK;
}

static const struct rt_watchdog_ops wdg_ops =
{
	wdg_init,
	wdg_control,
};

int rt_hw_wdg_init(void)
{
	watchdog_plat_init(&stf_wdt);

	stf_wdt.wdg.ops = &wdg_ops;
	rt_hw_watchdog_register(&stf_wdt.wdg, "wdt", 0, RT_NULL);
	return RT_EOK;
}

/*
void rt_hw_cpu_reset(void)
{
	rt_hw_interrupt_disable();
	hal_watchdog_start(1);
	while(1);
}
MSH_CMD_EXPORT_ALIAS(rt_hw_cpu_reset, reboot, reset watchdog machine);
*/


static rt_device_t wdg_dev;         /* watchdog device handle */

static void idle_hook(void)
{
	/* Feed the dog in the callback function of the idle thread */
    rt_device_control(wdg_dev, RT_DEVICE_CTRL_WDT_KEEPALIVE, NULL);
    rt_kprintf("feed the dog!\n ");
}

static int wdt_sample(int argc, char *argv[])
{
    rt_err_t ret = RT_EOK;
    rt_uint32_t timeout = 1;        /* unit: second */
    char device_name[RT_NAME_MAX];

    /* Determine whether the command parameter is given a device name */
    if (argc == 2)
        rt_strncpy(device_name, argv[1], RT_NAME_MAX);
    else
        rt_strncpy(device_name, WDT_DEVICE_NAME, RT_NAME_MAX);

    /* Search for watchdog based on device name and obtain device handle */
    wdg_dev = rt_device_find(device_name);
    if (!wdg_dev) {
        rt_kprintf("find %s failed!\n", device_name);
        return RT_ERROR;
    }

    rt_device_init(wdg_dev);
    ret = rt_device_control(wdg_dev, RT_DEVICE_CTRL_WDT_SET_TIMEOUT, &timeout);
    if (ret != RT_EOK) {
        rt_kprintf("set %s timeout failed!\n", device_name);
        return RT_ERROR;
    }

    /* start watchdog */
    ret = rt_device_control(wdg_dev, RT_DEVICE_CTRL_WDT_START, RT_NULL);
    if (ret != RT_EOK) {
        rt_kprintf("start %s failed!\n", device_name);
        return -RT_ERROR;
    }
    /* Set idle thread callback function */
    //rt_thread_idle_sethook(idle_hook);

    while (1) {
	sys_mdelay(500);
	idle_hook();
    }
    
    return ret;
}

MSH_CMD_EXPORT(wdt_sample, wdt sample);
