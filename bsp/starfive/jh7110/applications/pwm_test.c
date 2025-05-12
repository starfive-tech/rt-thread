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

#define PWM_DEV_NAME        "pwm0"  /* PWM设备名称 */
#define PWM_DEV_CHANNEL     0       /* PWM通道 */

struct rt_device_pwm *pwm_dev;      /* PWM设备句柄 */

static int pwm_sample(int argc, char *argv[])
{
	rt_uint32_t period, pulse, dir;

	period = 500000;    /* 周期为0.5ms，单位为纳秒ns */
	pulse = 100000;          /* PWM脉冲宽度值，单位为纳秒ns */

	pwm_dev = (struct rt_device_pwm *)rt_device_find(PWM_DEV_NAME);
	if (pwm_dev == RT_NULL) {
		rt_kprintf("pwm sample run failed! can't find %s device!\n", PWM_DEV_NAME);
		return RT_ERROR;
	}

	/* 设置PWM周期和脉冲宽度 */
	rt_pwm_set(pwm_dev, PWM_DEV_CHANNEL, period, pulse);

	/* 使能设备 */
	rt_pwm_enable(pwm_dev, PWM_DEV_CHANNEL);

	rt_thread_mdelay(5000);

	//rt_pwm_disable(pwm_dev, PWM_DEV_CHANNEL);
}

/* 导出到 msh 命令列表中 */
MSH_CMD_EXPORT(pwm_sample, pwm sample);
