/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <riscv_io.h>

#include "drv_pwm.h"

#define PWM_CHANNEL_MAX		8

static struct stf_pwm pwm_obj;

static rt_err_t drv_pwm_enable(struct stf_pwm *pwm,
				struct rt_pwm_configuration *cfg,
				rt_bool_t enable)
{
	rt_err_t ret = RT_EOK;
	uint32_t period, duty, ctrl;

	//int duty_ratio = 80;	// indicate that duty cycle is 80%
	//period = 100;

	ctrl = PTC_EN | PTC_OE;

	if (enable) {
/*
		duty = period - duty_ratio * period / 100; //0.2 * period
		rt_kprintf("pwm: duty_ratio %d/%d\n", period-duty, period);

		sys_writel(duty, pwm->regbase + 0x4);
		sys_writel(period, pwm->regbase + 0x8);
*/
		sys_writel(ctrl, pwm->regbase + 0xC);
	} else {
		sys_writel(0, pwm->regbase + 0xC);
	}

	return ret;
}

static rt_err_t drv_pwm_set(struct stf_pwm *pwm, struct rt_pwm_configuration *cfg)
{
	uint32_t period_data, duty_data, ctrl_data, tmp;

	rt_kprintf("period %lu ns, duty_cycle %lu ns, clk_rate %d\n",
		   cfg->period, cfg->pulse, pwm->clk_rate);

	if (cfg->pulse > cfg->period) {
		rt_kprintf("pulse can not larger than period!\n");
		return -EINVAL; 
	}

	ctrl_data = sys_readl(pwm->regbase + 0xC);
	sys_writel(0, pwm->regbase + 0xC);	// stop first

	period_data = (uint64_t)cfg->period * pwm->clk_rate / NSEC_PER_SEC;
	rt_kprintf("period_data: %d ns\n", period_data);
	if (period_data <= U32_MAX)
		sys_writel(period_data, pwm->regbase + 0x8);
	else
		return -EINVAL;

	/* effective pulse takes the reversed value */
	tmp = cfg->period - cfg->pulse;
	duty_data = (uint64_t)tmp * pwm->clk_rate / NSEC_PER_SEC;
	//rt_kprintf("duty_data: %d ns\n", duty_data);
	if (duty_data <= U32_MAX)
		sys_writel(duty_data, pwm->regbase + 0x4);
	else
		return -EINVAL;

	sys_writel(ctrl_data | PTC_EN | PTC_OE, pwm->regbase + 0xC);
	return RT_EOK;
}

static rt_err_t drv_pwm_get(struct stf_pwm *pwm, struct rt_pwm_configuration *cfg)
{
	uint32_t period_data, duty_data;

	period_data = sys_readl(pwm->regbase + 0x8);
	duty_data = sys_readl(pwm->regbase +0x4);

	cfg->period = (uint64_t)period_data * NSEC_PER_SEC / pwm->clk_rate;
	cfg->pulse = (uint64_t)duty_data * NSEC_PER_SEC / pwm->clk_rate;

	return RT_EOK;
}

static rt_err_t drv_pwm_control(struct rt_device_pwm *device, int cmd, void *arg)
{
	struct rt_pwm_configuration *cfg = (struct rt_pwm_configuration *)arg;
	struct stf_pwm *pwm = (struct stf_pwm *)device->parent.user_data;

	if (cfg->channel > (PWM_CHANNEL_MAX - 1)) {
		rt_kprintf("pwm channel %d not support!\n", cfg->channel);
		return -RT_EIO;
	}

	switch (cmd) {
	case PWM_CMD_ENABLE:
		return drv_pwm_enable(pwm, cfg, RT_TRUE);
	case PWM_CMD_DISABLE:
		return drv_pwm_enable(pwm, cfg, RT_FALSE);
	case PWM_CMD_GET:
		return drv_pwm_get(pwm, cfg);
	case PWM_CMD_SET:
		return drv_pwm_set(pwm, cfg);
	default:
		return -RT_EINVAL;
	}

	return RT_EOK;
}

static struct rt_pwm_ops drv_ops =
{
	drv_pwm_control
};

int rt_hw_pwm_init(void)
{
	rt_err_t ret = RT_EOK;

	pwm_obj.name = "pwm0";

	pwm_plat_init(&pwm_obj);

	ret = rt_device_pwm_register(&pwm_obj.pwm_device, pwm_obj.name,
					&drv_ops, &pwm_obj);
	if (ret == RT_EOK)
		rt_kprintf("pwm0 register success\n");
	else {
		rt_kprintf("pwm0 register failed, status=%d\n", ret);
		ret = -RT_ERROR;;
	}

	return ret;
}
