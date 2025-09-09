/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <riscv_io.h>
#include "board.h"
#include "drv_timer.h"

#define TIMER_CLK	24000000UL
#define TIMER_US_TO_COUNT(usec)	(usec * (TIMER_CLK/1000000))

#ifndef TIM_DEV_INFO_CONFIG
#define	TIM_DEV_INFO_CONFIG				\
    {									\
		.maxfreq = 24000000,			\
		.minfreq = 24000000,			\
		.maxcnt = 0xFFFFFFFF,			\
		.cntmode = HWTIMER_CNTMODE_UP,	\
    }
#endif /* TIM_DEV_INFO_CONFIG */

static struct stf_timer timer0;
static struct stf_timer_cfg timer_cfg;
static const struct rt_hwtimer_info drv_info = TIM_DEV_INFO_CONFIG;
static volatile int g_test_int_wait = 0;

static void test_timer_callback(void *arg)
{
	rt_kprintf("test_timer_callback\n");
	g_test_int_wait -= 1;
}

static void timer_irq_handler(int vector, void *param)
{
	struct stf_timer *tim = (struct stf_timer *)param;

	if (tim->base->int_status == 0x1) {
		if (tim->hwtimer0.parent.rx_indicate)
			tim->hwtimer0.parent.rx_indicate(&tim->hwtimer0.parent, 0);
		else if (timer_cfg.callback)
			timer_cfg.callback(timer_cfg.arg);
	}
	hal_timer_clear_int_status(tim->base);

	//rt_kprintf("int status: 0x%x\n", tim->base->int_status);
}

static void timer_init(struct rt_hwtimer_device* timer, rt_uint32_t state)
{
	struct stf_timer* tim = RT_NULL;
	tim = (struct stf_timer*)timer->parent.user_data;
	RT_ASSERT(timer != RT_NULL);
	rt_hw_interrupt_install(tim->irq, timer_irq_handler, tim, "timer_irq");
	rt_hw_interrupt_umask(tim->irq);
}

static rt_err_t timer_start(rt_hwtimer_t* timer, rt_uint32_t t, rt_hwtimer_mode_t opmode)
{
	rt_uint32_t count;
	struct stf_timer* tim = RT_NULL;

	RT_ASSERT(timer != RT_NULL);
	g_test_int_wait = 5;
	tim = (struct stf_timer*)timer->parent.user_data;

	timer_cfg.int_en = 1; // 0:interrupt disable 1:interrupt enable
	timer_cfg.count = t;
	//timer_cfg.callback = test_timer_callback;
	if (opmode == HWTIMER_MODE_ONESHOT)
		timer_cfg.run_mode = RUN_MODE_SINGLE;
	else
		timer_cfg.run_mode = RUN_MODE_CONTINUOUS;
	timer_cfg.arg = NULL;

	hal_timer_set(tim->base, 0, &timer_cfg);

    /* start timer */
	hal_timer_start(tim->base);

	//rt_kprintf("Timer started: count=%d, mode=%s\n", count,
		//         (opmode == HWTIMER_MODE_ONESHOT) ? "ONESHOT" : "PERIOD");

	return RT_EOK;
}

static void timer_stop(rt_hwtimer_t *timer)
{
	struct stf_timer *tim = RT_NULL;
	RT_ASSERT(timer != RT_NULL);

	tim = (struct stf_timer *)timer->parent.user_data;
	hal_timer_stop(tim->base, 0);
}

static rt_uint32_t timer_counter_get(rt_hwtimer_t *timer)
{
	struct stf_timer *tim = RT_NULL;
	RT_ASSERT(timer != RT_NULL);

	tim = (struct stf_timer *)timer->parent.user_data;
	return hal_timer_get_val(tim->base); 
}

static rt_err_t timer_ctrl(rt_hwtimer_t *timer, rt_uint32_t cmd, void *arg)
{
	struct stf_timer *tim = RT_NULL;
	rt_err_t ret = RT_EOK;

	RT_ASSERT(timer != RT_NULL);
	RT_ASSERT(arg != RT_NULL);

	tim = (struct stf_timer *)timer->parent.user_data;
	switch (cmd) {
	case HWTIMER_CTRL_MODE_SET:
		if (*(rt_hwtimer_mode_t *)arg == HWTIMER_MODE_ONESHOT)
			timer_cfg.run_mode = RUN_MODE_SINGLE;
		else
			timer_cfg.run_mode = RUN_MODE_CONTINUOUS;
	case HWTIMER_CTRL_STOP:
		timer_stop(timer);
		break;
	default:
		ret = -RT_EINVAL;
		break;
	}

	return ret;
}

static const struct rt_hwtimer_ops drv_ops =
{
	.init = timer_init,
	.start = timer_start,
	.stop = timer_stop,
	.count_get = timer_counter_get,
	.control = timer_ctrl,
};

int rt_hw_timer_init(void)
{
	rt_err_t ret = RT_EOK;

	timer_plat_init(&timer0);

	timer0.hwtimer0.info = &drv_info;
	timer0.hwtimer0.ops = &drv_ops;
	ret = rt_device_hwtimer_register(&timer0.hwtimer0, timer0.name, &timer0);
	if (ret == RT_EOK)
		rt_kprintf("timer0 register success\n");
	else {
		rt_kprintf("timer0 register failed, status=%d\n", ret);
		ret = -RT_ERROR;;
	}

	return ret;
}
