/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_TIMER_H__
#define __DRV_TIMER_H__

#include "hal_timer.h"

typedef struct stf_timer {
	struct rt_hwtimer_device hwtimer0;
	struct timer_regs *base;
	uint32_t clk_rate; /* Timer APB clock frequency */
	int irq;
	char *name;
} stf_timer_t;

void timer_plat_init(struct stf_timer *timer);
int rt_hw_timer_init(void);

#endif /* __DRV_PWM_H__ */
