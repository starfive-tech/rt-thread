/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_WDT_H__
#define __DRV_WDT_H__

#include "hal_wdt.h"

typedef struct stf_wdt {
	wdt_regs_t *regs;
	rt_watchdog_t wdg;
	uint32_t clk;
	int irq;
	int run;
	//wdt_callback callback;
	void *arg;
} stf_wdt_t;

void watchdog_plat_init(struct stf_wdt *wdt);
int rt_hw_wdg_init(void);

#endif /* __DRV_WDT_H__ */
