/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_RTC_H__
#define __DRV_RTC_H__

#include "hal_rtc.h"

typedef struct stf_rtc {
	rtc_regs_t *regs;
	rt_rtc_dev_t rtc_device;
	uint32_t clk;
	int irq_rtc;
	int irq_ms_pulse;
	int irq_sec_pulse;
	//wdt_callback callback;
	//void *arg;
} stf_rtc_t;

void rtc_plat_init(struct stf_rtc *rtc);
int rt_hw_rtc_init(void);

#endif /* __DRV_RTC_H__ */
