/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-05-16         Walker Chen	first version
 */

#include <stdio.h>
#include <string.h>
#include <riscv_io.h>

#include "hal_soc.h"
#include "hal_rtc.h"

static uint32_t to_bcd(uint32_t val)
{
	uint32_t val_save = val;
	uint32_t bcd = 0;
	uint32_t digit = 0;
	int i;

	for (i = 0; val > 0; i += 4, val /= 10) {
		digit = val % 10;
		bcd |= digit << i;
	}

	return bcd;
}

static uint32_t from_bcd(uint32_t bcd)
{
	uint32_t val = 0;
	uint32_t digit = 0;
	int i = 0;

	for (i = 8*sizeof(bcd) - 4; i >= 0 ; i -= 4) {
		digit = (bcd >> i) & 0xf; // 4 bits for a dec digit
		val = val * 10 + digit;
	}

	return val;
}

void hal_rtc_init(rtc_regs_t *regs)
{
	uint32_t val;

	val = sys_readl(&regs->cfg_rtc);
	sys_writel(val | CFG_RTC_ENABLE, &regs->cfg_rtc);
}

void hal_rtc_get_datetime(rtc_regs_t *regs, rtc_time_t *tm)
{
	uint32_t val;
	uint32_t year_bcd;
	uint32_t month_bcd;
	uint32_t day_bcd;
	uint32_t hour_bcd;
	uint32_t minute_bcd;
	uint32_t second_bcd;
	int latch_state_start, latch_state_end;

	/*
	 * IRQ_1SEC_IRQ val is equal to rtc latch state;
	 * when latch state goes from 0 to 1, rtc time and date change so,
	 * we read rtc time and date should check latch state IRQ_1SEC_IRQ, 
	 * latch state: _____________|¯¯¯¯¯¯¯¯¯¯¯¯¯
	 * rtc_date: <--old val-->|<--new val-->
	 * rtc_time: <--old val-->|<--new val-->
	 */
read_again:
	latch_state_start = (sys_readl(&regs->irq_status) & IRQ_1SEC_IRQ) == 0 ? 0 : 1;

	// read date
	val = sys_readl(&regs->rtc_date);
	year_bcd = (((val >> DATE_YEAR10_SHIFT) << 4) | (val >> DATE_YEAR01_SHIFT)) &
			DATE_YEAR_MASK;
	month_bcd = (((val >> DATE_MONTH10_SHIFT) << 4) | (val >> DATE_MONTH01_SHIFT)) &
			DATE_MONTH_MASK;
	day_bcd = (((val >> DATE_DAY10_SHIFT) << 4) | (val >> DATE_DAY01_SHIFT)) &
			DATE_DAY_MASK;

	/* the number of years since 1900, but this module is since 2000  */
	tm->tm_year = from_bcd(year_bcd) + 100;
	tm->tm_mon = from_bcd(month_bcd) - 1;
	tm->tm_mday = from_bcd(day_bcd);

	// read time
	val = sys_readl(&regs->rtc_time);
	hour_bcd = (((val >> TIME_HOUR10_SHIFT) << 4) | (val >> TIME_HOUR01_SHIFT)) &
			TIME_HOUR_MASK;
	minute_bcd = (((val >> TIME_MINUTE10_SHIFT) << 4) | (val >> TIME_MINUTE01_SHIFT)) &
			TIME_MINUTE_MASK;
	second_bcd = (((val >> TIME_SECOND10_SHIFT) << 4) | (val >> TIME_SECOND01_SHIFT)) &
			TIME_SECOND_MASK;
	tm->tm_hour = from_bcd(hour_bcd);
	tm->tm_min = from_bcd(minute_bcd);
	tm->tm_sec = from_bcd(second_bcd);

	latch_state_end = (sys_readl(&regs->irq_status)&IRQ_1SEC_IRQ) == 0 ? 0 : 1;

	if (latch_state_start == 0 && latch_state_end == 1)
		goto read_again;

	//printf("rtc_date (yy-mm-dd): %02d-%02d-%02d (BCD: %x-%x-%x)\n",
	//	tm->tm_year+1900, tm->tm_mon+1, tm->tm_mday, year_bcd, month_bcd, day_bcd);
	//printf("rtc_time (hh:mm:ss): %02d:%02d:%02d (BCD: %x:%x:%x)\n\n",
	//	tm->tm_hour, tm->tm_min, tm->tm_sec, hour_bcd, minute_bcd, second_bcd);
}

int hal_rtc_set_datetime(rtc_regs_t *regs, rtc_time_t *tm)
{
	uint32_t date, val;
	uint32_t year_bcd;
	uint32_t month_bcd;
	uint32_t day_bcd;
	uint32_t hour_bcd;
	uint32_t minute_bcd;
	uint32_t second_bcd;

	/* the number of years since 1900, but this module is since 2000 */
	year_bcd = to_bcd(tm->tm_year - 100);
	month_bcd = to_bcd(tm->tm_mon);
	day_bcd = to_bcd(tm->tm_mday);
	date = ((year_bcd >> 4) << DATE_YEAR10_SHIFT) | ((year_bcd & 0xf) << DATE_YEAR01_SHIFT);
	date |= ((month_bcd >> 4) << DATE_MONTH10_SHIFT) | ((month_bcd & 0xf) << DATE_MONTH01_SHIFT);
	date |= ((day_bcd >> 4) << DATE_DAY10_SHIFT) | ((day_bcd & 0xf) << DATE_DAY01_SHIFT);
	sys_writel(date, &regs->cfg_date);

	hour_bcd = to_bcd(tm->tm_hour);
	minute_bcd = to_bcd(tm->tm_min);
	second_bcd = to_bcd(tm->tm_sec);
	val = ((hour_bcd >> 4) << TIME_HOUR10_SHIFT) | ((hour_bcd & 0xf) << TIME_HOUR01_SHIFT);
	val |= ((minute_bcd >> 4) << TIME_MINUTE10_SHIFT) | ((minute_bcd & 0xf) << TIME_MINUTE01_SHIFT);
	val |= ((second_bcd >> 4) << TIME_SECOND10_SHIFT) | ((second_bcd & 0xf) << TIME_SECOND01_SHIFT);
	sys_writel(val, &regs->cfg_time);

	//update pulse
	val = sys_readl(&regs->irq_event);
	sys_writel(val | IRQ_EVENT_UPDATE_PULSE, &regs->irq_event);

	//wait update latch
	while (sys_readl(&regs->irq_status) & IRQ_1SEC_IRQ);

	return 0;
}

