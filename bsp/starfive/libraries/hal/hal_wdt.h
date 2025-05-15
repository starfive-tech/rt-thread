/*
* Copyright (c) 2019-2025 StarFive Technology Co., Ltd. ALL rights reserved.
*/

#ifndef __HAL_WDT_H__
#define __HAL_WDT_H__

#include "hal_io.h"

#define WDT_INT_INTEN	(1<<0)
#define WDT_INT_RESEN	(1<<1)
#define WDT_MSEC_TO_COUNT(msec, clk)   (msec*(clk/1000))
#define WDT_SEC_TO_COUNT(sec, clk)   (sec*clk)

typedef struct {
	/* TODO: add wdt arm registers define */
	__IO uint32_t wdog_load;        /*!< Watchdog load register,  offset=0x00 */
	__I uint32_t wdog_value;        /*!< The current value for the watchdog counter,offset=0x04 */
	__IO uint32_t wdog_control;     /*!< Watchdog control register, offset=0x08 */
	__O uint32_t wdog_int_clr;      /*!< Clears the watchdog interrupt, offset=0x0C */
	__I uint32_t wdog_ris;          /*!< Watchdog raw interrupt status, offset=0x10 */
	__I uint32_t wdog_mis;          /*!< Watchdog masked interrupt status, offset = 0x14  */
	uint8_t rsvd_0[3048];           /*!< Reserved, offset = 0x18 -0xBFC */
	__IO uint32_t wdog_lock;        /*!< Watchdog lock register, offset = 0xC00 */
	uint8_t rsvd_1[764];            /*!< Reserved, offset = 0xC04 -0xEFC */
	__IO uint32_t wdog_itcr;        /*!< Integration test control register, offset = 0xF00 */
	__O uint32_t wdog_itop;         /*!< Integration test output set register, offset = 0xF04 */
} wdt_regs_t;

void hal_watchdog_init(void);
void hal_watchdog_stop(wdt_regs_t *regs);
void hal_watchdog_start(wdt_regs_t *regs, uint32_t timeout);
void hal_watchdog_keepalive(wdt_regs_t *regs, uint32_t timeout);
void hal_watchdog_clr_status(wdt_regs_t *regs);
//int hal_watchdog_is_running(void);
#endif /* __HAL_WDT_H__ */
