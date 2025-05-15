/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Copyright (c) 2025 StarFive Technology Co., Ltd.
 */

#ifndef __HAL_TIMER_H__
#define __HAL_TIMER_H__

#include "hal_io.h"

typedef enum {
	RUN_MODE_CONTINUOUS = 0,
	RUN_MODE_SINGLE = 1
} timer_run_mode_t;

typedef struct timer_regs {
	uint32_t int_status;//0x00,  RO[0:4]: Interrupt Status for channel0~4
	uint32_t control;   //0x04+i*0x10, RW[0]: 0-continuous run, 1-single run
	uint32_t load_reg;      //0x08+i*0x10, RW: load value to counter
	uint32_t res0;          //0x0c+i*0x10,
	uint32_t enable_reg;        //0x10+i*0x10, RW[0]: timer enable register
	uint32_t reload_reg;        //0x14 + i * 0x10, RW: write 1 or 0 both reload counter
	uint32_t timer_value;   //0x18 + i * 0x10, RO: timer value register
	uint32_t res1;              //0x1c
	uint32_t interrupt_clr;  //0x20, RW: timer interrupt clear register
	uint32_t interrupt_mask; //0x24, RW[0]: timer interrupt mask register
	uint32_t res3[5];
	uint32_t watchdog_lock;  //0x3c+i*0x40 watchdog use ONLY
	uint32_t res4;          //0x40+i*0x40
} timer_regs_t;


typedef struct stf_timer_cfg {
	uint32_t int_en;
	uint32_t run_mode;
	uint32_t count; /* TODO: time value */
	void (*callback)(void*);
	void *arg;
} stf_timer_cfg_t;

/***************************** Function Declare ******************************/
/** @defgroup Timer_Public_Function_Declare Public Function Declare
 */

void hal_timer_enable(timer_regs_t *regs, uint8_t enable);
void hal_timer_set(timer_regs_t *regs, uint32_t id, struct stf_timer_cfg *cfg);
void hal_timer_start(timer_regs_t *regs);
void hal_timer_stop(timer_regs_t *regs, uint32_t id);
uint32_t hal_timer_get_val(timer_regs_t *regs);
void hal_timer_clear_int_status(timer_regs_t *regs);

#endif
