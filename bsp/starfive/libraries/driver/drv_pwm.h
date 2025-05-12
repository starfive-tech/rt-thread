/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_PWM_H__
#define __DRV_PWM_H__

#define PTC_EN      (1<<0)
#define PTC_ECLK    (1<<1)  /* 1:ptc_ecgt signal increment RPTC_CNTR. 0:system clock increment RPTC_CNTR. */
#define PTC_NEC     (1<<2)  /* gate:system clock or ptc_ecgt input signal to increment RPTC_CNTR. If gate function is enabled, PWM periods can be automatically adjusted with the capture input. */
#define PTC_OE      (1<<3)  /* enbale PWM output */
#define PTC_SIGNLE  (1<<4)  /* 1:single operation; 0:continue operation */
#define PTC_INTE    (1<<5)  /* Timer/Counter interrput enable */
#define PTC_INT     (1<<6)  /* interrupt status, write 1 to clear */
#define PTC_CNTRRST (1<<7)  /* 0:clear reset */
#define PTC_CAPTE   (1<<8)  /* ptc_capt to increment RPTC_CNTR.*/


#define U32_MAX          ((unsigned int)~0U)
#define NSEC_PER_SEC		1000000000L


typedef struct stf_pwm {
	struct rt_device_pwm pwm_device;
	void *regbase;
	uint32_t pwm_chip_offset;
	uint32_t clk_rate; /* PWM APB clock frequency */
	char *name;
} stf_pwm_t;

void pwm_plat_init(struct stf_pwm *pwm);
int rt_hw_pwm_init(void);

#endif /* __DRV_PWM_H__ */
