/*
 * Copyright (c) 2006-2022, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       		Notes
 * 2025-5-16      Walker Chen      	first version
 */
#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include <riscv_io.h>
#include "jh7110.h"
#include "board.h"
#include "drv_tempsensor.h"

static sfctemp_t stf_temp;

static void sfctemp_power_up(struct sfctemp *sfctemp)
{
	/* make sure we're powered down first */
	sys_writel(SFCTEMP_PD, sfctemp->regs);
	sys_udelay(1);

	sys_writel(0, sfctemp->regs);
	/* wait t_pu(50us) + t_rst(100ns) */
	sys_udelay(100);

	/* de-assert reset */
	sys_writel(SFCTEMP_RSTN, sfctemp->regs);
	sys_udelay(1); /* wait t_su(500ps) */
}

static void sfctemp_power_down(struct sfctemp *sfctemp)
{
	sys_writel(SFCTEMP_PD, sfctemp->regs);
}

static void sfctemp_run(struct sfctemp *sfctemp)
{
	sys_writel(SFCTEMP_RSTN | SFCTEMP_RUN, sfctemp->regs);
	sys_udelay(1);
}

static void sfctemp_stop(struct sfctemp *sfctemp)
{
	sys_writel(SFCTEMP_RSTN, sfctemp->regs);
}

static void sfctemp_get_temperature(struct sfctemp *sfctemp)
{
	long temp;

	temp = (long)((sys_readl(sfctemp->regs) & SFCTEMP_DOUT_MSK) >> SFCTEMP_DOUT_POS)
                * SFCTEMP_Y1000 / SFCTEMP_Z - SFCTEMP_K1000;

	rt_kprintf("Curren temperature : %u\n", temp);
}

void tempsensor_plat_init(struct sfctemp *temp)
{
	unsigned long sys_crg_base;

	sys_crg_base = SYS_CRG_BASE;
	temp->regs = (void *)0x120e0000;

	/* setting clock */
	sys_setbits(sys_crg_base + CLK_TEMP_SENSOR_APB, BIT(31));
	sys_setbits(sys_crg_base + CLK_TEMP_SENSOR_CORE, BIT(31));

	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, TEMPSENSOR_RST_APB_MASK, 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, TEMPSENSOR_RST_CORE_MASK, 0);
}

int rt_hw_tempsensor_init(void)
{
	rt_err_t ret = RT_EOK;

	tempsensor_plat_init(&stf_temp);

	sfctemp_power_up(&stf_temp);
	sfctemp_run(&stf_temp);

	return ret;
}


/* The following code is test program. */

static int tempsensor_sample(int argc, char *argv[])
{
	rt_err_t ret = RT_EOK;
	sfctemp_get_temperature(&stf_temp);

	return ret;
}

MSH_CMD_EXPORT(tempsensor_sample, temperature sensor sample);
