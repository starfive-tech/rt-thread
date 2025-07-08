/*
 * Copyright (c) 2006-2022, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       		Notes
 * 2025-5-20      Walker Chen      	first version
 */
#include <rtthread.h>
#include <rthw.h>
#include <rtdevice.h>
#include <riscv_io.h>
#include <stdlib.h>

#include "board.h"
#include "jh7110.h"
#include "drv_trng.h"

struct starfive_trng stf_trng;
static volatile int trng_reseed_done = 0;
static volatile int trng_random_done = 0;

static void trng_irq_handler(int vector, void *param)
{
	uint32_t istat = 0;

	istat = sys_readl(stf_trng.regs + TRNG_ISTAT);
	if (istat & TRNG_SEED_DONE) {
		sys_writel(TRNG_SEED_DONE, stf_trng.regs + TRNG_ISTAT);
		trng_reseed_done = 1;
	}

	if (istat & TRNG_RAND_DONE) {
		sys_writel(TRNG_RAND_DONE, stf_trng.regs + TRNG_ISTAT);
		trng_random_done = 1;
	}

	//rt_kprintf("int status: 0x%x\n", istat);
}


static void trng_plat_init(struct starfive_trng *trng)
{
	unsigned long stg_crg_base;

	trng->regs = (void *)0x1600C000;
	trng->irq = 30;

	/* setting clock */
	stg_crg_base = STG_CRG_BASE;
	sys_setbits(stg_crg_base + JH7110_STGCLK_SEC_AHB, BIT(31));
	sys_setbits(stg_crg_base + JH7110_STGCLK_SEC_MISC_AHB, BIT(31));

	/* setting reset */
	sys_clrsetbits(stg_crg_base + STG_CRG_RESET0, JH7110_STGRST_SEC_AHB, 0);
}

int rt_hw_trng_init(void)
{
	rt_err_t ret = RT_EOK;

	trng_plat_init(&stf_trng);

	/* setup IRQ */
	rt_hw_interrupt_install(stf_trng.irq, trng_irq_handler, &stf_trng, "trng_irq");
	rt_hw_interrupt_umask(stf_trng.irq);

	return ret;
}

static int trng_setup(struct starfive_trng *trng)
{
	uint32_t mode, smode, intr = 0;

	//disable Auto Request/Age register
	sys_writel(AUTOAGE_DISABLED, trng->regs + TRNG_AUTOAGE);
	sys_writel(AUTOREQ_DISABLED, trng->regs + TRNG_AUTOREQ);

	//clear status register
	sys_writel(TRNG_IE_ALL, trng->regs + TRNG_ISTAT);

	intr  = sys_readl(trng->regs + TRNG_IE);
	mode  = sys_readl(trng->regs + TRNG_MODE);
	smode = sys_readl(trng->regs + TRNG_SMODE);

	switch (trng->mode) {
	case PRNG_128BIT:
		mode &= ~TRNG_256BIT;
		break;
	case PRNG_256BIT:
		mode |= TRNG_256BIT;
		break;
	default:
		rt_kprintf("Use Default mode PRNG_256BIT\r\n");
		mode |= TRNG_256BIT;
		break;
	}

	if (trng->mission)
		smode |= TRNG_MISSION_MODE;

	if (trng->reseed == NONCE_RESEED)
		smode |= TRNG_NONCE_MODE;

	if (trng->opmode == INT_MODE)
		intr |= TRNG_IE_ALL | TRNG_GLBL_IE;

	sys_writel(mode, trng->regs + TRNG_MODE);
	sys_writel(smode, trng->regs + TRNG_SMODE);
	sys_writel(intr, trng->regs + TRNG_IE);

	return 0;
}

static int is_reseed_done(struct starfive_trng *trng)
{
	uint32_t stat;

	if (trng->opmode == POLL_MODE) {
		stat = sys_readl(trng->regs + TRNG_STAT);
		if (stat & RAND_SEEDED)
			trng_reseed_done = 1;
	}

	return (trng_reseed_done == 1);
}

static int trng_random_reseed(struct starfive_trng *trng)
{
	sys_writel(TRNG_EXEC_RANDRESEED, trng->regs + TRNG_CTRL);

	do {
		sys_udelay(50);
	} while (!is_reseed_done(trng));
	trng_reseed_done = 0;

	return 0;
}

static int trng_nonce_reseed(struct starfive_trng *trng,
			     const void *nonce_in, int random_len)
{
	uint32_t addr = TRNG_SEED0;
	uint32_t *data = (uint32_t *)nonce_in;
	int len = random_len;

	sys_writel(TRNG_EXEC_NONCRESEED, trng->regs + TRNG_CTRL);
	for (; len >= 4; len -= 4) {
		sys_writel(*data++, trng->regs + addr);
		addr += 4;
	}

	do {
		sys_udelay(50);
	} while (!is_reseed_done(trng));
	trng_reseed_done = 0;

	return 0;
}

static void trng_start(struct starfive_trng *trng)
{
	sys_writel(TRNG_GENE_RANDOM, trng->regs + TRNG_CTRL);
}

static void trng_stop(struct starfive_trng *trng)
{
	sys_writel(0, trng->regs + TRNG_CTRL);
}

static inline int is_random_done(struct starfive_trng *trng)
{
	uint32_t stat;

	if (trng->opmode == POLL_MODE) {
		stat = sys_readl(trng->regs + TRNG_STAT);
		if((stat & RAND_GENERATING) != RAND_GENERATING)
			trng_random_done = 1;

	}

	return (trng_random_done == 1);
}

static int trng_wait(struct starfive_trng *trng)
{
	do {
		sys_udelay(50);
	} while (!is_random_done(trng));
	trng_random_done = 0;

	return 0;
}

static int trng_get_random(struct starfive_trng *trng, void *random_out, int random_len)
{
	uint32_t addr = TRNG_RAND0;
	uint32_t len = random_len;
	uint32_t *data = (uint32_t *)random_out;

	for (; len >= 4; len -= 4) {
		*data++ = sys_readl(trng->regs + addr);
		addr += 4;
	}

	return 0;
}

static int check_result(uint32_t *random, int len)
{
	int cnt;

	for (cnt = 0; cnt < (len/4); cnt++) {
		if (random[cnt] == 0) {
			rt_kprintf("Result not Expected\r\n");
			return -1;
		}
	}

	return 0;
}

/* The following code is test program. */
static int trng_sample(int argc, char *argv[])
{
	rt_err_t ret = RT_EOK;
	const int len = 32;
	struct starfive_trng *dev = &stf_trng;
	uint32_t trng_nonce[8] = {
		0xcefaedfe, 0xefbeadde, 0xcefaedfe, 0xefbeadde,
		0xd2daadab, 0x00000000, 0x00000000, 0x00000000,
	};

	uint32_t *buf = (uint32_t *)malloc(len);
	memset(buf, 0x0, len);

	/* test poll mode */
	rt_kprintf("Test TRNG poll mode...\n");
	stf_trng.mode = PRNG_256BIT;
	stf_trng.opmode = POLL_MODE;
	stf_trng.reseed = RANDOM_RESEED;
	stf_trng.mission = 0;
	trng_setup(dev);

	trng_random_reseed(dev);
	trng_start(dev);
	trng_wait(dev);
	trng_get_random(dev, buf, len);
	ret = check_result(buf, len);
	if (!ret)
		rt_kprintf("TRNG (poll mode) generate random number success!\n\n");
	trng_stop(dev);

	/* test interrupt mode */
	rt_kprintf("Test TRNG interrupt mode...\n");
	stf_trng.opmode = INT_MODE;
	trng_setup(dev);
	trng_random_reseed(dev);
	trng_start(dev);
	trng_wait(dev);
	trng_get_random(dev, buf, len);
	ret = check_result(buf, len);
	if (!ret)
		rt_kprintf("TRNG (interrupt mode) generate random number success!\n\n");

	/* test nonce mode */
	rt_kprintf("Test TRNG nonce mode...\n");
	stf_trng.opmode = POLL_MODE;
	stf_trng.reseed = NONCE_RESEED;
	stf_trng.mission = 1;
	trng_setup(dev);
	trng_nonce_reseed(dev, trng_nonce, sizeof(trng_nonce));
	trng_start(dev);
	trng_wait(dev);
	trng_get_random(dev, buf, len);
	ret = check_result(buf, len);
	if (!ret)
		rt_kprintf("TRNG (nonce mode) generate random number success!\n\n");


	return ret;
}

MSH_CMD_EXPORT(trng_sample, trng sample);
