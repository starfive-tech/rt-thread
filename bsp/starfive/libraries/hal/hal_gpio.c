/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-04-16         Walker Chen	first version
 */

#include <stdio.h>
#include <string.h>
#include <riscv_io.h>

#include "board.h"
#include "hal_soc.h"
#include "hal_io.h"
#include "hal_gpio.h"

//#define BIT(n)			(1 << (n % 32))

#define GENERAL_MASK		(0xff)

#define GPIO_LINE_DIRECTION_OUT 0
#define GPIO_LINE_DIRECTION_IN  1

#define JH7110_SYS_GPO_PDA_0_74_CFG	0x120
#define JH7110_SYS_GPO_PDA_89_94_CFG	0x284

#define PAD_GMAC1_MDC		75
#define PAD_GMAC1_TXC		88
#define PAD_QSPI_DATA3		94

/* pad control bits */
#define JH7110_PADCFG_POS	BIT(7)
#define JH7110_PADCFG_SMT	BIT(6)
#define JH7110_PADCFG_SLEW	BIT(5)
#define JH7110_PADCFG_PD	BIT(4)
#define JH7110_PADCFG_PU	BIT(3)
#define JH7110_PADCFG_BIAS	(JH7110_PADCFG_PD | JH7110_PADCFG_PU)
#define JH7110_PADCFG_DS_MASK	GENMASK(2, 1)
#define JH7110_PADCFG_DS_2MA	(0U << 1)
#define JH7110_PADCFG_DS_4MA	BIT(1)
#define JH7110_PADCFG_DS_8MA	(2U << 1)
#define JH7110_PADCFG_DS_12MA	(3U << 1)
#define JH7110_PADCFG_IE	BIT(0)

#define IOMUX_GPIO_IRQ		86

static struct gpio_irq gpio_irq[HAL_GPIO_NUM];

static struct gpio_irq *get_gpio_instance(int i)
{
	return &gpio_irq[i];
}

/*
static unsigned long get_iomux_base(void)
{
	unsigned long sys_iomux_base;

	sys_iomux_base = SYS_IOMUX_BASE;
	return sys_iomux_base;
}
*/

static int jh7110_sys_get_padcfg_base(unsigned int pin)
{
	if (pin < PAD_GMAC1_MDC)
		return JH7110_SYS_GPO_PDA_0_74_CFG;
	else if (pin > PAD_GMAC1_TXC && pin <= PAD_QSPI_DATA3)
		return JH7110_SYS_GPO_PDA_89_94_CFG;
	else
		return -1;
}

static void jh7110_padcfg_rmw(unsigned int pin, unsigned int mask, unsigned int value)
{
	unsigned long base = get_iomux_base();
	void *reg;
	int padcfg_base;

	padcfg_base = jh7110_sys_get_padcfg_base(pin);
	if (padcfg_base < 0)
		return;

	reg = (void *)(base + padcfg_base + 4 * pin);
	value &= mask;

	sys_clrsetbits(reg, mask, value);
}

void hal_set_gpiomux(unsigned int pin, unsigned int din,
		     unsigned int dout, unsigned int doen)
{
	unsigned long base = get_iomux_base();
	unsigned int offset = 4 * (pin / 4);
	unsigned int shift  = 8 * (pin % 4);
	unsigned int dout_mask = GENERAL_MASK << shift;
	unsigned int done_mask = GENERAL_MASK << shift;
	unsigned int ival, imask;
	void *reg_dout;
	void *reg_doen;
	void *reg_din;

	reg_dout = (void *)(base + OUTPUT_BASE + offset);
	reg_doen = (void *)(base + OUTEN_BASE + offset);
	dout <<= shift;
	doen <<= shift;
	if (din != GPI_NONE) {
		unsigned int ioffset = 4 * (din / 4);
		unsigned int ishift  = 8 * (din % 4);

		reg_din = (void *)(base + INPUT_BASE + ioffset);
		ival = (pin + 2) << ishift;
		imask = GENERAL_MASK << ishift;
	} else {
		reg_din = NULL;
	}

	sys_clrsetbits(reg_dout, dout_mask, dout);
	sys_clrsetbits(reg_doen, done_mask, doen);
	if (reg_din)
		sys_clrsetbits(reg_din, imask, ival);
}

int hal_gpio_get_direction(int gpio)
{
	unsigned long base = get_iomux_base();
	unsigned int offset = 4 * (gpio / 4);
	unsigned int shift  = 8 * (gpio % 4);
	void *addr;

	addr = (void *)(base + OUTEN_BASE + offset);
	unsigned int doen = sys_readl(addr);

	doen = (doen >> shift) & GENERAL_MASK;

	return doen == GPOEN_ENABLE ?
		GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

int hal_gpio_set_value(int gpio, uint8_t value)
{
	unsigned long base = get_iomux_base();
	unsigned int offset = 4 * (gpio / 4);
	unsigned int shift  = 8 * (gpio % 4);
	void *reg_dout = (void *)(base + OUTPUT_BASE + offset);
	unsigned int dout = (value ? GPOUT_HIGH : GPOUT_LOW) << shift;
	unsigned int mask = GENERAL_MASK << shift;

	sys_clrsetbits(reg_dout, mask, dout);

/*
	int n, shift;
	uint32_t dout = value ? GPO_HIGH : GPO_LOW;

	if (gpio < RGPIO_BEGIN) {
		n = gpio >> 2;
		shift = (gpio & 3) << 3;
		sys_modl(gpio_regs->dout+n, 0x7f<<shift, dout<<shift);
	} else {
		int rgpio = gpio - RGPIO_BEGIN;
		shift = rgpio << 3;
		sys_modl(&rgpio_regs->dout, 0xf<<shift, dout<<shift);
	}
*/
	return 0; 
}

static int jh7110_gpio_input_get(int gpio)
{
	unsigned long base = get_iomux_base();
	void *reg = (void *) (base + JH7110_SYS_GPIOIN
			+ 4 * (gpio / 32));

	return !!(sys_readl(reg) & BIT(gpio % 32));
}

static int jh7110_gpio_output_get(int gpio)
{
	unsigned long base = get_iomux_base();
	unsigned int offset = 4 * (gpio / 4);
	unsigned int shift  = 8 * (gpio % 4);
	unsigned int dout_mask = GENERAL_MASK << shift;
	unsigned int dout;
	void *addr;

	addr = (void *)(base + OUTPUT_BASE + offset);
	dout = (sys_readl(addr) >> shift) & GENERAL_MASK;

	return dout;
}

int hal_gpio_get_value(int gpio)
{
	int value;

	if (hal_gpio_get_direction(gpio) == GPIO_LINE_DIRECTION_OUT)
		value = jh7110_gpio_output_get(gpio);
	else
		value = jh7110_gpio_input_get(gpio);
	return value;
/*
	if (gpio < RGPIO_BEGIN) {
		uint32_t n = gpio >> 5;
		uint32_t shift = gpio & 0x1f;
		return (uint8_t)((gpio_regs->din[n] >> shift) & 1);
	} else {
		int rgpio = gpio - RGPIO_BEGIN;
		return (uint8_t)((rgpio_regs->din >> rgpio) & 1);
	}
*/
}

void hal_gpio_direction_input(int gpio)
{
	/* enable input and schmitt trigger */
	jh7110_padcfg_rmw(gpio,
			  JH7110_PADCFG_IE | JH7110_PADCFG_SMT,
			  JH7110_PADCFG_IE | JH7110_PADCFG_SMT);

	hal_set_gpiomux(gpio, GPI_NONE, GPOUT_LOW, GPOEN_DISABLE);
}

int hal_gpio_direction_output(int gpio, int value)
{
	/* Configure gpio direction as output */
	hal_set_gpiomux(gpio,
			GPI_NONE, value ? GPOUT_HIGH : GPOUT_LOW,
			GPOEN_ENABLE);

	/* disable input, schmitt trigger and bias */
	jh7110_padcfg_rmw(gpio,
			  JH7110_PADCFG_IE | JH7110_PADCFG_SMT |
			  JH7110_PADCFG_BIAS, 0);
	return 0;
}

void hal_gpio_set_pull(int gpio, gpio_pull_status_t pull)
{
	uint16_t mask, value;

	mask = 0;
	value = 0;

	switch (pull) {
	case GPIO_PULL_DOWN_DISABLED:
		mask |= JH7110_PADCFG_BIAS;
		value &= ~JH7110_PADCFG_BIAS;
		break;
	case GPIO_PULL_DOWN:
		mask |= JH7110_PADCFG_BIAS;
		value = (value & ~JH7110_PADCFG_BIAS) | JH7110_PADCFG_PD;
		break;
	case GPIO_PULL_UP:
		mask |= JH7110_PADCFG_BIAS;
		value = (value & ~JH7110_PADCFG_BIAS) | JH7110_PADCFG_PU;
		break;
	}

	jh7110_padcfg_rmw(gpio, mask, value);
}

void hal_gpio_input_enable(int gpio)
{
	jh7110_padcfg_rmw(gpio, JH7110_PADCFG_IE, JH7110_PADCFG_IE);
}

void hal_gpio_input_disable(int gpio)
{
	jh7110_padcfg_rmw(gpio, JH7110_PADCFG_IE, 0);
}

void hal_gpio_set_schmitt(int gpio, int enable)
{
	uint16_t mask, value = 0;

	mask = JH7110_PADCFG_SMT;
	value &= ~JH7110_PADCFG_SMT;

	if (enable)
		value |= JH7110_PADCFG_SMT;

	jh7110_padcfg_rmw(gpio, mask, value);
}

void hal_gpio_slew_rate_enable(int gpio, int enable)
{
	if (enable)
		jh7110_padcfg_rmw(gpio, JH7110_PADCFG_SLEW, JH7110_PADCFG_SLEW);
	else
		jh7110_padcfg_rmw(gpio, JH7110_PADCFG_SLEW, 0);
}

int hal_gpio_set_drive_level(int gpio, gpio_driving_level_t level)
{
	int ret = 0;
	uint16_t mask, value = 0;

	mask = JH7110_PADCFG_DS_MASK;
	value |= (level << 1);
	jh7110_padcfg_rmw(gpio, mask, value);

	return ret;
}

int hal_gpio_get_drive_level(int gpio, gpio_driving_level_t *level)
{
	int ret = 0;

	if (NULL == level) {
		ret = -1;
		return ret;
	}

	return ret;
}

static void jh7110_irq_ack(int gpio)
{
	void *base =  (void *)(get_iomux_base() + 4 * (gpio / 32));
	unsigned int mask = BIT(gpio % 32);

	sys_clrsetbits(base + JH7110_SYS_GPIOIC0, mask, ~mask);
	sys_clrsetbits(base + JH7110_SYS_GPIOIC0, mask, mask);
}

static void jh7110_irq_mask(int gpio)
{
	void *base = (void *)(get_iomux_base() + 4 * (gpio / 32));
	unsigned int mask = BIT(gpio % 32);

	sys_clrbits(base + JH7110_SYS_GPIOIE0, mask);
}

static void jh7110_irq_unmask(int gpio)
{
	void *base = (void *)(get_iomux_base() + 4 * (gpio / 32));
	unsigned int mask = BIT(gpio % 32);

	sys_clrsetbits(base + JH7110_SYS_GPIOIE0, mask, mask);
}

int hal_gpio_to_irq(int gpio)
{
	return IOMUX_GPIO_IRQ;
}

void hal_set_irq_mode(int pin, unsigned char mode,
			void (*hdr)(void *args), void *args)
{
	void *base = (void *)(get_iomux_base() + 4 * (pin / 32));
	unsigned int mask = BIT(pin % 32);
	unsigned int irq_type, edge_both, polarity;

	if ((gpio_irq[pin].mode == mode) &&
		(gpio_irq[pin].irq_cb == hdr) &&
		(gpio_irq[pin].arg == args))
		return;

	if (gpio_irq[pin].mode == mode) {
		if (gpio_irq[pin].irq_cb != hdr)
			gpio_irq[pin].irq_cb = hdr;
		gpio_irq[pin].arg = args;
		return;
	}

	switch (mode) {
	case IRQ_MODE_RISING:
		irq_type  = mask; /* 1: edge triggered */
		edge_both = 0;    /* 0: single edge */
		polarity  = mask; /* 1: rising edge */
		break;
	case IRQ_MODE_FALLING:
		irq_type  = mask; /* 1: edge triggered */
		edge_both = 0;    /* 0: single edge */
		polarity  = 0;    /* 0: falling edge */
		break;
	case IRQ_MODE_RISING_FALLING:
		irq_type  = mask; /* 1: edge triggered */
		edge_both = mask; /* 1: both edges */
		polarity  = 0;    /* 0: ignored */
		break;
	case IRQ_MODE_HIGH_LEVEL:
		irq_type  = 0;    /* 0: level triggered */
		edge_both = 0;    /* 0: ignored */
		polarity  = mask; /* 1: high level */
		break;
	case IRQ_MODE_LOW_LEVEL:
		irq_type  = 0;    /* 0: level triggered */
		edge_both = 0;    /* 0: ignored */
		polarity  = 0;    /* 0: low level */
		break;
	default:
		return;
	}

	sys_clrsetbits(base + JH7110_SYS_GPIOIS0, mask, irq_type);
	sys_clrsetbits(base + JH7110_SYS_GPIOIBE0, mask, edge_both);
	sys_clrsetbits(base + JH7110_SYS_GPIOIEV0, mask, polarity);

	if (gpio_irq[pin].irq_cb != hdr)
		gpio_irq[pin].irq_cb = hdr;
	gpio_irq[pin].arg = args;
}

void hal_gpio_irq_detach(int gpio)
{
	jh7110_irq_mask(gpio);
	jh7110_irq_ack(gpio);

	gpio_irq[gpio].mode = -1;
	gpio_irq[gpio].irq_cb = NULL;
	gpio_irq[gpio].arg = NULL;
}

int hal_gpio_irq_enable(int gpio, unsigned char enabled)
{
	if (enabled)
		jh7110_irq_unmask(gpio);
	else
		jh7110_irq_mask(gpio);

	return 0;
}

void hal_gpio_irq_init(void)
{
	void *base = (void *)get_iomux_base();
	int i;

	/* mask all GPIO interrupts */
	sys_writel(0U, base + JH7110_SYS_GPIOIE0);
	sys_writel(0U, base + JH7110_SYS_GPIOIE1);

	/* clear edge interrupt flags */
	sys_writel(~0U, base + JH7110_SYS_GPIOIC0);
	sys_writel(~0U, base + JH7110_SYS_GPIOIC1);

	/* enable GPIO interrupts */
	sys_writel(1U, base + JH7110_SYS_GPIOEN);

	for (i = 0; i < HAL_GPIO_NUM; i++)
		gpio_irq[i].mode = -1;
}

void hal_gpio_irq_handler(void *param)
{
	void *base = (void *)get_iomux_base();
	struct gpio_irq *gpio_irq;
	unsigned int mis, pin;
	int i;

	mis = sys_readl(base + JH7110_SYS_GPIOMIS0);
	for (i = 0; i < 32; i++) {
		if (mis & BIT(i)) {
			jh7110_irq_ack(i);
			gpio_irq = get_gpio_instance(i);
			if (gpio_irq->irq_cb)
				gpio_irq->irq_cb(gpio_irq->arg);
		}
	}

	mis = sys_readl(base + JH7110_SYS_GPIOMIS1);
	for (i = 0; i < 32; i++) {
		if (mis & BIT(i)) {
			jh7110_irq_ack(i + 32);
			gpio_irq = get_gpio_instance(i + 32);
			if (gpio_irq->irq_cb)
				gpio_irq->irq_cb(gpio_irq->arg);
		}
	}
}
