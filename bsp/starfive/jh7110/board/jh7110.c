
#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>
#include "jh7110.h"
#include "board.h"
#include <riscv_io.h>
#include "tick.h"

#include "hal_gpio.h"
#include "drv_gpio.h"
#include "drv_uart.h"
#ifdef BSP_USING_RPMSG_LITE
#include "rpmsg_platform.h"
#endif
#if defined(BSP_USING_GMAC)
#include "hal_gmac.h"
#endif
#if defined(BSP_USING_CAN)
#include "drv_can.h"
#endif
#if defined(BSP_USING_PCIE)
#include "hal_pcie.h"
#endif
#if defined(BSP_USING_I2C)
#include "drv_i2c.h"
#endif
#if defined(BSP_USING_SPI)
#include "drv_spi.h"
#endif
#if defined(BSP_USING_QSPI)
#include "drv_qspi.h"
#endif
#if defined(BSP_USING_PWM)
#include "drv_pwm.h"
#endif
#if defined(BSP_USING_TIMER)
#include "drv_timer.h"
#endif
#if defined(BSP_USING_WDT)
#include "drv_wdt.h"
#endif
#if defined(BSP_USING_RTC)
#include "drv_rtc.h"
#endif
#if defined(BSP_USING_SENSOR)
#include "drv_tempsensor.h"
#endif
#include "drv_trng.h"
#if defined(BSP_USING_SDIO)
#include "drv_sdmmc.h"
#endif

unsigned long sys_crg_base;
unsigned long sys_syscon_base;
unsigned long aon_crg_base;
unsigned long sys_iomux_base;
unsigned long stg_crg_base;
unsigned long stg_syscon_base;

#if defined(BSP_USING_PCIE)
unsigned int STG_ARFUNC_OFFSET[2] = {0xc0, 0x270};
unsigned int STG_AWFUNC_OFFSET[2] = {0xc4, 0x274};
unsigned int STG_RP_REP_OFFSET[2] = {0x130, 0x2e0};
unsigned int STG_LIN_ST_OFFSET[2] = {0x1b8, 0x368};
#endif

#define ROUNDUP(a, b) ((((a)-1)/(b) +1)*(b))
#define CAN_DEAULT_RATE 40000000

struct jh7110_pll_regvals {
        uint32_t dacpd;
        uint32_t dsmpd;
        uint32_t fbdiv;
        uint32_t frac;
        uint32_t postdiv1;
        uint32_t prediv;
};

struct jh7110_pll_info {
        struct {
                unsigned int pd;
                unsigned int fbdiv;
                unsigned int frac;
                unsigned int prediv;
        } offsets;
        struct {
                uint32_t dacpd;
                uint32_t dsmpd;
                uint32_t fbdiv;
        } masks;
        struct {
                char dacpd;
                char dsmpd;
                char fbdiv;
        } shifts;
};

#define JH7110_PLL(_idx)                              			\
        [_idx] = {                                                      \
                .offsets = {                                            \
                        .pd = JH7110_PLL##_idx##_PD_OFFSET,             \
                        .fbdiv = JH7110_PLL##_idx##_FBDIV_OFFSET,       \
                        .frac = JH7110_PLL##_idx##_FRAC_OFFSET,         \
                        .prediv = JH7110_PLL##_idx##_PREDIV_OFFSET,     \
                },                                                      \
                .masks = {                                              \
                        .dacpd = JH7110_PLL##_idx##_DACPD_MASK,         \
                        .dsmpd = JH7110_PLL##_idx##_DSMPD_MASK,         \
                        .fbdiv = JH7110_PLL##_idx##_FBDIV_MASK,         \
                },                                                      \
                .shifts = {                                             \
                        .dacpd = JH7110_PLL##_idx##_DACPD_SHIFT,        \
                        .dsmpd = JH7110_PLL##_idx##_DSMPD_SHIFT,        \
                        .fbdiv = JH7110_PLL##_idx##_FBDIV_SHIFT,        \
                },                                                      \
        }

static const struct jh7110_pll_info jh7110_plls[] = {
        JH7110_PLL(0),
        JH7110_PLL(1),
        JH7110_PLL(2),
};

#ifdef BSP_USING_GMAC1
static void gmac1_plat_init()
{
	/* clk init */
	sys_setbits(sys_crg_base + GMAC1_CLK_AHB, BIT(31));
	sys_setbits(sys_crg_base + GMAC1_CLK_AXI, BIT(31));
	sys_setbits(sys_crg_base + GMAC1_CLK_PTP, BIT(31));
	sys_setbits(sys_crg_base + GMAC1_CLK_GTXC, BIT(31));
	sys_setbits(sys_crg_base + GMAC1_CLK_TX, BIT(31));
	sys_clrbits(sys_crg_base + SYS_CRG_RESET2, GMAC_CLK_AXI_RST);
	sys_clrbits(sys_crg_base + SYS_CRG_RESET2, GMAC_CLK_AHB_RST);
}
#endif

static void jh7110_syscon_init()
{
#ifdef RT_USING_SMART
	sys_crg_base = rt_ioremap(SYS_CRG_BASE, 4096);
	sys_syscon_base = rt_ioremap(SYS_SYSCON_BASE, 4096);
	aon_crg_base = rt_ioremap(AON_CRG_BASE, 4096);
	sys_iomux_base = rt_ioremap(SYS_IOMUX_BASE, 4096);
	stg_crg_base = rt_ioremap(STG_CRG_BASE, 4096);
	stg_syscon_base = rt_ioremap(STG_SYSCON_BASE, 4096);
#else
	sys_crg_base = SYS_CRG_BASE;
	sys_syscon_base = SYS_SYSCON_BASE;
	aon_crg_base = AON_CRG_BASE;
	sys_iomux_base = SYS_IOMUX_BASE;
	stg_crg_base = STG_CRG_BASE;
	stg_syscon_base = STG_SYSCON_BASE;
#endif
}

static void jh7110_pll_regvals_get(const struct jh7110_pll_info *info,
                                   struct jh7110_pll_regvals *ret)
{
        uint32_t val;

        val = sys_readl(sys_syscon_base + info->offsets.pd);
        ret->dacpd = (val & info->masks.dacpd) >> info->shifts.dacpd;
        ret->dsmpd = (val & info->masks.dsmpd) >> info->shifts.dsmpd;

        val = sys_readl(sys_syscon_base + info->offsets.fbdiv);
        ret->fbdiv = (val & info->masks.fbdiv) >> info->shifts.fbdiv;

        val = sys_readl(sys_syscon_base + info->offsets.frac);
        ret->frac = (val & JH7110_PLL_FRAC_MASK) >> JH7110_PLL_FRAC_SHIFT;
        ret->postdiv1 = (val & JH7110_PLL_POSTDIV1_MASK) >> JH7110_PLL_POSTDIV1_SHIFT;

        val = sys_readl(sys_syscon_base + info->offsets.prediv);
        ret->prediv = (val & JH7110_PLL_PREDIV_MASK) >> JH7110_PLL_PREDIV_SHIFT;
}

unsigned long jh7110_pll_get_rate(int index)
{
        unsigned long rate, parent_rate = JH7110_PLL_OSC_RATE;
	struct jh7110_pll_regvals val;

        jh7110_pll_regvals_get(&jh7110_plls[index], &val);

        /*
         * dacpd = dsmpd = 0: fraction mode
         * dacpd = dsmpd = 1: integer mode, frac value ignored
         *
         * rate = parent * (fbdiv + frac/2^24) / prediv / 2^postdiv1
         *      = (parent * fbdiv + parent * frac / 2^24) / (prediv * 2^postdiv1)
         */
        if (val.dacpd == 0 && val.dsmpd == 0)
                rate = parent_rate * val.frac / (1UL << 24);
        else if (val.dacpd == 1 && val.dsmpd == 1)
                rate = 0;
        else
                return 0;

        rate += parent_rate * val.fbdiv;
        rate /= val.prediv << val.postdiv1;

        return rate;
}

static unsigned long sys_pll2_freq(unsigned long refclk)
{
	uint32_t tmp;
	const uint32_t dacpd = (sys_readl(sys_syscon_base + 0x2c) & 0x8000) >> 0xf;
	const uint32_t dsmpd = (sys_readl(sys_syscon_base + 0x2c) & 0x10000) >> 0x10;
	const uint32_t NI = (sys_readl(sys_syscon_base + 0x2c) & 0x1FFE0000) >> 0x11;
	const uint32_t M = (sys_readl(sys_syscon_base + 0x34) & 0x3f);

	tmp = (sys_readl(sys_syscon_base + 0x30) & 0x30000000) >> 0x1c;
	const uint32_t Q1 = 1 << tmp;

	tmp = (sys_readl(sys_syscon_base + 0x30) & 0xC0000000) >> 0x1e;
	const uint32_t Q2 = 1 << tmp;

	if (dacpd == 1 && dsmpd == 1) {
        	//Integer Multiple Mode
		const unsigned long Fvco = M ? refclk * NI / M : 0;
		const unsigned long Fclko1 = Fvco / Q1;
		return Fclko1;
	} else if (dacpd == 0 && dsmpd == 0) {
		//Fraction Multiple Mode
		const double NF = (double)(sys_readl(sys_syscon_base + 0x30) & 0xFFFFFF) / (1<<24);
		const unsigned long Fvco = M ? (unsigned long)((double)refclk * ((double)NI + NF) / M + 0.5f) : 0;
		const unsigned long Fclko1 = Fvco / Q1;
		return Fclko1;
	} else {
		//invalid
		return 0;
	}
}

unsigned long get_bus_root_rate(void)
{
	unsigned long rate = jh7110_pll_get_rate(2);
	int div;

	div = sys_readl(sys_crg_base + PERI_ROOT) >> 24;
	return rate / div;
}

unsigned long get_axi_cfg_rate(void)
{
	unsigned long rate = get_bus_root_rate();
	rt_uint32_t div;

	div = sys_readl(sys_crg_base + AXI_CFG) & GENMASK(23, 0);
	//hal_printf(">>>>>>>>>>bus_root_rate: %d, div=%d\n", rate, div);
	return rate / div;
}

unsigned long get_stg_axi_ahb_rate(void)
{
	unsigned long rate = get_axi_cfg_rate();
	rt_uint32_t div;

	div = sys_readl(sys_crg_base + STG_AXI_AHB) & GENMASK(23, 0);
	return rate / div;
}

unsigned long get_peri_root_rate(void)
{
	unsigned long rate = get_bus_root_rate();
	int div;

	div = sys_readl(sys_crg_base + PERI_ROOT) & GENMASK(23, 0);
	return rate / div;
}

unsigned long get_sdio0_clk(void)
{
	unsigned long rate = get_axi_cfg_rate();
	rt_uint32_t div, tmp;

	tmp = sys_readl(sys_crg_base + CLK_SDIO0_SDCARD);
	tmp &= ~0xf;
	tmp |= 4;
	sys_writel(tmp, sys_crg_base + CLK_SDIO0_SDCARD);

	div = sys_readl(sys_crg_base + CLK_SDIO0_SDCARD) & 0xf;
	return rate / div;
}

unsigned long get_sdio1_clk(void)
{
	//unsigned long rate = get_axi_cfg_rate();
	rt_uint32_t div, tmp;

	unsigned long rate = sys_pll2_freq(JH7110_PLL_OSC_RATE);
	div = sys_readl(sys_crg_base + AXI_CFG) & GENMASK(23, 0);
	//hal_printf(">>>>>>>>>>bus_root_rate: %d, div=%d\n", rate, div);
	rate = rate / div;

	tmp = sys_readl(sys_crg_base + CLK_SDIO1_SDCARD);
	tmp &= ~0xf;
	tmp |= 4;
	sys_writel(tmp, sys_crg_base + CLK_SDIO1_SDCARD);

	div = sys_readl(sys_crg_base + CLK_SDIO1_SDCARD) & 0xf;
	hal_printf("sdio1: rate=%d, div=%d\n", rate, div);
	return rate / div;
}

unsigned long get_iomux_base(void)
{
	return sys_iomux_base;
}

unsigned long sys_cur_time_ms(void)
{
	return get_ticks() / (CPUTIME_TIMER_FREQ / 1000);
}

void sys_udelay(int us)
{
   uint64_t us_cnt;

   us_cnt = CPUTIME_TIMER_FREQ / 1000000 * us;
   us_cnt = get_ticks() + us_cnt;
   while (get_ticks() < us_cnt);
}

void sys_mdelay(int ms)
{
   uint64_t ms_cnt;

   ms_cnt = CPUTIME_TIMER_FREQ / 1000 * ms;
   ms_cnt = get_ticks() + ms_cnt;
   while (get_ticks() < ms_cnt);
}

unsigned int sys_gmac_get_csr_clk(int id)
{
    return get_stg_axi_ahb_rate();
}

#if defined(BSP_USING_GMAC)
static struct gmac_config gmac_config[] = {
    {
	.speed_mode = GMAC_PHY_SPEED_1000M,
	.speed = 1000,
	.phy_addr = 0,
	.irq = 7, /* mac irq */
	.duplex = GMAC_PHY_FULL_DUPLEX,
    },
    {
	.speed_mode = GMAC_PHY_SPEED_1000M,
	.speed = 1000,
	.phy_addr = 0,
	.irq = 78, /* mac irq */
	.duplex = GMAC_PHY_FULL_DUPLEX,
    },
};

void gmac_plat_init(gmac_handle_t *gmac)
{
    if (gmac->id == 0) {
#ifdef RT_USING_SMART
	gmac->base = rt_ioremap(0x16030000, 0x4000);
#else
	gmac->base = (void *)0x16030000;
#endif
	memcpy(&gmac->gmac_config, &gmac_config[0], sizeof(struct gmac_config));
    } else {
#ifdef RT_USING_SMART
	gmac->base = rt_ioremap(0x16040000, 0x4000);
#else
	gmac->base = (void *)0x16040000;
#endif
	memcpy(&gmac->gmac_config, &gmac_config[1], sizeof(struct gmac_config));
    }
    /* todo  get mac addr from share ram gmac 1*/
    gmac_set_board_config(gmac);

#if defined(BSP_USING_GMAC1)
    gmac1_plat_init();
#endif
}
#endif

#if defined(BSP_USING_CAN)
void can_plat_init(struct starfive_can *can)
{
	unsigned int root_rate = get_peri_root_rate();
	unsigned int div;
	int can_rate = CAN_DEAULT_RATE;

	can->can_handle.cfg.clk_freq = can_rate;
	can->can_handle.cfg.index = can->can_handle.index;

	root_rate = ROUNDUP(root_rate, can_rate);
	div = root_rate / can_rate;

	can_set_board_config(&can->can_handle);
	if (can->can_handle.index == 0) {
#ifdef RT_USING_SMART
		can->can_handle.base = rt_ioremap(0x130d0000, 0x4000);
#else
		can->can_handle.base  = (void *)0x130d0000;
#endif
		can->can_handle.irq = 112;
		can->can_handle.baudrate = CAN500kBaud;
		can->can_handle.priv = NULL;

		#define SYS_CRG_RESET3 	0x304
		sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, GENMASK(17, 15), 0);
		sys_setbits(sys_crg_base + CAN0_CTRL_CLK_APB, BIT(31));
		sys_setbits(sys_crg_base + CAN0_CTRL_CLK_TIMER, BIT(31));
		sys_setbits(sys_crg_base + CAN0_CTRL_CLK_CORE, BIT(31) | div);
		if (can->can_handle.cfg.is_canfd)
			sys_setbits(sys_syscon_base + CAN0_FD_OFFSET, BIT(3));
	} else {
#ifdef RT_USING_SMART
		can->can_handle.base = rt_ioremap(0x130e0000, 0x4000);
#else
		can->can_handle.base = (void *)0x130e0000;
#endif
		can->can_handle.irq = 113;
		can->can_handle.baudrate = CAN500kBaud;
		can->can_handle.priv = NULL;

		sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, GENMASK(20, 18), 0);
		sys_setbits(sys_crg_base + CAN1_CTRL_CLK_APB, BIT(31));
		sys_setbits(sys_crg_base + CAN1_CTRL_CLK_TIMER, BIT(31));
		sys_setbits(sys_crg_base + CAN1_CTRL_CLK_CORE, BIT(31) | div);
		if (can->can_handle.cfg.is_canfd)
			sys_setbits(sys_syscon_base + CAN1_FD_OFFSET, BIT(18));
	}
}
#endif

static uint32_t get_apb0_clock(void)
{
	uint32_t core_clk = 0;
	int root_rate;
	int div;

	root_rate = get_stg_axi_ahb_rate();

	div = sys_readl(sys_crg_base + CLK_APB_BUS) & 0xf;
	core_clk = root_rate / div;
	hal_printf("div=%d, root_rate=%d, core_clk=%d\n", div, root_rate, core_clk);

	return core_clk;
}

#if defined(BSP_USING_I2C)
void i2c_plat_init(struct starfive_i2c *i2c)
{
	i2c->core_clk = get_apb0_clock();
	i2c_set_pinctrl(i2c->index);

	sys_setbits(sys_crg_base + CLK_APB0_CTRL, BIT(31));
	if (i2c->index == 0) {
		sys_setbits(sys_crg_base + I2C0_CLK_APB, BIT(31));
		sys_clrsetbits(sys_crg_base + SYS_CRG_RESET2, BIT(12), 0);
		hal_printf("enable i2c0...\n");
	} else if (i2c->index == 1) {
		sys_setbits(sys_crg_base + I2C1_CLK_APB, BIT(31));
		sys_clrsetbits(sys_crg_base + SYS_CRG_RESET2, BIT(13), 0);
		hal_printf("enable i2c1...\n");
	}
}
#endif

#if defined(BSP_USING_SPI)
void spi_plat_init(struct starfive_spi *spi)
{
	spi->core_clk = get_apb0_clock();
	spi->cs_num = spi_get_chipselect_number(spi->spi_handle.index);
	spi_set_pinctrl(spi->spi_handle.index);

	sys_setbits(sys_crg_base + CLK_APB0_CTRL, BIT(31));
	if (spi->spi_handle.index == 0) {
		spi->spi_handle.base = (void *)0x10060000;

		sys_setbits(sys_crg_base + CLK_SPI0_APB, BIT(31));
		sys_clrsetbits(sys_crg_base + SYS_CRG_RESET2, BIT(5), 0);
	} else if (spi->spi_handle.index == 1) {
		spi->spi_handle.base = (void *)0x10070000;

		sys_setbits(sys_crg_base + CLK_SPI1_APB, BIT(31));
		sys_clrsetbits(sys_crg_base + SYS_CRG_RESET2, BIT(6), 0);
	}
}
#endif

#if defined(BSP_USING_QSPI)
void qspi_plat_init(struct stf_qspi_bus *qspi)
{
	/* 
	 * get clock from system:
	 * qspi_apb_clk = 49500000, qspi_ahb_clk = 198000000, qspi_ref_clk = 150000000
	 *
	 */
	qspi->plat->regbase = (void *)0x13010000;
	qspi->plat->ahbbase = (void *)0x21000000;

	/* setting clock */
	sys_setbits(sys_crg_base + CLK_QSPI_APB, BIT(31));
	sys_setbits(sys_crg_base + CLK_AHB1_CTRL, BIT(31));
	sys_setbits(sys_crg_base + CLK_QSPI_AHB, BIT(31));
	sys_setbits(sys_crg_base + CLK_QSPI_REF, BIT(31));

	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET1, BIT(30), 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET1, BIT(29), 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET1, BIT(31), 0);
	//hal_printf("enable qspi...\n");
}
#endif

#if defined(BSP_USING_PWM)
void pwm_plat_init(struct stf_pwm *pwm)
{
	pwm->regbase = (void *)0x120d0000;
	pwm->pwm_chip_offset = 0x8000;
	pwm->clk_rate = get_apb0_clock();

	/* setting clock */
	sys_setbits(sys_crg_base + CLK_PWM_APB, BIT(31));

	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, BIT(12), 0);

	/* setting pinctrl */
	pwm_set_pinctrl();
}
#endif

#if defined(BSP_USING_TIMER)

void timer_plat_init(struct stf_timer *timer)
{
	timer->base = (void *)0x13050000;
	timer->clk_rate = JH7110_PLL_OSC_RATE;
	timer->irq = 69;
	timer->name = "timer0";

	/* setting clock */
	sys_setbits(sys_crg_base + CLK_TIMER_APB, BIT(31));
	sys_setbits(sys_crg_base + CLK_TIMER0_CTRL, BIT(31));
	sys_setbits(sys_crg_base + CLK_TIMER1_CTRL, BIT(31));
	sys_setbits(sys_crg_base + CLK_TIMER2_CTRL, BIT(31));
	sys_setbits(sys_crg_base + CLK_TIMER3_CTRL, BIT(31));

	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, TIMER_RST_APB_MASK, 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, TIMER0_RST_APB_MASK, 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, TIMER1_RST_APB_MASK, 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, TIMER2_RST_APB_MASK, 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, TIMER3_RST_APB_MASK, 0);
}
#endif

#if defined(BSP_USING_WDT)
void watchdog_plat_init(struct stf_wdt *wdt)
{
	wdt->regs = (wdt_regs_t *)0x13070000;
	wdt->clk = JH7110_PLL_OSC_RATE;
	wdt->irq = 68;

	/* setting clock */
	sys_setbits(sys_crg_base + CLK_WDT_APB, BIT(31));
	sys_setbits(sys_crg_base + CLK_WDT_CORE, BIT(31));

	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, WDT_RST_APB_MASK, 0);
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET3, WDT_RST_CORE_MASK, 0);
}
#endif

#if defined(BSP_USING_RTC)
void rtc_plat_init(struct stf_rtc *rtc)
{
	rtc->regs = (rtc_regs_t *)0x17040000;
	rtc->clk = JH7110_RTC_OSC;
	rtc->irq_ms_pulse = 10;
	rtc->irq_sec_pulse = 11;
	rtc->irq_rtc = 12;

	/* setting clock */
	sys_setbits(aon_crg_base + CLK_RTC_APB, BIT(31));
	sys_setbits(aon_crg_base + CLK_RTC_CAL, BIT(31));

	/* setting reset */
	sys_clrsetbits(aon_crg_base + AON_CRG_RESET0, RTC_RST_OSC32K_MASK, 0);
	sys_clrsetbits(aon_crg_base + AON_CRG_RESET0, RTC_RST_CAL_MASK, 0);
	sys_clrsetbits(aon_crg_base + AON_CRG_RESET0, RTC_RST_APB_MASK, 0);
}
#endif

#if defined(BSP_USING_SDIO)
#define PMU_DOMAIN_PMIC_VDD1833_SD0_18		BIT(22)

void sdio_plat_init(struct dwmci_host *host)
{
	sys_setbits(sys_crg_base + CLK_AHB0_CTRL, BIT(31));

	/* init sdcard or emmc io voltage as 3.3v */
	//pmu_pmic_turn_off(PMU_DOMAIN_PMIC_VDD1833_SD0_18);

#ifdef BSP_USING_SDIO0
	host->ioaddr = (void *)0x16010000;
	host->irq_num = 74;
	host->buswidth = 8;
	host->fifo_mode = 1;
	host->timing_ctrl_id = TIMING_CTRL_EMMC;
	host->mmc_cfg.f_min = 400000;
	host->mmc_cfg.f_max = 100000000;
	host->mmc_cfg.voltages = MMC_VDD_165_195;
	host->bus_hz = get_sdio0_clk(); 
	//hal_printf("sdio0 bus_hz: %d\n", host->bus_hz);

	/* setting clock */
	sys_setbits(sys_crg_base + CLK_SDIO0_AHB, BIT(31));
	sys_setbits(sys_crg_base + CLK_SDIO0_SDCARD, BIT(31));
	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET2, BIT(0), 0);

	sdio0_set_pinctrl();
#endif

#ifdef BSP_USING_SDIO1
	host->ioaddr = (void *)0x16020000;
	host->irq_num = 75;
	host->buswidth = 4;
	host->fifo_mode = 1;
	host->timing_ctrl_id = TIMING_CTRL_SD;
	host->mmc_cfg.f_min = 400000;
	host->mmc_cfg.f_max = 100000000;
	host->mmc_cfg.b_max = CONFIG_SYS_MMC_MAX_BLK_COUNT;
	host->mmc_cfg.voltages = MMC_VDD_32_33 | MMC_VDD_33_34;
	host->bus_hz = get_sdio1_clk(); 
	//hal_printf("sdio1 bus_hz: %d\n", host->bus_hz);

	/* setting clock */
	sys_setbits(sys_crg_base + CLK_SDIO1_AHB, BIT(31));
	sys_setbits(sys_crg_base + CLK_SDIO1_SDCARD, BIT(31));
	/* setting reset */
	sys_clrsetbits(sys_crg_base + SYS_CRG_RESET2, BIT(1), 0);

	sdio1_set_pinctrl();
#endif
}
#endif

void *get_ipi_handler()
{
#ifdef BSP_USING_RPMSG_LITE
    return (void *)rpmsg_handler;
#else
    return NULL;
#endif
}

static void uart_config_fixup(struct uart_8250_data *conf)
{
	int root_rate;
	int in_freq;
	int div;

	root_rate = get_peri_root_rate();

	div = sys_readl(sys_crg_base + CLK_UART3_CORE_OFFSET + (conf->index - 3) * 0x8);
	div = (div >> 8) & 0xffff;
	in_freq = root_rate / div;
	hal_printf("uart index %d, in_freq:%d, uart8250_in_freq: %d\n",
		   conf->index, in_freq, conf->uart8250_in_freq);

	if (in_freq != conf->uart8250_in_freq)
		conf->uart8250_in_freq = in_freq;
}

static void jh7110_one_uart_init(struct uart_8250_data *conf)
{
    sys_setbits(sys_crg_base + CLK_UART0_APB_OFFSET + conf->index * 0x8,
			BIT(31));
    sys_setbits(sys_crg_base + CLK_UART0_CORE_OFFSET + conf->index * 0x8,
			BIT(31));
    sys_clrsetbits(sys_crg_base + SYS_CRG_RESET2,
			    BIT(19 + conf->index *2) | BIT(20 + conf->index *2), 0);
    if (conf->pinctrl)
	uart_set_pinctrl(conf->index);

    if (conf->index > 2)
	uart_config_fixup(conf);
}

static void jh7110_uart_init()
{
    struct uart_8250_data *conf;
    int i;

    for (i = 0; i < get_uart_config_num(); i++) {
	conf = get_uart_config(i);
	jh7110_one_uart_init(conf);
   }

   rt_hw_uart_init();
}

static void jh7110_env_init(void)
{
    jh7110_syscon_init();
    jh7110_uart_init();
}

#if defined(BSP_USING_PCIE)
static int starfive_pcie_link_up(struct pcie *pcie)
{
#define DATA_LINK_ACTIVE			BIT(5)
	int ret;
	unsigned int stg_reg_val;

	stg_reg_val = sys_readl(stg_syscon_base + STG_LIN_ST_OFFSET[pcie->index]);

	return (stg_reg_val & DATA_LINK_ACTIVE);
}

static int pcie_post_init(struct pcie *pcie)
{

    int i, retries;
    /*
     * Ensure that PERST has been asserted for at least 100 ms,
    * the sleep value is T_PVPERL from PCIe CEM spec r2.0 (Table 2-4)
    */

    sys_mdelay(100);

    hal_gpio_direction_output(pcie->cfg.reset_gpio, 1);

   /*
    * With a Downstream Port (<=5GT/s), software must wait a minimum
    * of 100ms following exit from a conventional reset before
    * sending a configuration request to the device.
    */
    sys_mdelay(100);

    /* Check if the link is up or not */
    for (retries = 0; retries < LINK_WAIT_MAX_RETRIES; retries++) {
	    if (starfive_pcie_link_up(pcie)) {
		    hal_printf("pcie port link up\n");
		    pcie->link_up = 1;
		    return 0;
	    }
	    sys_udelay(LINK_WAIT_USLEEP_MIN);
    }

    pcie->link_up = 0;

    hal_printf("pcie port link down\n");

    return 0;
}

void pcie_plat_init(struct pcie *pcie)
{
#define PLDA_FUNC_NUM 4
#define PCI_MISC 0xb4
    int i;

    sys_setbits(sys_crg_base + NOC_BUS_STG_AXI, BIT(31));

    sys_clrsetbits(stg_syscon_base + STG_RP_REP_OFFSET[pcie->index],
		STG_SYSCON_K_RP_NEP_MASK,
		STG_SYSCON_K_RP_NEP_MASK);
    sys_clrsetbits(stg_syscon_base + STG_AWFUNC_OFFSET[pcie->index],
		STG_SYSCON_CKREF_SRC_MASK,
		2 << STG_SYSCON_CKREF_SRC_SHIFT);
    sys_clrsetbits(stg_syscon_base + STG_AWFUNC_OFFSET[pcie->index],
		STG_SYSCON_CLKREQ_MASK,
		STG_SYSCON_CLKREQ_MASK);

    pcie->cfg.reset_gpio = get_pcie_reset_gpio(pcie->index);
    if (pcie->index == 0) {
	/* todo RT_USING_SMART */
	//pcie->cfg.bridge_base = rt_ioremap(0x2b000000, 0x10000);
	pcie->cfg.bridge_base  = (void *)0x2b000000;
	pcie->cfg.cfg_base = (void *)0x940000000;
	pcie->cfg.mem32_base = 0x30000000;
	pcie->cfg.mem64_base = 0x900000000;

	pcie->irq = 56;

	sys_clrsetbits(stg_crg_base + STG_PCIE_RESET_OFFSET,
			    GENMASK(16, 11), 0);

	sys_setbits(stg_crg_base + JH7110_STGCLK_PCIE0_AXI_MST0, BIT(31));
	sys_setbits(stg_crg_base + JH7110_STGCLK_PCIE0_APB, BIT(31));
	sys_setbits(stg_crg_base + JH7110_STGCLK_PCIE0_TL, BIT(31));
    } else {
	/* todo RT_USING_SMART */
	//pcie->bridge_base = rt_ioremap(0x2c000000, 0x10000);
	pcie->cfg.bridge_base = (void *)0x2c000000;
	pcie->cfg.cfg_base = (void *)0x9c0000000;
	pcie->cfg.mem32_base = 0x38000000;
	pcie->cfg.mem64_base = 0x980000000;

	pcie->irq = 57;
	sys_clrsetbits(stg_crg_base + STG_PCIE_RESET_OFFSET,
			    GENMASK(22, 17), 0);
	sys_setbits(stg_crg_base + JH7110_STGCLK_PCIE1_AXI_MST0, BIT(31));
	sys_setbits(stg_crg_base + JH7110_STGCLK_PCIE1_APB, BIT(31));
	sys_setbits(stg_crg_base + JH7110_STGCLK_PCIE1_TL, BIT(31));
    }
    pcie->cfg.mem64_log = 30;
    pcie->cfg.mem32_log = 27;
    hal_gpio_direction_output(pcie->cfg.reset_gpio, 0);

    /* Disable physical functions except #0 */
    for (i = 1; i < PLDA_FUNC_NUM; i++) {
	    sys_clrsetbits(stg_syscon_base + STG_ARFUNC_OFFSET[pcie->index],
		    STG_SYSCON_AXI4_SLVL_ARFUNC_MASK,
		    (i << PLDA_PHY_FUNC_SHIFT) <<
		    STG_SYSCON_AXI4_SLVL_ARFUNC_SHIFT);
	    sys_clrsetbits(stg_syscon_base + STG_AWFUNC_OFFSET[pcie->index],
		    STG_SYSCON_AXI4_SLVL_AWFUNC_MASK,
		    (i << PLDA_PHY_FUNC_SHIFT) <<
		    STG_SYSCON_AXI4_SLVL_AWFUNC_SHIFT);
	    sys_setbits(pcie->cfg.bridge_base + PCI_MISC, BIT(15));
    }

    sys_clrsetbits(stg_syscon_base + STG_ARFUNC_OFFSET[pcie->index],
		    STG_SYSCON_AXI4_SLVL_ARFUNC_MASK, 0);
    sys_clrsetbits(stg_syscon_base + STG_AWFUNC_OFFSET[pcie->index],
		    STG_SYSCON_AXI4_SLVL_AWFUNC_MASK, 0);

    pcie->cfg.pcie_post_init_cb = pcie_post_init;
}
#endif

void jh7110_driver_init(void)
{
	//sys_wait_masteros_ready();

	hal_printf("jh7110_driver_init...\n");

	jh7110_env_init();
	rt_hw_gpio_init();

#if defined(BSP_USING_SDIO)
	rt_hw_sdmmc_init();
#endif

#if defined(BSP_USING_PCIE)
	rt_hw_pcie_init();
#endif
#if defined(BSP_USING_GMAC)
	rt_hw_gmac_init();
#endif
#if defined(BSP_USING_CAN)
	rt_hw_can_init();
#endif
#if defined(BSP_USING_I2C)
	rt_hw_i2c_init();
#endif
#if defined(BSP_USING_SPI)
	rt_hw_spi_init();
#endif
#if defined(BSP_USING_QSPI)
	rt_hw_qspi_bus_init();
#endif
#if defined(BSP_USING_PWM)
	rt_hw_pwm_init();
#endif
#if defined(BSP_USING_TIMER)
	rt_hw_timer_init();
#endif
#if defined(BSP_USING_WDT)
	rt_hw_wdg_init();
#endif
#if defined(BSP_USING_RTC)
	rt_hw_rtc_init();
#endif
#if defined(BSP_USING_SENSOR)
	rt_hw_tempsensor_init();
#endif
	rt_hw_trng_init();
}
