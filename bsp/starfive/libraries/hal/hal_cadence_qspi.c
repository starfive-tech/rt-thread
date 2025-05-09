/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-04-30         Walker Chen	first version
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <riscv_io.h>

#include "board.h"
#include "hal_io.h"
#include "hal_errno.h"
#include "hal_cadence_qspi.h"

#define NSEC_PER_SEC			1000000000L

#define CQSPI_STIG_READ			0
#define CQSPI_STIG_WRITE		1
#define CQSPI_READ			2
#define CQSPI_WRITE			3
#define DIV_ROUND_UP(n,d) (((n) + (d) - 1) / (d))
#define SPI_CPHA	HAL_BIT(0)  /* clock phase (1 = SPI_CLOCK_PHASE_SECOND) */
#define SPI_CPOL	HAL_BIT(1)  /* clock polarity (1 = SPI_POLARITY_HIGH) */
#define CADENCE_QSPI_MAX_HZ		5000000
#define CONFIG_CQSPI_REF_CLK	150000000	// 250000000

#define CQSPI_REG_POLL_US			1 /* 1us */
#define CQSPI_REG_RETRY				10000
#define CQSPI_POLL_IDLE_RETRY			3

/* Transfer mode */
#define CQSPI_INST_TYPE_SINGLE			0
#define CQSPI_INST_TYPE_DUAL			1
#define CQSPI_INST_TYPE_QUAD			2
#define CQSPI_INST_TYPE_OCTAL			3

#define CQSPI_STIG_DATA_LEN_MAX			8

#define CQSPI_DUMMY_CLKS_PER_BYTE		8
#define CQSPI_DUMMY_CLKS_MAX			31

/****************************************************************************
 * Controller's configuration and status register (offset from QSPI_BASE)
 ****************************************************************************/
#define	CQSPI_REG_CONFIG			0x00
#define	CQSPI_REG_CONFIG_ENABLE			HAL_BIT(0)
#define	CQSPI_REG_CONFIG_CLK_POL		HAL_BIT(1)
#define	CQSPI_REG_CONFIG_CLK_PHA		HAL_BIT(2)
#define	CQSPI_REG_CONFIG_DIRECT			HAL_BIT(7)
#define	CQSPI_REG_CONFIG_DECODE			HAL_BIT(9)
#define	CQSPI_REG_CONFIG_XIP_IMM		HAL_BIT(18)
#define	CQSPI_REG_CONFIG_CHIPSELECT_LSB		10
#define	CQSPI_REG_CONFIG_BAUD_LSB		19
#define CQSPI_REG_CONFIG_DTR_PROTO		HAL_BIT(24)
#define CQSPI_REG_CONFIG_DUAL_OPCODE		HAL_BIT(30)
#define	CQSPI_REG_CONFIG_IDLE_LSB		31
#define	CQSPI_REG_CONFIG_CHIPSELECT_MASK	0xF
#define	CQSPI_REG_CONFIG_BAUD_MASK		0xF

#define	CQSPI_REG_RD_INSTR			0x04
#define	CQSPI_REG_RD_INSTR_OPCODE_LSB		0
#define	CQSPI_REG_RD_INSTR_TYPE_INSTR_LSB	8
#define	CQSPI_REG_RD_INSTR_TYPE_ADDR_LSB	12
#define	CQSPI_REG_RD_INSTR_TYPE_DATA_LSB	16
#define	CQSPI_REG_RD_INSTR_MODE_EN_LSB		20
#define	CQSPI_REG_RD_INSTR_DUMMY_LSB		24
#define	CQSPI_REG_RD_INSTR_TYPE_INSTR_MASK	0x3
#define	CQSPI_REG_RD_INSTR_TYPE_ADDR_MASK	0x3
#define	CQSPI_REG_RD_INSTR_TYPE_DATA_MASK	0x3
#define	CQSPI_REG_RD_INSTR_DUMMY_MASK		0x1F

#define	CQSPI_REG_WR_INSTR			0x08
#define	CQSPI_REG_WR_INSTR_OPCODE_LSB		0
#define CQSPI_REG_WR_INSTR_TYPE_ADDR_LSB	12
#define	CQSPI_REG_WR_INSTR_TYPE_DATA_LSB	16

#define	CQSPI_REG_DELAY				0x0C
#define	CQSPI_REG_DELAY_TSLCH_LSB		0
#define	CQSPI_REG_DELAY_TCHSH_LSB		8
#define	CQSPI_REG_DELAY_TSD2D_LSB		16
#define	CQSPI_REG_DELAY_TSHSL_LSB		24
#define	CQSPI_REG_DELAY_TSLCH_MASK		0xFF
#define	CQSPI_REG_DELAY_TCHSH_MASK		0xFF
#define	CQSPI_REG_DELAY_TSD2D_MASK		0xFF
#define	CQSPI_REG_DELAY_TSHSL_MASK		0xFF

#define	CQSPI_REG_RD_DATA_CAPTURE		0x10
#define	CQSPI_REG_RD_DATA_CAPTURE_BYPASS	HAL_BIT(0)
#define	CQSPI_REG_RD_DATA_CAPTURE_DELAY_LSB	1
#define	CQSPI_REG_RD_DATA_CAPTURE_DELAY_MASK	0xF

#define	CQSPI_REG_SIZE				0x14
#define	CQSPI_REG_SIZE_ADDRESS_LSB		0
#define	CQSPI_REG_SIZE_PAGE_LSB			4
#define	CQSPI_REG_SIZE_BLOCK_LSB		16
#define	CQSPI_REG_SIZE_ADDRESS_MASK		0xF
#define	CQSPI_REG_SIZE_PAGE_MASK		0xFFF
#define	CQSPI_REG_SIZE_BLOCK_MASK		0x3F

#define	CQSPI_REG_SRAMPARTITION			0x18
#define	CQSPI_REG_INDIRECTTRIGGER		0x1C

#define	CQSPI_REG_REMAP				0x24
#define	CQSPI_REG_MODE_BIT			0x28

#define	CQSPI_REG_SDRAMLEVEL			0x2C
#define	CQSPI_REG_SDRAMLEVEL_RD_LSB		0
#define	CQSPI_REG_SDRAMLEVEL_WR_LSB		16
#define	CQSPI_REG_SDRAMLEVEL_RD_MASK		0xFFFF
#define	CQSPI_REG_SDRAMLEVEL_WR_MASK		0xFFFF

#define CQSPI_REG_WR_COMPLETION_CTRL		0x38
#define CQSPI_REG_WR_DISABLE_AUTO_POLL		HAL_BIT(14)

#define	CQSPI_REG_IRQSTATUS			0x40
#define	CQSPI_REG_IRQMASK			0x44

#define	CQSPI_REG_INDIRECTRD			0x60
#define	CQSPI_REG_INDIRECTRD_START		HAL_BIT(0)
#define	CQSPI_REG_INDIRECTRD_CANCEL		HAL_BIT(1)
#define	CQSPI_REG_INDIRECTRD_INPROGRESS		HAL_BIT(2)
#define	CQSPI_REG_INDIRECTRD_DONE		HAL_BIT(5)

#define	CQSPI_REG_INDIRECTRDWATERMARK		0x64
#define	CQSPI_REG_INDIRECTRDSTARTADDR		0x68
#define	CQSPI_REG_INDIRECTRDBYTES		0x6C

#define	CQSPI_REG_CMDCTRL			0x90
#define	CQSPI_REG_CMDCTRL_EXECUTE		HAL_BIT(0)
#define	CQSPI_REG_CMDCTRL_INPROGRESS		HAL_BIT(1)
#define	CQSPI_REG_CMDCTRL_DUMMY_LSB		7
#define	CQSPI_REG_CMDCTRL_WR_BYTES_LSB		12
#define	CQSPI_REG_CMDCTRL_WR_EN_LSB		15
#define	CQSPI_REG_CMDCTRL_ADD_BYTES_LSB		16
#define	CQSPI_REG_CMDCTRL_ADDR_EN_LSB		19
#define	CQSPI_REG_CMDCTRL_RD_BYTES_LSB		20
#define	CQSPI_REG_CMDCTRL_RD_EN_LSB		23
#define	CQSPI_REG_CMDCTRL_OPCODE_LSB		24
#define	CQSPI_REG_CMDCTRL_DUMMY_MASK		0x1F
#define	CQSPI_REG_CMDCTRL_WR_BYTES_MASK		0x7
#define	CQSPI_REG_CMDCTRL_ADD_BYTES_MASK	0x3
#define	CQSPI_REG_CMDCTRL_RD_BYTES_MASK		0x7
#define	CQSPI_REG_CMDCTRL_OPCODE_MASK		0xFF

#define	CQSPI_REG_INDIRECTWR			0x70
#define	CQSPI_REG_INDIRECTWR_START		HAL_BIT(0)
#define	CQSPI_REG_INDIRECTWR_CANCEL		HAL_BIT(1)
#define	CQSPI_REG_INDIRECTWR_INPROGRESS		HAL_BIT(2)
#define	CQSPI_REG_INDIRECTWR_DONE		HAL_BIT(5)

#define	CQSPI_REG_INDIRECTWRWATERMARK		0x74
#define	CQSPI_REG_INDIRECTWRSTARTADDR		0x78
#define	CQSPI_REG_INDIRECTWRBYTES		0x7C

#define	CQSPI_REG_CMDADDRESS			0x94
#define	CQSPI_REG_CMDREADDATALOWER		0xA0
#define	CQSPI_REG_CMDREADDATAUPPER		0xA4
#define	CQSPI_REG_CMDWRITEDATALOWER		0xA8
#define	CQSPI_REG_CMDWRITEDATAUPPER		0xAC

/* Interrupt status bits */
#define CQSPI_REG_IRQ_MODE_ERR          HAL_BIT(0)
#define CQSPI_REG_IRQ_UNDERFLOW         HAL_BIT(1)
#define CQSPI_REG_IRQ_IND_COMP          HAL_BIT(2)
#define CQSPI_REG_IRQ_IND_RD_REJECT     HAL_BIT(3)
#define CQSPI_REG_IRQ_WR_PROTECTED_ERR  HAL_BIT(4)
#define CQSPI_REG_IRQ_ILLEGAL_AHB_ERR   HAL_BIT(5)
#define CQSPI_REG_IRQ_WATERMARK         HAL_BIT(6)
#define CQSPI_REG_IRQ_IND_SRAM_FULL     HAL_BIT(12)

#define CQSPI_IRQ_MASK_RD       (CQSPI_REG_IRQ_WATERMARK        | \
                                    CQSPI_REG_IRQ_IND_SRAM_FULL | \
                                    CQSPI_REG_IRQ_IND_COMP)

#define CQSPI_IRQ_MASK_WR       (CQSPI_REG_IRQ_IND_COMP         | \
                                    CQSPI_REG_IRQ_WATERMARK     | \
                                    CQSPI_REG_IRQ_UNDERFLOW)

#define CQSPI_IRQ_STATUS_MASK			0x1FFFF

#define CQSPI_REG_OP_EXT_LOWER			0xE0
#define CQSPI_REG_OP_EXT_READ_LSB		24
#define CQSPI_REG_OP_EXT_WRITE_LSB		16
#define CQSPI_REG_OP_EXT_STIG_LSB		0

#define CQSPI_REG_IS_IDLE(base)					\
	((sys_readl(base + CQSPI_REG_CONFIG) >>		\
		CQSPI_REG_CONFIG_IDLE_LSB) & 0x1)

#define CQSPI_GET_RD_SRAM_LEVEL(reg_base)			\
	(((sys_readl(reg_base + CQSPI_REG_SDRAMLEVEL)) >>	\
	CQSPI_REG_SDRAMLEVEL_RD_LSB) & CQSPI_REG_SDRAMLEVEL_RD_MASK)

#define CQSPI_GET_WR_SRAM_LEVEL(reg_base)			\
	(((sys_readl(reg_base + CQSPI_REG_SDRAMLEVEL)) >>	\
	CQSPI_REG_SDRAMLEVEL_WR_LSB) & CQSPI_REG_SDRAMLEVEL_WR_MASK)

static struct cadence_spi_priv spi_priv;

static inline int wait_for_bit_le32(const void *reg, const unsigned int mask,
				     const bool set, const unsigned int timeout_ms,
				     const bool breakable)
{
	unsigned int i, val;
	unsigned long loop_count = timeout_ms * 1000;

	for (i = 0; i < loop_count; i++) {
		val = sys_readl(reg);

		if (!set)
			val = ~val;

		if ((val & mask) == mask)
			return 0;

		if (breakable) {
			printf("Abort\n");
			return -EINTR;
		}

		sys_udelay(1);
	}
	return -ETIMEDOUT;
}

static void cadence_qspi_apb_controller_enable(void *reg_base)
{
	unsigned int val;
	val = sys_readl(reg_base + CQSPI_REG_CONFIG);
	val |= CQSPI_REG_CONFIG_ENABLE;
	sys_writel(val, reg_base + CQSPI_REG_CONFIG);
}

static void cadence_qspi_apb_controller_disable(void *reg_base)
{
	unsigned int val;
	val = sys_readl(reg_base + CQSPI_REG_CONFIG);
	val &= ~CQSPI_REG_CONFIG_ENABLE;
	sys_writel(val, reg_base + CQSPI_REG_CONFIG);
}

static void cadence_qspi_apb_dac_mode_enable(void *reg_base)
{
	unsigned int val;

	val = sys_readl(reg_base + CQSPI_REG_CONFIG);
	val |= CQSPI_REG_CONFIG_DIRECT;
	sys_writel(val, reg_base + CQSPI_REG_CONFIG);
}

static unsigned int cadence_qspi_calc_rdreg(struct cadence_spi_plat *plat)
{
	unsigned int rdreg = 0;

	rdreg |= plat->inst_width << CQSPI_REG_RD_INSTR_TYPE_INSTR_LSB;
	rdreg |= plat->addr_width << CQSPI_REG_RD_INSTR_TYPE_ADDR_LSB;
	rdreg |= plat->data_width << CQSPI_REG_RD_INSTR_TYPE_DATA_LSB;

	return rdreg;
}

static int cadence_qspi_buswidth_to_inst_type(uint8_t buswidth)
{
	switch (buswidth) {
	case 0:
	case 1:
		return CQSPI_INST_TYPE_SINGLE;

	case 2:
		return CQSPI_INST_TYPE_DUAL;

	case 4:
		return CQSPI_INST_TYPE_QUAD;

	case 8:
		return CQSPI_INST_TYPE_OCTAL;

	default:
		return -ENOTSUPP;
	}
}

static int cadence_qspi_set_protocol(struct cadence_spi_plat *plat,
				     const struct spi_mem_op *op)
{
	int ret;

	plat->dtr = op->data.dtr && op->cmd.dtr && op->addr.dtr;

	ret = cadence_qspi_buswidth_to_inst_type(op->cmd.buswidth);
	if (ret < 0)
		return ret;
	plat->inst_width = ret;

	ret = cadence_qspi_buswidth_to_inst_type(op->addr.buswidth);
	if (ret < 0)
		return ret;
	plat->addr_width = ret;

	ret = cadence_qspi_buswidth_to_inst_type(op->data.buswidth);
	if (ret < 0)
		return ret;
	plat->data_width = ret;
	//printf("cadence_qspi_set_protocol: inst_width = %d, addr_width = %d, data_width = %d\n",
	//		plat->inst_width, plat->addr_width, plat->data_width);

	return 0;
}

/* Return 1 if idle, otherwise return 0 (busy). */
static unsigned int cadence_qspi_wait_idle(void *reg_base)
{
	unsigned int count = 0;
	/* timeout in unit of ms */
	unsigned int timeout = 5000;
	unsigned int i;
	unsigned int loop_count = timeout * 1000 / 10;	// 1 loop cost 10 us

	for (i = 0; i < loop_count; i++) {
		if (CQSPI_REG_IS_IDLE(reg_base))
			count++;
		else
			count = 0;
		/*
		 * Ensure the QSPI controller is in true idle state after
		 * reading back the same idle status consecutively
		 */
		if (count >= CQSPI_POLL_IDLE_RETRY)
			return 1;

		sys_udelay(10);
	}

	/* Timeout, still in busy mode. */
	printf("QSPI: QSPI is still busy after poll for %d times.\n",
	       CQSPI_REG_RETRY);
	return 0;
}

static void cadence_qspi_apb_readdata_capture(void *reg_base,
				unsigned int bypass, unsigned int delay)
{
	unsigned int val;
	cadence_qspi_apb_controller_disable(reg_base);

	val = sys_readl(reg_base + CQSPI_REG_RD_DATA_CAPTURE);

	if (bypass)
		val |= CQSPI_REG_RD_DATA_CAPTURE_BYPASS;
	else
		val &= ~CQSPI_REG_RD_DATA_CAPTURE_BYPASS;

	val &= ~(CQSPI_REG_RD_DATA_CAPTURE_DELAY_MASK
		<< CQSPI_REG_RD_DATA_CAPTURE_DELAY_LSB);

	val |= (delay & CQSPI_REG_RD_DATA_CAPTURE_DELAY_MASK)
		<< CQSPI_REG_RD_DATA_CAPTURE_DELAY_LSB;

	sys_writel(val, reg_base + CQSPI_REG_RD_DATA_CAPTURE);

	cadence_qspi_apb_controller_enable(reg_base);
}

static void cadence_qspi_apb_config_baudrate_div(void *reg_base,
			unsigned int ref_clk_hz, unsigned int sclk_hz)
{
	unsigned int val;
	unsigned int div;

	cadence_qspi_apb_controller_disable(reg_base);
	val = sys_readl(reg_base + CQSPI_REG_CONFIG);
	val &= ~(CQSPI_REG_CONFIG_BAUD_MASK << CQSPI_REG_CONFIG_BAUD_LSB);

	/*
	 * The baud_div field in the config reg is 4 bits, and the ref clock is
	 * divided by 2 * (baud_div + 1). Round up the divider to ensure the
	 * SPI clock rate is less than or equal to the requested clock rate.
	 */
	div = DIV_ROUND_UP(ref_clk_hz, sclk_hz * 2) - 1;

	/* ensure the baud rate doesn't exceed the max value */
	if (div > CQSPI_REG_CONFIG_BAUD_MASK)
		div = CQSPI_REG_CONFIG_BAUD_MASK;

	//printf("%s: ref_clk %dHz, sclk %dHz, Div 0x%x, actual %dHz\n", __func__,
	//      ref_clk_hz, sclk_hz, div, ref_clk_hz / (2 * (div + 1)));

	val |= (div << CQSPI_REG_CONFIG_BAUD_LSB);	//val = 0x80783880
	sys_writel(val, reg_base + CQSPI_REG_CONFIG);

	cadence_qspi_apb_controller_enable(reg_base);
}

static void cadence_qspi_apb_set_clk_mode(void *reg_base, unsigned char mode)
{
	unsigned int val;

	cadence_qspi_apb_controller_disable(reg_base);
	val = sys_readl(reg_base + CQSPI_REG_CONFIG);
	val &= ~(CQSPI_REG_CONFIG_CLK_POL | CQSPI_REG_CONFIG_CLK_PHA);

	if (mode & SPI_CPOL)
		val |= CQSPI_REG_CONFIG_CLK_POL;
	if (mode & SPI_CPHA)
		val |= CQSPI_REG_CONFIG_CLK_PHA;

	sys_writel(val, reg_base + CQSPI_REG_CONFIG);

	cadence_qspi_apb_controller_enable(reg_base);
}

static void cadence_qspi_apb_chipselect(void *reg_base,
			unsigned int chip_select, unsigned int decoder_enable)
{
	unsigned int reg;

	cadence_qspi_apb_controller_disable(reg_base);

	//printf("%s : chipselect %d decode %d\n", __func__, chip_select,
	//      decoder_enable);

	reg = sys_readl(reg_base + CQSPI_REG_CONFIG);
	/* docoder */
	if (decoder_enable) {
		reg |= CQSPI_REG_CONFIG_DECODE;
	} else {
		reg &= ~CQSPI_REG_CONFIG_DECODE;
		/* Convert CS if without decoder.
		 * CS0 to 4b'1110
		 * CS1 to 4b'1101
		 * CS2 to 4b'1011
		 * CS3 to 4b'0111
		 */
		chip_select = 0xF & ~(1 << chip_select);
	}

	reg &= ~(CQSPI_REG_CONFIG_CHIPSELECT_MASK
			<< CQSPI_REG_CONFIG_CHIPSELECT_LSB);
	reg |= (chip_select & CQSPI_REG_CONFIG_CHIPSELECT_MASK)
			<< CQSPI_REG_CONFIG_CHIPSELECT_LSB;
	sys_writel(reg, reg_base + CQSPI_REG_CONFIG);

	cadence_qspi_apb_controller_enable(reg_base);
}

static void cadence_qspi_apb_delay(void *reg_base,
		unsigned int ref_clk, unsigned int sclk_hz,
		unsigned int tshsl_ns, unsigned int tsd2d_ns,
		unsigned int tchsh_ns, unsigned int tslch_ns)
{
	unsigned int ref_clk_ns;
	unsigned int sclk_ns;
	unsigned int tshsl, tchsh, tslch, tsd2d;
	unsigned int val;

	cadence_qspi_apb_controller_disable(reg_base);

	/* Convert to ns. */
	//ref_clk_ns = DIV_ROUND_UP(1000000000, ref_clk);
	ref_clk_ns = (10000000) / ref_clk;

	/* Convert to ns. */
	//sclk_ns = DIV_ROUND_UP(1000000000, sclk_hz);
	sclk_ns = (10000000) / sclk_hz;

	/* The controller adds additional delay to that programmed in the reg */
/*
	if (tshsl_ns >= sclk_ns + ref_clk_ns)
		tshsl_ns -= sclk_ns + ref_clk_ns;
	if (tchsh_ns >= sclk_ns + 3 * ref_clk_ns)
		tchsh_ns -= sclk_ns + 3 * ref_clk_ns;
	tshsl = DIV_ROUND_UP(tshsl_ns, ref_clk_ns);
	tchsh = DIV_ROUND_UP(tchsh_ns, ref_clk_ns);
	tslch = DIV_ROUND_UP(tslch_ns, ref_clk_ns);
	tsd2d = DIV_ROUND_UP(tsd2d_ns, ref_clk_ns);
*/
	tshsl = 1;
	tchsh = 1;
	tslch = 1;
	tsd2d = 1;

	val = ((tshsl & CQSPI_REG_DELAY_TSHSL_MASK)
			<< CQSPI_REG_DELAY_TSHSL_LSB);
	val |= ((tchsh & CQSPI_REG_DELAY_TCHSH_MASK)
			<< CQSPI_REG_DELAY_TCHSH_LSB);
	val |= ((tslch & CQSPI_REG_DELAY_TSLCH_MASK)
			<< CQSPI_REG_DELAY_TSLCH_LSB);
	val |= ((tsd2d & CQSPI_REG_DELAY_TSD2D_MASK)
			<< CQSPI_REG_DELAY_TSD2D_LSB);
	sys_writel(val, reg_base + CQSPI_REG_DELAY);

	cadence_qspi_apb_controller_enable(reg_base);
}

void cadence_qspi_apb_controller_init(struct cadence_spi_plat *plat)
{
	unsigned int val;

	plat->ref_clk_hz = CONFIG_CQSPI_REF_CLK;		//150000000;	//150 MHz
	plat->max_hz = CADENCE_QSPI_MAX_HZ;		//100000000;	//100 MHz
	plat->is_decoded_cs = false;
	plat->fifo_depth = 256;
	plat->fifo_width = 4;
	plat->trigger_address = 0;
	plat->ahbsize = 0;
	plat->page_size = 256;	// sector_bytes: 4096
	plat->block_size = 16;  // block_bytes: 65536
	plat->tshsl_ns = 1;
	plat->tsd2d_ns = 1;
	plat->tchsh_ns = 1;
	plat->tslch_ns = 1;
	plat->use_dac_mode = false;
	plat->wr_delay = 50 * DIV_ROUND_UP(NSEC_PER_SEC, plat->ref_clk_hz);
	/* need to perform the calibration to find it out */
	plat->read_delay = 5;
	plat->dtr = 0;

	cadence_qspi_apb_controller_disable(plat->regbase);

	/* Configure the device size and address bytes */
	val = sys_readl(plat->regbase + CQSPI_REG_SIZE);
	/* Clear the previous value */
	val &= ~(CQSPI_REG_SIZE_PAGE_MASK << CQSPI_REG_SIZE_PAGE_LSB);
	val &= ~(CQSPI_REG_SIZE_BLOCK_MASK << CQSPI_REG_SIZE_BLOCK_LSB);
	val |= (plat->page_size << CQSPI_REG_SIZE_PAGE_LSB);
	val |= (plat->block_size << CQSPI_REG_SIZE_BLOCK_LSB);
	sys_writel(val, plat->regbase + CQSPI_REG_SIZE);

	/* Configure the remap address register, no remap */
	sys_writel(0, plat->regbase + CQSPI_REG_REMAP);

	/* Indirect mode configurations */
	sys_writel(plat->fifo_depth / 2, plat->regbase + CQSPI_REG_SRAMPARTITION);

	/* Disable all interrupts */
	sys_writel(0, plat->regbase + CQSPI_REG_IRQMASK);

	val = sys_readl(plat->regbase + CQSPI_REG_WR_COMPLETION_CTRL);
	val |= CQSPI_REG_WR_DISABLE_AUTO_POLL;
	sys_writel(val, plat->regbase + CQSPI_REG_WR_COMPLETION_CTRL);

	cadence_qspi_apb_controller_enable(plat->regbase);
}

static int cadence_qspi_apb_exec_flash_cmd(void *reg_base,
					   unsigned int val)
{
	unsigned int retry = CQSPI_REG_RETRY;

	/* Write the CMDCTRL without start execution. */
	sys_writel(val, reg_base + CQSPI_REG_CMDCTRL);
	/* Start execute */
	val |= CQSPI_REG_CMDCTRL_EXECUTE;
	sys_writel(val, reg_base + CQSPI_REG_CMDCTRL);

	while (retry--) {
		val = sys_readl(reg_base + CQSPI_REG_CMDCTRL);
		if ((val & CQSPI_REG_CMDCTRL_INPROGRESS) == 0)
			break;
		sys_udelay(1);
	}

	if (!retry) {
		printf("QSPI: flash command execution timeout\n");
		return -EIO;
	}

	/* Polling QSPI idle status. */
	if (!cadence_qspi_wait_idle(reg_base)) {
		printf("QSPI is still busy\n");
		return -EIO;
	}

	return 0;
}

static int cadence_qspi_setup_opcode_ext(struct cadence_spi_plat *plat,
					 const struct spi_mem_op *op,
					 unsigned int shift)
{
	unsigned int reg;
	uint8_t ext;

	if (op->cmd.nbytes != 2)
		return -EINVAL;

	/* Opcode extension is the LSB. */
	ext = op->cmd.opcode & 0xff;

	reg = sys_readl(plat->regbase + CQSPI_REG_OP_EXT_LOWER);
	reg &= ~(0xff << shift);
	reg |= ext << shift;
	sys_writel(reg, plat->regbase + CQSPI_REG_OP_EXT_LOWER);

	return 0;
}

static int cadence_qspi_enable_dtr(struct cadence_spi_plat *plat,
				   const struct spi_mem_op *op,
				   unsigned int shift,
				   bool enable)
{
	unsigned int reg;
	int ret;

	reg = sys_readl(plat->regbase + CQSPI_REG_CONFIG);

	if (enable) {
		reg |= CQSPI_REG_CONFIG_DTR_PROTO;
		reg |= CQSPI_REG_CONFIG_DUAL_OPCODE;

		/* Set up command opcode extension. */
		ret = cadence_qspi_setup_opcode_ext(plat, op, shift);
		if (ret)
			return ret;
	} else {
		reg &= ~CQSPI_REG_CONFIG_DTR_PROTO;
		reg &= ~CQSPI_REG_CONFIG_DUAL_OPCODE;
	}

	sys_writel(reg, plat->regbase + CQSPI_REG_CONFIG);

	return 0;
}

static int cadence_qspi_apb_command_read_setup(struct cadence_spi_plat *plat,
						const struct spi_mem_op *op)
{
	int ret;
	unsigned int reg;

	ret = cadence_qspi_set_protocol(plat, op);
	if (ret)
		return ret;

	ret = cadence_qspi_enable_dtr(plat, op, CQSPI_REG_OP_EXT_STIG_LSB,
				      plat->dtr);
	if (ret)
		return ret;

	reg = cadence_qspi_calc_rdreg(plat);
	sys_writel(reg, plat->regbase + CQSPI_REG_RD_INSTR);

	return 0;
}

/* For command RDID, RDSR. */
static int cadence_qspi_apb_command_read(struct cadence_spi_plat *plat,
				  const struct spi_mem_op *op)
{
	void *reg_base = plat->regbase;
	unsigned int reg = 0;
	unsigned int read_len;
	int status;
	unsigned int rxlen = op->data.nbytes;
	void *rxbuf = op->data.recv_buf;
	unsigned int dummy_clk;
	uint8_t opcode;

	if (rxlen > CQSPI_STIG_DATA_LEN_MAX || !rxbuf) {
		printf("QSPI: Invalid input arguments rxlen %u\n", rxlen);
		return -EINVAL;
	}

	if (plat->dtr)
		opcode = op->cmd.opcode >> 8;
	else
		opcode = op->cmd.opcode;
	reg = opcode << CQSPI_REG_CMDCTRL_OPCODE_LSB;

	/* Set up dummy cycles. */
	dummy_clk = op->dummy_cycles;
	if (dummy_clk > CQSPI_DUMMY_CLKS_MAX)
		return -ENOTSUPP;

	if (dummy_clk)
		reg |= (dummy_clk & CQSPI_REG_CMDCTRL_DUMMY_MASK)
		     << CQSPI_REG_CMDCTRL_DUMMY_LSB;


	reg |= (0x1 << CQSPI_REG_CMDCTRL_RD_EN_LSB);

	/* 0 means 1 byte. */
	reg |= (((rxlen - 1) & CQSPI_REG_CMDCTRL_RD_BYTES_MASK)
		<< CQSPI_REG_CMDCTRL_RD_BYTES_LSB);
	//reg = 0x9fa00000
	status = cadence_qspi_apb_exec_flash_cmd(reg_base, reg);
	if (status != 0)
		return status;

	reg = sys_readl(reg_base + CQSPI_REG_CMDREADDATALOWER);
	// read id: reg = 0x181860c8

	/* Put the read value into rx_buf */
	read_len = (rxlen > 4) ? 4 : rxlen;
	memcpy(rxbuf, &reg, read_len);
	rxbuf += read_len;

	if (rxlen > 4) {
		reg = sys_readl(reg_base + CQSPI_REG_CMDREADDATAUPPER);

		read_len = rxlen - read_len;
		memcpy(rxbuf, &reg, read_len);
	}
	return 0;
}

static int cadence_qspi_apb_command_write_setup(struct cadence_spi_plat *plat,
					 const struct spi_mem_op *op)
{
	int ret;
	unsigned int reg;

	ret = cadence_qspi_set_protocol(plat, op);
	if (ret)
		return ret;

	ret = cadence_qspi_enable_dtr(plat, op, CQSPI_REG_OP_EXT_STIG_LSB,
				      plat->dtr);
	if (ret)
		return ret;

	reg = cadence_qspi_calc_rdreg(plat);
	sys_writel(reg, plat->regbase + CQSPI_REG_RD_INSTR);

	return 0;
}

/* For commands: WRSR, WREN, WRDI, CHIP_ERASE, BE, etc. */
static int cadence_qspi_apb_command_write(struct cadence_spi_plat *plat,
				   const struct spi_mem_op *op)
{
	unsigned int reg = 0;
	unsigned int wr_data;
	unsigned int wr_len;
	unsigned int txlen = op->data.nbytes;
	const void *txbuf = op->data.send_buf;
	void *reg_base = plat->regbase;
	uint32_t addr;
	uint8_t opcode;

	/* Reorder address to SPI bus order if only transferring address */
	if (!txlen) {
		addr = cpu_to_be32(op->addr.val);
		if (op->addr.nbytes == 3)
			addr >>= 8;
		txbuf = &addr;
		txlen = op->addr.nbytes;
	}

	if (txlen > CQSPI_STIG_DATA_LEN_MAX) {
		printf("QSPI: Invalid input arguments txlen %u\n", txlen);
		return -EINVAL;
	}

	if (plat->dtr)
		opcode = op->cmd.opcode >> 8;
	else
		opcode = op->cmd.opcode;

	reg |= opcode << CQSPI_REG_CMDCTRL_OPCODE_LSB;
	//printf(">>>>>>>>dtr: %d, cmd: 0x%x\n", plat->dtr, opcode);

	if (txlen) {
		/* writing data = yes */
		reg |= (0x1 << CQSPI_REG_CMDCTRL_WR_EN_LSB);
		reg |= ((txlen - 1) & CQSPI_REG_CMDCTRL_WR_BYTES_MASK)
			<< CQSPI_REG_CMDCTRL_WR_BYTES_LSB;

		wr_len = txlen > 4 ? 4 : txlen;
		memcpy(&wr_data, txbuf, wr_len);
		sys_writel(wr_data, reg_base +
			CQSPI_REG_CMDWRITEDATALOWER);

		if (txlen > 4) {
			txbuf += wr_len;
			wr_len = txlen - wr_len;
			memcpy(&wr_data, txbuf, wr_len);
			sys_writel(wr_data, reg_base +
				CQSPI_REG_CMDWRITEDATAUPPER);
		}
	}

	/* Execute the command */
	return cadence_qspi_apb_exec_flash_cmd(reg_base, reg);
}

/* Opcode + Address (3/4 bytes) + dummy bytes (0-4 bytes) */
static int cadence_qspi_apb_read_setup(struct cadence_spi_plat *plat,
				const struct spi_mem_op *op)
{
	unsigned int reg;
	unsigned int rd_reg;
	unsigned int dummy_clk;
	int ret;
	uint8_t opcode;

	ret = cadence_qspi_set_protocol(plat, op);
	if (ret)
		return ret;

	ret = cadence_qspi_enable_dtr(plat, op, CQSPI_REG_OP_EXT_READ_LSB,
				      plat->dtr);
	if (ret)
		return ret;

	/* Setup the indirect trigger address */
	sys_writel(plat->trigger_address,
	       plat->regbase + CQSPI_REG_INDIRECTTRIGGER);

	/* Configure the opcode */
	if (plat->dtr)
		opcode = op->cmd.opcode >> 8;
	else
		opcode = op->cmd.opcode;

	rd_reg = opcode << CQSPI_REG_RD_INSTR_OPCODE_LSB;
	rd_reg |= cadence_qspi_calc_rdreg(plat);

	sys_writel(op->addr.val, plat->regbase + CQSPI_REG_INDIRECTRDSTARTADDR);

	/* Convert to clock cycles. */
	dummy_clk = op->dummy_cycles;
	if (dummy_clk > CQSPI_DUMMY_CLKS_MAX)
		return -ENOTSUPP;

	if (dummy_clk)
		rd_reg |= (dummy_clk & CQSPI_REG_RD_INSTR_DUMMY_MASK)
			<< CQSPI_REG_RD_INSTR_DUMMY_LSB;

	sys_writel(rd_reg, plat->regbase + CQSPI_REG_RD_INSTR);

	/* set device size */
	reg = sys_readl(plat->regbase + CQSPI_REG_SIZE);
	reg &= ~CQSPI_REG_SIZE_ADDRESS_MASK;
	reg |= (op->addr.nbytes - 1);
	sys_writel(reg, plat->regbase + CQSPI_REG_SIZE);
	return 0;
}

static uint32_t cadence_qspi_get_rd_sram_level(struct cadence_spi_plat *plat)
{
	uint32_t reg = sys_readl(plat->regbase + CQSPI_REG_SDRAMLEVEL);
	reg >>= CQSPI_REG_SDRAMLEVEL_RD_LSB;
	return reg & CQSPI_REG_SDRAMLEVEL_RD_MASK;
}

static int cadence_qspi_wait_for_data(struct cadence_spi_plat *plat)
{
	unsigned int timeout = 10000;
	uint32_t reg;

	while (timeout--) {
		reg = cadence_qspi_get_rd_sram_level(plat);
		if (reg)
			return reg;
		sys_udelay(1);
	}

	return -ETIMEDOUT;
}

static int
cadence_qspi_apb_indirect_read_execute(struct cadence_spi_plat *plat,
				       unsigned int n_rx, uint8_t *rxbuf)
{
	unsigned int remaining = n_rx;
	unsigned int bytes_to_read = 0;
	int ret;

	sys_writel(n_rx, plat->regbase + CQSPI_REG_INDIRECTRDBYTES);

	/* Start the indirect read transfer */
	sys_writel(CQSPI_REG_INDIRECTRD_START,
	       plat->regbase + CQSPI_REG_INDIRECTRD);

	while (remaining > 0) {
		ret = cadence_qspi_wait_for_data(plat);
		if (ret < 0) {
			printf("Indirect write timed out (%i)\n", ret);
			goto failrd;
		}

		bytes_to_read = ret;

		while (bytes_to_read != 0) {
			bytes_to_read *= plat->fifo_width;
			bytes_to_read = bytes_to_read > remaining ?
					remaining : bytes_to_read;
			/*
			 * Handle non-4-byte aligned access to avoid
			 * data abort.
			 */
			if (((uintptr_t)rxbuf % 4) || (bytes_to_read % 4))
				readsb(plat->ahbbase, rxbuf, bytes_to_read);
			else
				readsl(plat->ahbbase, rxbuf,
				       bytes_to_read >> 2);
			rxbuf += bytes_to_read;
			remaining -= bytes_to_read;
			bytes_to_read = cadence_qspi_get_rd_sram_level(plat);
		}
	}

	/* Check indirect done status */
	ret = wait_for_bit_le32(plat->regbase + CQSPI_REG_INDIRECTRD,
				CQSPI_REG_INDIRECTRD_DONE, 1, 10, 0);
	if (ret) {
		printf("Indirect read completion error (%i)\n", ret);
		goto failrd;
	}

	/* Clear indirect completion status */
	sys_writel(CQSPI_REG_INDIRECTRD_DONE,
	       plat->regbase + CQSPI_REG_INDIRECTRD);

	return 0;

failrd:
	/* Cancel the indirect read */
	sys_writel(CQSPI_REG_INDIRECTRD_CANCEL,
	       plat->regbase + CQSPI_REG_INDIRECTRD);
	return ret;
}

/* Opcode + Address (3/4 bytes) */
static int cadence_qspi_apb_write_setup(struct cadence_spi_plat *plat,
				 const struct spi_mem_op *op)
{
	unsigned int reg;
	int ret;
	uint8_t opcode;

	ret = cadence_qspi_set_protocol(plat, op);
	if (ret)
		return ret;

	ret = cadence_qspi_enable_dtr(plat, op, CQSPI_REG_OP_EXT_WRITE_LSB,
				      plat->dtr);
	if (ret)
		return ret;

	/* Setup the indirect trigger address */
	sys_writel(plat->trigger_address,
	       plat->regbase + CQSPI_REG_INDIRECTTRIGGER);

	/* Configure the opcode */
	if (plat->dtr)
		opcode = op->cmd.opcode >> 8;
	else
		opcode = op->cmd.opcode;

	reg = opcode << CQSPI_REG_WR_INSTR_OPCODE_LSB;
	reg |= plat->data_width << CQSPI_REG_WR_INSTR_TYPE_DATA_LSB;
	reg |= plat->addr_width << CQSPI_REG_WR_INSTR_TYPE_ADDR_LSB;
	sys_writel(reg, plat->regbase + CQSPI_REG_WR_INSTR);

	reg = cadence_qspi_calc_rdreg(plat);
	sys_writel(reg, plat->regbase + CQSPI_REG_RD_INSTR);

	sys_writel(op->addr.val, plat->regbase + CQSPI_REG_INDIRECTWRSTARTADDR);

	if (plat->dtr) {
		/*
		 * Some flashes like the cypress Semper flash expect a 4-byte
		 * dummy address with the Read SR command in DTR mode, but this
		 * controller does not support sending address with the Read SR
		 * command. So, disable write completion polling on the
		 * controller's side. spi-nor will take care of polling the
		 * status register.
		 */
		reg = sys_readl(plat->regbase + CQSPI_REG_WR_COMPLETION_CTRL);
		reg |= CQSPI_REG_WR_DISABLE_AUTO_POLL;
		sys_writel(reg, plat->regbase + CQSPI_REG_WR_COMPLETION_CTRL);
	}

	reg = sys_readl(plat->regbase + CQSPI_REG_SIZE);
	reg &= ~CQSPI_REG_SIZE_ADDRESS_MASK;
	reg |= (op->addr.nbytes - 1);
	sys_writel(reg, plat->regbase + CQSPI_REG_SIZE);
	return 0;
}

static int
cadence_qspi_apb_indirect_write_execute(struct cadence_spi_plat *plat,
					unsigned int n_tx, const uint8_t *txbuf)
{
	unsigned int page_size = plat->page_size;
	unsigned int remaining = n_tx;
	const uint8_t *bb_txbuf = txbuf;
//	void *bounce_buf = NULL;
	unsigned int write_bytes;
	int ret;
	int i;

	/*
	 * Use bounce buffer for non 32 bit aligned txbuf to avoid data
	 * aborts
	 */
/*
	if ((uintptr_t)txbuf % 4) {
		bounce_buf = malloc(n_tx);
		if (!bounce_buf)
			return -ENOMEM;
		memcpy(bounce_buf, txbuf, n_tx);
		bb_txbuf = bounce_buf;
	}
*/

	/* Configure the indirect read transfer bytes */
	sys_writel(n_tx, plat->regbase + CQSPI_REG_INDIRECTWRBYTES);

	/* Start the indirect write transfer */
	sys_writel(CQSPI_REG_INDIRECTWR_START,
	       plat->regbase + CQSPI_REG_INDIRECTWR);

	/*
	 * Some delay is required for the above bit to be internally
	 * synchronized by the QSPI module.
	 */
	//ndelay(plat->wr_delay);
	for (i = 0; i<100; i++)
		;

	while (remaining > 0) {
		write_bytes = remaining > page_size ? page_size : remaining;
		writesl(plat->ahbbase, bb_txbuf, write_bytes >> 2);
		if (write_bytes % 4)
			writesb(plat->ahbbase,
				bb_txbuf + rounddown(write_bytes, 4),
				write_bytes % 4);

		ret = wait_for_bit_le32(plat->regbase + CQSPI_REG_SDRAMLEVEL,
					CQSPI_REG_SDRAMLEVEL_WR_MASK <<
					CQSPI_REG_SDRAMLEVEL_WR_LSB, 0, 10, 0);
		if (ret) {
			printf("Indirect write timed out (%i)\n", ret);
			goto failwr;
		}

		bb_txbuf += write_bytes;
		remaining -= write_bytes;
	}

	/* Check indirect done status */
	ret = wait_for_bit_le32(plat->regbase + CQSPI_REG_INDIRECTWR,
				CQSPI_REG_INDIRECTWR_DONE, 1, 10, 0);
	if (ret) {
		printf("Indirect write completion error (%d)\n", ret);
		goto failwr;
	}

	/* Clear indirect completion status */
	sys_writel(CQSPI_REG_INDIRECTWR_DONE,
	       plat->regbase + CQSPI_REG_INDIRECTWR);
	//if (bounce_buf)
	//	free(bounce_buf);
	return 0;

failwr:
	/* Cancel the indirect write */
	sys_writel(CQSPI_REG_INDIRECTWR_CANCEL,
	       plat->regbase + CQSPI_REG_INDIRECTWR);
	//if (bounce_buf)
	//	free(bounce_buf);
	return ret;
}

static int cadence_spi_write_speed(struct cadence_spi_plat *plat, unsigned int hz)
{
	cadence_qspi_apb_config_baudrate_div(plat->regbase,
					     plat->ref_clk_hz, hz);

	/* Reconfigure delay timing if speed is changed. */
	cadence_qspi_apb_delay(plat->regbase, plat->ref_clk_hz, hz,
			       plat->tshsl_ns, plat->tsd2d_ns,
			       plat->tchsh_ns, plat->tslch_ns);

	return 0;
}

static int cadence_spi_read_id(struct cadence_spi_plat *plat, uint8_t len,
			       uint8_t *idcode)
{
	struct spi_mem_op op = SPI_MEM_OP(SPI_MEM_OP_CMD(0x9F, 4),
					  SPI_MEM_OP_NO_ADDR,
					  SPI_MEM_OP_DATA_IN(len, idcode, 4));

	return cadence_qspi_apb_command_read(plat, &op);
}

/* Calibration sequence to determine the read data capture delay register */
static int spi_calibration(struct cadence_spi_plat *plat, unsigned int hz)
{
	void *base = plat->regbase;
	unsigned int idcode = 0, temp = 0;
	int err = 0, i, range_lo = -1, range_hi = -1;

	/* start with slowest clock (500 kHz) */
	cadence_spi_write_speed(plat, 500000);

	/* configure the read data capture delay register to 0 */
	cadence_qspi_apb_readdata_capture(base, 1, 0);

	/* Enable QSPI */
	cadence_qspi_apb_controller_enable(base);

	/* Set ChipSelect */
	//cadence_qspi_apb_chipselect(base, CS_NUM, plat->is_decoded_cs);

	/* read the ID which will be our golden value */
	err = cadence_spi_read_id(plat, 3, (uint8_t *)&idcode);
	if (err) {
		printf("SF: Calibration failed (read)\n");
		return err;
	}
	printf(">>>>>>>>spi_calibration: idcode = 0x%x\n", idcode);

	/* use back the intended clock and find low range */
	cadence_spi_write_speed(plat, hz);
	for (i = 0; i < CQSPI_READ_CAPTURE_MAX_DELAY; i++) {
		/* Disable QSPI */
		cadence_qspi_apb_controller_disable(base);

		/* reconfigure the read data capture delay register */
		cadence_qspi_apb_readdata_capture(base, 1, i);

		/* Enable back QSPI */
		cadence_qspi_apb_controller_enable(base);

		/* issue a RDID to get the ID value */
		err = cadence_spi_read_id(plat, 3, (uint8_t *)&temp);
		if (err) {
			printf("SF: Calibration failed (read)\n");
			return err;
		}

		/* search for range lo */
		if (range_lo == -1 && temp == idcode) {
			range_lo = i;
			continue;
		}

		/* search for range hi */
		if (range_lo != -1 && temp != idcode) {
			range_hi = i - 1;
			break;
		}
		range_hi = i;
	}

	if (range_lo == -1) {
		printf("SF: Calibration failed (low range)\n");
		return err;
	}

	/* Disable QSPI for subsequent initialization */
	cadence_qspi_apb_controller_disable(base);

	/* configure the final value for read data capture delay register */
	cadence_qspi_apb_readdata_capture(base, 1, (range_hi + range_lo) / 2);
	printf("SF: Read data capture delay calibrated to %i (%i - %i)\n",
	      (range_hi + range_lo) / 2, range_lo, range_hi);

	/* just to ensure we do once only when speed or chip select change */
	spi_priv.qspi_calibrated_hz = hz;
	spi_priv.qspi_calibrated_cs = CS_NUM;

	return 0;
}

int cadence_spi_set_speed(struct cadence_spi_plat *plat, unsigned int hz)
{
	int err;

	if (hz > plat->max_hz)
		hz = plat->max_hz;

	/* Disable QSPI */
	cadence_qspi_apb_controller_disable(plat->regbase);

	/*
	 * If the device tree already provides a read delay value, use that
	 * instead of calibrating.
	 */
	if (plat->read_delay >= 0) {
		cadence_spi_write_speed(plat, hz);
		cadence_qspi_apb_readdata_capture(plat->regbase, 1,
						  plat->read_delay);
	} else if (spi_priv.previous_hz != hz ||
		   spi_priv.qspi_calibrated_hz != hz ||
		   spi_priv.qspi_calibrated_cs != CS_NUM) {
		/*
		 * Calibration required for different current SCLK speed,
		 * requested SCLK speed or chip select
		 */
		err = spi_calibration(plat, hz);
		if (err)
			return err;

		/* prevent calibration run when same as previous request */
		spi_priv.previous_hz = hz;
	}

	/* Enable QSPI */
	cadence_qspi_apb_controller_enable(plat->regbase);

	printf("%s: speed=%d\n", __func__, hz);
	return 0;
}

void cadence_spi_set_mode(struct cadence_spi_plat *plat, unsigned char mode)
{
	/* Disable QSPI */
	cadence_qspi_apb_controller_disable(plat->regbase);

	/* Set SPI mode */
	cadence_qspi_apb_set_clk_mode(plat->regbase, mode);

	/* Enable Direct Access Controller */
	if (plat->use_dac_mode)
		cadence_qspi_apb_dac_mode_enable(plat->regbase);

	/* Enable QSPI */
	cadence_qspi_apb_controller_enable(plat->regbase);
}

int cadence_spi_xfer(struct cadence_spi_plat *plat,
		     const struct spi_mem_op *op)

{
	void *base = plat->regbase;
	int err = 0;
	uint32_t mode = 0;
	size_t len = op->data.nbytes;
	void *recv_buf = NULL;
	const void *send_buf;

	/* Set Chip select */
	cadence_qspi_apb_chipselect(base, CS_NUM, plat->is_decoded_cs);

	if (op->data.recv_buf) {
		if (!op->addr.nbytes)
			mode = CQSPI_STIG_READ;	// Use STIG if no address
		else
			mode = CQSPI_READ;
	} else {
		if (!op->addr.nbytes || !op->data.nbytes)
			mode = CQSPI_STIG_WRITE;
		else
			mode = CQSPI_WRITE;
	}

	switch (mode) {
	case CQSPI_STIG_READ:
		err = cadence_qspi_apb_command_read_setup(plat, op);
		if (!err)
			err = cadence_qspi_apb_command_read(plat, op);
		break;

	case CQSPI_STIG_WRITE:
		err = cadence_qspi_apb_command_write_setup(plat, op);
		if (!err)
			err = cadence_qspi_apb_command_write(plat, op);
		break;

	case CQSPI_READ:
		err = cadence_qspi_apb_read_setup(plat, op);
		if (!err) {
			recv_buf = op->data.recv_buf;
			err = cadence_qspi_apb_indirect_read_execute(plat,
								len, recv_buf);
		}
		break;

	case CQSPI_WRITE:
		err = cadence_qspi_apb_write_setup(plat, op);
		if (!err) {
			send_buf = op->data.send_buf;
			err = cadence_qspi_apb_indirect_write_execute(plat,
								len, send_buf);
		}
		break;

	default:
		err = -1;
		break;
	}

	return err;
}
