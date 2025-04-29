#include <stdio.h>
#include "tick.h"
#include "board.h"
#include "hal_i2c.h"

#ifndef ETIMEDOUT
#define ETIMEDOUT	110
#endif

/*
 * i2c_flush_rxfifo - Flushes the i2c RX FIFO
 *
 * Flushes the i2c RX FIFO
 */
static void i2c_flush_rxfifo(struct i2c_regs *i2c_base)
{
	unsigned int tmp;

	while (i2c_base->ic_status & IC_STATUS_RFNE)
		tmp = i2c_base->ic_cmd_data;
}

/*
 * i2c_wait_for_bb - Waits for bus busy
 *
 * Waits for bus busy
 */
static int i2c_wait_for_bb(struct i2c_regs *i2c_base)
{
	unsigned long start_time_bb = get_ticks();

	while ((i2c_base->ic_status & IC_STATUS_MA) ||
	       !(i2c_base->ic_status & IC_STATUS_TFE)) {
		/* Evaluate timeout */
		if ((get_ticks() - start_time_bb) > (unsigned long)(I2C_BYTE_TO_BB))
			return 1;
	}

	return 0;
}

static int dw_i2c_enable(i2c_regs_t *i2c_base, int enable)
{
	uint32_t ena = enable ? IC_ENABLE_0B : 0;
	int timeout = 100;

	do {
		i2c_base->ic_enable = ena;
		if ((i2c_base->ic_enable_status & IC_ENABLE_0B) == ena)
			return 0;

		/*
		 * Wait 10 times the signaling period of the highest I2C
		 * transfer supported by the driver (for 400KHz this is
		 * 25us) as described in the DesignWare I2C databook.
		 */
		sys_udelay(25);
	} while (timeout--);
	printf("timeout in %sabling I2C adapter\n", enable ? "en" : "dis");

	return -ETIMEDOUT;
}

/*
 * i2c_setaddress - Sets the target slave address
 * @i2c_addr:	target i2c address
 *
 * Sets the target slave address.
 */
static void i2c_setaddress(struct i2c_regs *i2c_base, unsigned int i2c_addr)
{
	/* Disable i2c */
	dw_i2c_enable(i2c_base, 0);

	i2c_base->ic_tar = i2c_addr;

	/* Enable i2c */
	dw_i2c_enable(i2c_base, 1);
}

static int i2c_xfer_finish(struct i2c_regs *i2c_base)
{
	unsigned long start_stop_det = get_ticks();
	unsigned int tmp;

	while (1) {
		if (i2c_base->ic_raw_intr_stat & IC_STOP_DET) {
			tmp = i2c_base->ic_clr_stop_det;
			break;
		} else if ((get_ticks() - start_stop_det) > I2C_STOPDET_TO) {
			break;
		}
	}

	if (i2c_wait_for_bb(i2c_base)) {
		printf("Timed out waiting for bus\n");
		return 1;
	}

	i2c_flush_rxfifo(i2c_base);

	return 0;
}

int hal_i2c_master_read(i2c_regs_t *i2c_base, const uint16_t dev_addr,
			uint8_t *buffer, int len)
{
	unsigned long start_time_rx;
	unsigned int active = 0;

	if (i2c_wait_for_bb(i2c_base))
		return 1;

	i2c_setaddress(i2c_base, dev_addr);

	start_time_rx = get_ticks();
	while (len) {
		if (!active) {
			/*
			 * Avoid writing to ic_cmd_data multiple times
			 * in case this loop spins too quickly and the
			 * ic_status RFNE bit isn't set after the first
			 * write. Subsequent writes to ic_cmd_data can
			 * trigger spurious i2c transfer.
			 */
			if (len == 1)
				i2c_base->ic_cmd_data = IC_CMD | IC_STOP;
			else
				i2c_base->ic_cmd_data = IC_CMD;
			active = 1;
		}

		if (i2c_base->ic_status & IC_STATUS_RFNE) {
			*buffer++ = (uint8_t)i2c_base->ic_cmd_data;
			len--;
			start_time_rx = get_ticks();
			active = 0;
		} else if ((get_ticks() - start_time_rx) > I2C_BYTE_TO) {
			printf("i2c_read timeout!!\n");
			return 1;
		}
	}

	return i2c_xfer_finish(i2c_base);
}

/*
 * i2c_write - Write to i2c memory
 * @chip:	target i2c address
 * @buffer:	buffer for write data
 * @len:	no of bytes to be read
 *
 * Write to i2c memory.
 */
int hal_i2c_master_write(i2c_regs_t *i2c_base, const uint16_t dev_addr,
			uint8_t *buffer, int len)
{
	int nb = len;
	unsigned long start_time_tx;

	if (i2c_wait_for_bb(i2c_base))
		return 1;

	i2c_setaddress(i2c_base, dev_addr);

	start_time_tx = get_ticks();
	while (len) {
		if (i2c_base->ic_status & IC_STATUS_TFNF) {
			if (--len == 0) {
				i2c_base->ic_cmd_data = *buffer | IC_STOP;
			} else {
				i2c_base->ic_cmd_data = *buffer;
			}
			buffer++;
			start_time_tx = get_ticks();

		} else if ((get_ticks() - start_time_tx) > (nb * I2C_BYTE_TO)) {
			printf("Timed out. i2c write Failed\n");
			return 1;
		}
	}

	return i2c_xfer_finish(i2c_base);
}

static uint32_t i2c_dw_scl_hcnt(uint32_t ic_clk, uint32_t tSYMBOL, uint32_t tf,
				int cond, int offset)
{
	/*
	 * DesignWare I2C core doesn't seem to have solid strategy to meet
	 * the tHD;STA timing spec.  Configuring _HCNT based on tHIGH spec
	 * will result in violation of the tHD;STA spec.
	 */
	if (cond)
		/*
		 * Conditional expression:
		 *
		 *   IC_[FS]S_SCL_HCNT + (1+4+3) >= IC_CLK * tHIGH
		 *
		 * This is based on the DW manuals, and represents an ideal
		 * configuration.  The resulting I2C bus speed will be
		 * faster than any of the others.
		 *
		 * If your hardware is free from tHD;STA issue, try this one.
		 */
		return ((ic_clk/1000) * tSYMBOL + 500000) / 1000000 - 8 + offset;
	else
		/*
		 * Conditional expression:
		 *
		 *   IC_[FS]S_SCL_HCNT + 3 >= IC_CLK * (tHD;STA + tf)
		 *
		 * This is just experimental rule; the tHD;STA period turned
		 * out to be proportinal to (_HCNT + 3).  With this setting,
		 * we could meet both tHIGH and tHD;STA timing specs.
		 *
		 * If unsure, you'd better to take this alternative.
		 *
		 * The reason why we need to take into account "tf" here,
		 * is the same as described in i2c_dw_scl_lcnt().
		 */
		return ((ic_clk/1000) * (tSYMBOL + tf) + 500000) / 1000000
			- 3 + offset;
}

static uint32_t i2c_dw_scl_lcnt(uint32_t ic_clk, uint32_t tLOW, uint32_t tf, int offset)
{
	/*
	 * Conditional expression:
	 *
	 *   IC_[FS]S_SCL_LCNT + 1 >= IC_CLK * (tLOW + tf)
	 *
	 * DW I2C core starts counting the SCL CNTs for the LOW period
	 * of the SCL clock (tLOW) as soon as it pulls the SCL line.
	 * In order to meet the tLOW timing spec, we need to take into
	 * account the fall time of SCL signal (tf).  Default tf value
	 * should be 0.3 us, for safety.
	 */
	return (((ic_clk/1000) * (tLOW + tf) + 500000) / 1000000) - 1 + offset;
}

void i2c_dw_set_sda_hold(i2c_regs_t *base)
{
	struct dw_i2c_speed_config config;
	if (base->comp_version >= DW_IC_SDA_HOLD_MIN_VERS) {
		if (!config.sda_hold) {
			/* Keep previous hold time setting if no one set it */
			config.sda_hold = base->ic_sda_hold;
		}

		/*
		 * Workaround for avoiding TX arbitration lost in case I2C
		 * slave pulls SDA down "too quickly" after falling edge of
		 * SCL by enabling non-zero SDA RX hold. Specification says it
		 * extends incoming SDA low to high transition while SCL is
		 * high but it appears to help also above issue.
		 */
		if (!(config.sda_hold & DW_IC_SDA_HOLD_RX_MASK))
			config.sda_hold |= 1 << DW_IC_SDA_HOLD_RX_SHIFT;

		printf("SDA Hold Time TX:RX = %d:%d\n",
			config.sda_hold & ~(uint32_t)DW_IC_SDA_HOLD_RX_MASK,
			config.sda_hold >> DW_IC_SDA_HOLD_RX_SHIFT);
		base->ic_sda_hold = config.sda_hold;
	}
}

static int i2c_dw_set_timings_master(i2c_regs_t *base,
				     enum i2c_speed_mode speed,
				     uint32_t i2c_clk)
{
	uint32_t comp_param1;
	uint32_t sda_falling_time, scl_falling_time;
	const char *fp_str = "";
	int value, ret = 0;
	unsigned int cntl;

	cntl = base->ic_con & (~IC_CON_SPD_MSK);

	if (speed == I2C_SPEED_MODE_STANDARD) {
		sda_falling_time = 500; /* ns */
		scl_falling_time = 500; /* ns */
		/* Calculate SCL timing parameters for standard mode if not set */
		base->ic_ss_scl_hcnt = i2c_dw_scl_hcnt(i2c_clk,
						4000,	/* tHD;STA = tHIGH = 4.0 us */
						sda_falling_time,
						0,	/* 0: DW default, 1: Ideal */
						0);	/* No offset */
		base->ic_ss_scl_lcnt = i2c_dw_scl_lcnt(i2c_clk,
						4700,	/* tLOW = 4.7 us */
						scl_falling_time,
						0);	/* No offset */
		cntl |= IC_CON_SPD_SS;
		printf("Standard Mode HCNT:LCNT = %d:%d\n",
			base->ic_ss_scl_hcnt, base->ic_ss_scl_lcnt);
	}

	/*
	 * Set SCL timing parameters for fast mode or fast mode plus. Only
	 * difference is the timing parameter values since the registers are
	 * the same.
	 */
	else if (speed == I2C_SPEED_MODE_FAST_PLUS) {
		/*
		 * Check are Fast Mode Plus parameters available. Calculate
		 * SCL timing parameters for Fast Mode Plus if not set.
		 */
		sda_falling_time = 300; /* ns */
		scl_falling_time = 300; /* ns */
		base->ic_fs_scl_hcnt = i2c_dw_scl_hcnt(i2c_clk,
					260,	/* tHIGH = 260 ns */
					sda_falling_time,
					0,	/* DW default */
					0);	/* No offset */
		base->ic_fs_scl_lcnt = i2c_dw_scl_lcnt(i2c_clk,
					500,	/* tLOW = 500 ns */
					scl_falling_time,
					0);	/* No offset */
		cntl |= IC_CON_SPD_FS;
		fp_str = " Plus";
		printf("Fast Mode%s HCNT:LCNT = %d:%d\n", fp_str,
			base->ic_fs_scl_hcnt, base->ic_fs_scl_lcnt);
	}
	/*
	 * Calculate SCL timing parameters for fast mode if not set. They are
	 * needed also in high speed mode.
	 */
	else if (speed == I2C_SPEED_MODE_FAST) {
		sda_falling_time = 300; /* ns */
		scl_falling_time = 300; /* ns */
		base->ic_fs_scl_hcnt = i2c_dw_scl_hcnt(i2c_clk,
					600,	/* tHD;STA = tHIGH = 0.6 us */
					sda_falling_time,
					0,	/* 0: DW default, 1: Ideal */
					0);	/* No offset */
		base->ic_fs_scl_lcnt = i2c_dw_scl_lcnt(i2c_clk,
					1300,	/* tLOW = 1.3 us */
					scl_falling_time,
					0);	/* No offset */
		cntl |= IC_CON_SPD_FS;
		printf("Fast Mode%s HCNT:LCNT = %d:%d\n", fp_str,
			base->ic_fs_scl_hcnt, base->ic_fs_scl_lcnt);
	}


	/* Check is high speed possible and fall back to fast mode if not */
	if (speed == I2C_SPEED_MODE_HIGH) {
		if ((base->comp_param1 & DW_IC_COMP_PARAM_1_SPEED_MODE_MASK)
			!= DW_IC_COMP_PARAM_1_SPEED_MODE_HIGH) {
			printf("High Speed not supported!\n");
			return -1;
		} else {
			sda_falling_time = 300; /* ns */
			scl_falling_time = 300; /* ns */
			base->ic_hs_scl_hcnt = i2c_dw_scl_hcnt(i2c_clk,
						160,	/* tHIGH = 160 ns */
						sda_falling_time,
						0,	/* DW default */
						0);	/* No offset */
			base->ic_hs_scl_lcnt = i2c_dw_scl_lcnt(i2c_clk,
						320,	/* tLOW = 320 ns */
						scl_falling_time,
						0);	/* No offset */
		}
		cntl |= IC_CON_SPD_HS;
		printf("High Speed Mode HCNT:LCNT = %d:%d\n",
			base->ic_hs_scl_hcnt, base->ic_hs_scl_lcnt);
	}
	base->ic_con = cntl;
	i2c_dw_set_sda_hold(base);
	return ret;
}

int hal_i2c_init(i2c_regs_t *i2c_base, uint32_t core_clk, enum i2c_speed_mode speed)
{
	int ret;

	/* Disable i2c */
	ret = dw_i2c_enable(i2c_base, 0);
	if (ret)
		return ret;

	i2c_base->ic_con = IC_CON_SD | IC_CON_RE | IC_CON_SPD_FS | IC_CON_MM;
	i2c_base->ic_rx_tl = 0;
	i2c_base->ic_tx_tl = 0;
	i2c_base->ic_intr_mask = IC_STOP_DET;
	i2c_base->ic_tar = I2C_MASTER_ADDR_DEF;

	i2c_dw_set_timings_master(i2c_base, speed, core_clk);

	/* Enable i2c */
	dw_i2c_enable(i2c_base, 1);
}
