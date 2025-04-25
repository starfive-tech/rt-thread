/**
 ******************************************************************************
 * @copyright Copyright (c) 2020 StarFive Technology Co.,Ltd.
 * @file hal_i2c_dw_apb_i2c.h
 * @author StarFive FW Team
 * @brief
 ******************************************************************************
 */
#ifndef __HAL_I2C_H__
#define __HAL_I2C_H__

#include "hal_soc.h"

//#define BIT(n)		(1 << (n % 32))
#define CONFIG_SYS_HZ 1000
#define DW_IC_SDA_HOLD_MIN_VERS 0x3131312A
#define DW_IC_SDA_HOLD_RX_SHIFT		16
#define DW_IC_SDA_HOLD_RX_MASK		GENMASK(23, 16)

typedef struct i2c_regs {
	uint32_t ic_con;		/* 0x00 */
	uint32_t ic_tar;		/* 0x04 */
	uint32_t ic_sar;		/* 0x08 */
	uint32_t ic_hs_maddr;		/* 0x0c */
	uint32_t ic_cmd_data;		/* 0x10 */
	uint32_t ic_ss_scl_hcnt;	/* 0x14 */
	uint32_t ic_ss_scl_lcnt;	/* 0x18 */
	uint32_t ic_fs_scl_hcnt;	/* 0x1c */
	uint32_t ic_fs_scl_lcnt;	/* 0x20 */
	uint32_t ic_hs_scl_hcnt;	/* 0x24 */
	uint32_t ic_hs_scl_lcnt;	/* 0x28 */
	uint32_t ic_intr_stat;		/* 0x2c */
	uint32_t ic_intr_mask;		/* 0x30 */
	uint32_t ic_raw_intr_stat;	/* 0x34 */
	uint32_t ic_rx_tl;		/* 0x38 */
	uint32_t ic_tx_tl;		/* 0x3c */
	uint32_t ic_clr_intr;		/* 0x40 */
	uint32_t ic_clr_rx_under;	/* 0x44 */
	uint32_t ic_clr_rx_over;	/* 0x48 */
	uint32_t ic_clr_tx_over;	/* 0x4c */
	uint32_t ic_clr_rd_req;		/* 0x50 */
	uint32_t ic_clr_tx_abrt;	/* 0x54 */
	uint32_t ic_clr_rx_done;	/* 0x58 */
	uint32_t ic_clr_activity;	/* 0x5c */
	uint32_t ic_clr_stop_det;	/* 0x60 */
	uint32_t ic_clr_start_det;	/* 0x64 */
	uint32_t ic_clr_gen_call;	/* 0x68 */
	uint32_t ic_enable;		/* 0x6c */
	uint32_t ic_status;		/* 0x70 */
	uint32_t ic_txflr;		/* 0x74 */
	uint32_t ic_rxflr;		/* 0x78 */
	uint32_t ic_sda_hold;		/* 0x7c */
	uint32_t ic_tx_abrt_source;	/* 0x80 */
	uint32_t slv_data_nak_only;
	uint32_t dma_cr;
	uint32_t dma_tdlr;
	uint32_t dma_rdlr;
	uint32_t sda_setup;
	uint32_t ack_general_call;
	uint32_t ic_enable_status;	/* 0x9c */
	uint32_t fs_spklen;
	uint32_t hs_spklen;
	uint32_t clr_restart_det;
	uint8_t reserved[0xf4 - 0xac];
	uint32_t comp_param1;		/* 0xf4 */
	uint32_t comp_version;
	uint32_t comp_type;
} i2c_regs_t;

#define IC_CLK			166666666
#define NANO_TO_KILO		1000000

/* High and low times in different speed modes (in ns) */
#define MIN_SS_SCL_HIGHTIME	4000
#define MIN_SS_SCL_LOWTIME	4700
#define MIN_FS_SCL_HIGHTIME	600
#define MIN_FS_SCL_LOWTIME	1300
#define MIN_FP_SCL_HIGHTIME	260
#define MIN_FP_SCL_LOWTIME	500
#define MIN_HS_SCL_HIGHTIME	60
#define MIN_HS_SCL_LOWTIME	160

/* Worst case timeout for 1 byte is kept as 2ms */
#define TICKS_PER_MS		4000
//#define I2C_BYTE_TO		(CONFIG_SYS_HZ/500)
#define I2C_BYTE_TO		(100 * TICKS_PER_MS)
//#define I2C_STOPDET_TO	(CONFIG_SYS_HZ/500)
#define I2C_STOPDET_TO		(2 * TICKS_PER_MS)
#define I2C_BYTE_TO_BB		(I2C_BYTE_TO * 16)

/* i2c control register definitions */
#define IC_CON_SD		0x0040
#define IC_CON_RE		0x0020
#define IC_CON_10BITADDRMASTER	0x0010
#define IC_CON_10BITADDR_SLAVE	0x0008
#define IC_CON_SPD_MSK		0x0006
#define IC_CON_SPD_SS		0x0002
#define IC_CON_SPD_FS		0x0004
#define IC_CON_SPD_HS		0x0006
#define IC_CON_MM		0x0001

/* i2c target address register definitions */
#define TAR_ADDR		0x0050

/* i2c slave address register definitions */
#define IC_SLAVE_ADDR		0x0002

/* i2c data buffer and command register definitions */
#define IC_CMD			0x0100
#define IC_STOP			0x0200

/* i2c interrupt status register definitions */
#define IC_GEN_CALL		0x0800
#define IC_START_DET		0x0400
#define IC_STOP_DET		0x0200
#define IC_ACTIVITY		0x0100
#define IC_RX_DONE		0x0080
#define IC_TX_ABRT		0x0040
#define IC_RD_REQ		0x0020
#define IC_TX_EMPTY		0x0010
#define IC_TX_OVER		0x0008
#define IC_RX_FULL		0x0004
#define IC_RX_OVER 		0x0002
#define IC_RX_UNDER		0x0001

/* fifo threshold register definitions */
#define IC_TL0			0x00
#define IC_TL1			0x01
#define IC_TL2			0x02
#define IC_TL3			0x03
#define IC_TL4			0x04
#define IC_TL5			0x05
#define IC_TL6			0x06
#define IC_TL7			0x07
#define IC_RX_TL		IC_TL0
#define IC_TX_TL		IC_TL0

/* i2c enable register definitions */
#define IC_ENABLE_0B		0x0001

/* i2c status register  definitions */
#define IC_STATUS_SA		0x0040
#define IC_STATUS_MA		0x0020
#define IC_STATUS_RFF		0x0010
#define IC_STATUS_RFNE		0x0008
#define IC_STATUS_TFE		0x0004
#define IC_STATUS_TFNF		0x0002
#define IC_STATUS_ACT		0x0001

#define DW_IC_COMP_PARAM_1_SPEED_MODE_HIGH      (BIT(2) | BIT(3))
#define DW_IC_COMP_PARAM_1_SPEED_MODE_MASK      (BIT(2) | BIT(3))

#define I2C_MASTER_ADDR_DEF	0x10

/** enum i2c_speed_mode - standard I2C speed modes */
enum i2c_speed_mode {
	I2C_SPEED_MODE_STANDARD,
	I2C_SPEED_MODE_FAST,
	I2C_SPEED_MODE_FAST_PLUS,
	I2C_SPEED_MODE_HIGH,
	I2C_SPEED_MODE_FAST_ULTRA,
	I2C_SPEED_MODE_COUNT,
};

/** enum i2c_speed_rate - standard I2C speeds in Hz */
enum i2c_speed_rate {
	I2C_SPEED_STANDARD_RATE     = 100000,
	I2C_SPEED_FAST_RATE         = 400000,
	I2C_SPEED_FAST_PLUS_RATE    = 1000000,
	I2C_SPEED_HIGH_RATE         = 3400000,
	I2C_SPEED_FAST_ULTRA_RATE   = 5000000,
};

/** enum i2c_address_mode - available address modes */
enum i2c_address_mode {
	I2C_MODE_7_BIT,
	I2C_MODE_10_BIT
};

/**
 * struct dw_scl_sda_cfg - I2C timing configuration
 *
 * @ss_hcnt: Standard speed high time in ns
 * @fs_hcnt: Fast speed high time in ns
 * @hs_hcnt: High speed high time in ns
 * @ss_lcnt: Standard speed low time in ns
 * @fs_lcnt: Fast speed low time in ns
 * @hs_lcnt: High speed low time in ns
 * @sda_hold: SDA hold time
 */
/*
struct dw_scl_sda_cfg {
	u32 ss_hcnt;
	u32 fs_hcnt;
	u32 hs_hcnt;
	u32 ss_lcnt;
	u32 fs_lcnt;
	u32 hs_lcnt;
	u32 sda_hold;
};
*/

/**
 * struct dw_i2c_speed_config - timings to use for a particular speed
 *
 * This holds calculated values to be written to the I2C controller. Each value
 * is represented as a number of IC clock cycles.
 *
 * @scl_lcnt: Low count value for SCL
 * @scl_hcnt: High count value for SCL
 * @sda_hold: Data hold count
 * @speed_mode: Speed mode being used
 */
struct dw_i2c_speed_config {
	/* SCL high and low period count */
	uint16_t scl_lcnt;
	uint16_t scl_hcnt;
	uint32_t sda_hold;
	enum i2c_speed_mode speed_mode;
};

/**
 * struct dw_i2c - private information for the bus
 *
 * @regs: Registers pointer
 * @scl_sda_cfg: Deprecated information for x86 (should move to device tree)
 * @resets: Resets for the I2C controller
 * @scl_rise_time_ns: Configured SCL rise time in nanoseconds
 * @scl_fall_time_ns: Configured SCL fall time in nanoseconds
 * @sda_hold_time_ns: Configured SDA hold time in nanoseconds
 * @has_spk_cnt: true if the spike-count register is present
 */
/*
struct dw_i2c {
	struct i2c_regs *regs;
	struct dw_scl_sda_cfg *scl_sda_cfg;
	struct reset_ctl_bulk resets;
	u32 scl_rise_time_ns;
	u32 scl_fall_time_ns;
	u32 sda_hold_time_ns;
	bool has_spk_cnt;
	struct dw_i2c_speed_config config;
};
*/

typedef enum {
	I2C_CLOCK_100K = 0x0,
	I2C_CLOCK_400K,
} i2c_clock_t;

/* High and low times in different speed modes (in ns) */
enum {
	/* SDA Hold Time */
	DEFAULT_SDA_HOLD_TIME = 300,
};

/*
struct i2c_mode_info {
	int speed;
	int min_scl_hightime_ns;
	int min_scl_lowtime_ns;
	int def_rise_time_ns;
	int def_fall_time_ns;
};
*/

#define STF_I2C0	((i2c_regs_t *) JH7110_I2C0_BASE)
#define STF_I2C1	((i2c_regs_t *) JH7110_I2C1_BASE)
#define STF_I2C2	((i2c_regs_t *) JH7110_I2C2_BASE)
#define STF_I2C3	((i2c_regs_t *) JH7110_I2C3_BASE)
#define STF_I2C4	((i2c_regs_t *) JH7110_I2C4_BASE)
#define STF_I2C5	((i2c_regs_t *) JH7110_I2C5_BASE)
#define STF_I2C6	((i2c_regs_t *) JH7110_I2C6_BASE)

/*---------------- Public Function Declare -------------*/
int hal_i2c_master_read(i2c_regs_t *base, const uint16_t dev_addr,
			uint8_t *buf, int len);
int hal_i2c_master_write(i2c_regs_t *base, const uint16_t dev_addr,
			uint8_t *buf, int len);
int hal_i2c_init(i2c_regs_t *base, uint32_t core_clk, enum i2c_speed_mode speed);

#endif /* __HAL_I2C_H__ */
