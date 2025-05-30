/*
* Copyright (c) 2019-2025 StarFive Technology Co., Ltd. ALL rights reserved.
*/

#ifndef __HAL_SDMMC_H__
#define __HAL_SDMMC_H__

#include <stdbool.h>
#include "hal_io.h"
#include "mmc.h"

#define DWMCI_CTRL		0x000
#define	DWMCI_PWREN		0x004
#define DWMCI_CLKDIV		0x008
#define DWMCI_CLKSRC		0x00C
#define DWMCI_CLKENA		0x010
#define DWMCI_TMOUT		0x014
#define DWMCI_CTYPE		0x018
#define DWMCI_BLKSIZ		0x01C
#define DWMCI_BYTCNT		0x020
#define DWMCI_INTMASK		0x024
#define DWMCI_CMDARG		0x028
#define DWMCI_CMD		0x02C
#define DWMCI_RESP0		0x030
#define DWMCI_RESP1		0x034
#define DWMCI_RESP2		0x038
#define DWMCI_RESP3		0x03C
#define DWMCI_MINTSTS		0x040
#define DWMCI_RINTSTS		0x044
#define DWMCI_STATUS		0x048
#define DWMCI_FIFOTH		0x04C
#define DWMCI_CDETECT		0x050
#define DWMCI_WRTPRT		0x054
#define DWMCI_GPIO		0x058
#define DWMCI_TCMCNT		0x05C
#define DWMCI_TBBCNT		0x060
#define DWMCI_DEBNCE		0x064
#define DWMCI_USRID		0x068
#define DWMCI_VERID		0x06C
#define DWMCI_HCON		0x070
#define DWMCI_UHS_REG		0x074
#define DWMCI_BMOD		0x080
#define DWMCI_PLDMND		0x084
#define DWMCI_DBADDR		0x088
#define DWMCI_IDSTS		0x08C
#define DWMCI_IDINTEN		0x090
#define DWMCI_DSCADDR		0x094
#define DWMCI_BUFADDR		0x098
#define DWMCI_UHS_REG_EXT	0x108
#define DWMCI_ENABLE_SHIFT	0x110
#define DWMCI_DATA		0x200

/* Interrupt Mask register */
#define DWMCI_INTMSK_ALL	0xffffffff
#define DWMCI_INT_CD		(1 << 0)
#define DWMCI_INT_RESP_ERR	(1 << 1)
#define DWMCI_INT_CMD_DONE	(1 << 2)
#define DWMCI_INT_DATA_OVER	(1 << 3)
#define DWMCI_INT_TXDR		(1 << 4)
#define DWMCI_INT_RXDR		(1 << 5)
#define DWMCI_INT_RCRC		(1 << 6)
#define DWMCI_INT_DCRC		(1 << 7)
#define DWMCI_INT_RTO		(1 << 8)
#define DWMCI_INT_DRTO		(1 << 9)
#define DWMCI_INT_HTO		(1 << 10)
#define DWMCI_INTMSK_VOLT_SWITCH	(1 << 10) /* overloads bit 10! */
#define DWMCI_INTMSK_FRUN	(1 << 11)
#define DWMCI_INT_HLE		(1 << 12)
#define DWMCI_INT_SBE		(1 << 13)
#define DWMCI_INT_ACD		(1 << 14)
#define DWMCI_INT_EBE		(1 << 15)

/* Raw interrupt Regsiter */
#define DWMCI_DATA_ERR	(DWMCI_INT_EBE | DWMCI_INT_SBE | DWMCI_INT_HLE |\
			DWMCI_INT_DRTO | DWMCI_INT_DCRC)
#define DWMCI_DATA_TOUT	(DWMCI_INT_HTO | DWMCI_INT_DRTO)
/* CTRL register */
#define DWMCI_CTRL_RESET	(1 << 0)
#define DWMCI_CTRL_FIFO_RESET	(1 << 1)
#define DWMCI_CTRL_DMA_RESET	(1 << 2)
#define DWMCI_CTRL_INT_EN	(1 << 4)
#define DWMCI_DMA_EN		(1 << 5)
#define DWMCI_CTRL_SEND_AS_CCSD	(1 << 10)
#define DWMCI_IDMAC_EN		(1 << 25)
#define DWMCI_RESET_ALL		(DWMCI_CTRL_RESET | DWMCI_CTRL_FIFO_RESET |\
				DWMCI_CTRL_DMA_RESET)

/* CMD register */
#define DWMCI_CMD_RESP_EXP	(1 << 6)
#define DWMCI_CMD_RESP_LENGTH	(1 << 7)
#define DWMCI_CMD_CHECK_CRC	(1 << 8)
#define DWMCI_CMD_DATA_EXP	(1 << 9)
#define DWMCI_CMD_RW		(1 << 10)
#define DWMCI_CMD_SEND_STOP	(1 << 12)
#define DWMCI_CMD_ABORT_STOP	(1 << 14)
#define DWMCI_CMD_SEND_INIT	(1 << 15)
#define DWMCI_CMD_PRV_DAT_WAIT	(1 << 13)
#define DWMCI_CMD_UPD_CLK	(1 << 21)
#define DWMCI_CMD_VOLT_SWITCH	(1 << 28)
#define DWMCI_CMD_USE_HOLD_REG	(1 << 29)
#define DWMCI_CMD_START		(1 << 31)

/* CLKENA register */
#define DWMCI_CLKEN_ENABLE	(1 << 0)
#define DWMCI_CLKEN_LOW_PWR	(1 << 16)

/* Card-type registe */
#define DWMCI_CTYPE_1BIT	0
#define DWMCI_CTYPE_4BIT	(1 << 0)
#define DWMCI_CTYPE_8BIT	(1 << 16)

/* Status Register */
#define DWMCI_FIFO_EMPTY	(1 << 2)
#define DWMCI_FIFO_FULL		(1 << 3)
#define DWMCI_BUSY		(1 << 9)
#define DWMCI_FIFO_MASK		0x1fff
#define DWMCI_FIFO_SHIFT	17

/* FIFOTH Register */
#define MSIZE(x)		((x) << 28)
#define RX_WMARK(x)		((x) << 16)
#define TX_WMARK(x)		(x)
#define RX_WMARK_SHIFT		16
#define RX_WMARK_MASK		(0xfff << RX_WMARK_SHIFT)

#define DWMCI_IDMAC_OWN		(1 << 31)
#define DWMCI_IDMAC_CH		(1 << 4)
#define DWMCI_IDMAC_FS		(1 << 3)
#define DWMCI_IDMAC_LD		(1 << 2)

/*  Bus Mode Register */
#define DWMCI_BMOD_IDMAC_RESET	(1 << 0)
#define DWMCI_BMOD_IDMAC_FB	(1 << 1)
#define DWMCI_BMOD_IDMAC_EN	(1 << 7)

/* UHS register */
#define DWMCI_DDR_MODE	(1 << 16)

/* Internal IDMAC interrupt defines */
#define DWMCI_IDINTEN_RI		BIT(1)
#define DWMCI_IDINTEN_TI		BIT(0)

#define DWMCI_IDINTEN_MASK	(DWMCI_IDINTEN_TI | \
				 DWMCI_IDINTEN_RI)

/* quirks */
#define DWMCI_QUIRK_DISABLE_SMU		(1 << 0)

//#define SDMMC_DEBUG

#if defined(SDMMC_DEBUG)
	#define SD_LOG(fmt, ...)  printf(fmt, ##__VA_ARGS__)
#else
	#define SD_LOG(...)	do {} while(0)
#endif

static inline uint32_t ror32(uint32_t word, unsigned int shift)
{
	return (word >> (shift & 31)) | (word << ((-shift) & 31));
}

typedef enum {
	TIMING_CTRL_NONE = 0,
	TIMING_CTRL_SD = 1,
	TIMING_CTRL_EMMC = 2
} timing_ctrl_id_t;

struct dwmci_host {
	void *ioaddr;
	const char *name;
	//struct mmc *mmc;

	/* use fifo mode to read and write data */
	bool fifo_mode;
	int fifo_depth;
	uint32_t fifoth_val;

	uint32_t clock;
	uint32_t bus_hz;	//Bus speed in Hz
	uint32_t timing;
	int timing_ctrl_id;

	uint8_t buswidth;
	uint8_t ddr_mode;

	struct mmc_config mmc_cfg;
	int irq_num;
	void *priv;
};

struct dwmci_idmac {
	uint32_t flags;
	uint32_t cnt;
	uint32_t addr;
	uint32_t next_addr;
} __aligned(ARCH_DMA_MINALIGN);

struct hs_timing {
	uint32_t drv_phase;
	uint32_t smpl_dly;
	uint32_t smpl_phase_max;
	uint32_t smpl_phase_min;
};

static inline void dwmci_writel(struct dwmci_host *host, int reg, uint32_t val)
{
	sys_writel(val, host->ioaddr + reg);
}

static inline uint32_t dwmci_readl(struct dwmci_host *host, int reg)
{
	return sys_readl(host->ioaddr + reg);
}

int hal_dwmci_init(struct dwmci_host *host);
int hal_dwmci_card_busy(struct dwmci_host *host);
int hal_dwmci_send_cmd(struct dwmci_host *host, struct mmc_cmd *cmd,
			struct mmc_data *data);
void hal_dwmci_set_ios(struct dwmci_host *host);
int hal_dwmci_execute_tuning(struct dwmci_host *host, uint32_t opcode);
void hal_dwmci_power_onoff(struct dwmci_host *host, int enable);

#endif /* __HAL_SDMMC_H__ */
