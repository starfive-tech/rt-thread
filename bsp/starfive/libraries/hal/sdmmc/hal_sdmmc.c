/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-05-20         Walker Chen	first version
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include <riscv_io.h>

#include "hal_soc.h"
#include "hal_errno.h"
#include "board.h"
#include "hal_sdmmc.h"

/* Common flag combinations */
#define DW_MCI_DATA_ERROR_FLAGS	(DWMCI_INT_DRTO | DWMCI_INT_DCRC | \
				 DWMCI_INT_HTO | DWMCI_INT_SBE  | \
				 DWMCI_INT_EBE | DWMCI_INT_HLE)
#define DW_MCI_CMD_ERROR_FLAGS	(DWMCI_INT_RTO | DWMCI_INT_RCRC | \
				 DWMCI_INT_RESP_ERR | DWMCI_INT_HLE)
#define DW_MCI_ERROR_FLAGS	(DW_MCI_DATA_ERROR_FLAGS | \
				 DW_MCI_CMD_ERROR_FLAGS)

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
	return -ETIMEOUT;
}

static int dwmci_wait_reset(struct dwmci_host *host, uint32_t value)
{
	unsigned long timeout = 1000;
	uint32_t ctrl;

	dwmci_writel(host, DWMCI_CTRL, value);

	while (timeout--) {
		ctrl = dwmci_readl(host, DWMCI_CTRL);
		if (!(ctrl & DWMCI_RESET_ALL))
			return 1;
	}
	return 0;
}

int hal_dwmci_card_busy(struct dwmci_host *host)
{
	uint32_t status;

	/*
	 * Check the busy bit which is low when DAT[3:0]
	 * (the data lines) are 0000
	 */
	status = dwmci_readl(host, DWMCI_STATUS);

	return (status & DWMCI_BUSY);
}

static int dwmci_setup_bus(struct dwmci_host *host, uint32_t freq)
{
	uint32_t div, status;
	int timeout = 0x10000;
	unsigned long sclk;

	if ((freq == host->clock) || (freq == 0))
		return 0;

	if (host->bus_hz)
		sclk = host->bus_hz;
	else {
		printf("%s: Didn't get source clock value.\r\n", __func__);
		return -1;
	}

	SD_LOG("dwmci_setup_bus sclk:%d freq:%d\n", sclk,freq);
	if (sclk == freq)
		div = 0;	/* bypass mode */
	else
		div = DIV_ROUND_UP(sclk, 2 * freq);

	SD_LOG("dwmci_setup_bus: div = %d\n", div);
	dwmci_writel(host, DWMCI_CLKENA, 0);
	dwmci_writel(host, DWMCI_CLKSRC, 0);

	dwmci_writel(host, DWMCI_CLKDIV, div);
	dwmci_writel(host, DWMCI_CMD, DWMCI_CMD_PRV_DAT_WAIT |
			DWMCI_CMD_UPD_CLK | DWMCI_CMD_START);

	do {
		status = dwmci_readl(host, DWMCI_CMD);
		if (timeout-- < 0) {
			printf("%s: Timeout!\n", __func__);
			return -1;
		}
	} while (status & DWMCI_CMD_START);

	dwmci_writel(host, DWMCI_CLKENA, DWMCI_CLKEN_ENABLE |
			DWMCI_CLKEN_LOW_PWR);

	dwmci_writel(host, DWMCI_CMD, DWMCI_CMD_PRV_DAT_WAIT |
			DWMCI_CMD_UPD_CLK | DWMCI_CMD_START);

	timeout = 10000;
	do {
		status = dwmci_readl(host, DWMCI_CMD);
		if (timeout-- < 0) {
			printf("%s: Timeout!\r\n", __func__);
			return -1;
		}
	} while (status & DWMCI_CMD_START);

	host->clock = freq;

	return 0;
}

static int addr_aligned(struct bounce_buffer *state)
{
	const unsigned long align_mask = ARCH_DMA_MINALIGN - 1;

	/* Check if start is aligned */
	if ((unsigned long)state->user_buffer & align_mask) {
		printf("Unaligned buffer address %p\n", state->user_buffer);
		return 0;
	}

	/* Check if length is aligned */
	if (state->len != state->len_aligned) {
		printf("Unaligned buffer length %zu\n", state->len);
		return 0;
	}

	/* Aligned */
	return 1;
}


/**
 * bounce_buffer_start() -- Start the bounce buffer session with external align check function
 * state:	stores state passed between bounce_buffer_{start,stop}
 * data:	pointer to buffer to be aligned
 * len:		length of the buffer
 * flags:	flags describing the transaction, see above.
 * alignment:	alignment of the newly allocated bounce buffer
 * addr_is_aligned: function for checking the alignment instead of the default one
 */
int bounce_buffer_start_extalign(struct bounce_buffer *state, void *data,
				 uint32_t len, unsigned int flags,
				 uint32_t alignment,
				 int (*addr_is_aligned)(struct bounce_buffer *state))
{
	state->user_buffer = data;
	state->bounce_buffer = data;
	state->len = len;
	state->len_aligned = roundup(len, alignment);
	state->flags = flags;

	if (!addr_is_aligned(state)) {
		state->bounce_buffer = memalign(alignment,
						state->len_aligned);
		if (!state->bounce_buffer)
			return -ENOMEM;

		if (state->flags & GEN_BB_READ)
			memcpy(state->bounce_buffer, state->user_buffer,
				state->len);
	}

	/*
	 * Flush data to RAM so DMA reads can pick it up,
	 * and any CPU writebacks don't race with DMA writes
	 */
/*
	flush_dcache_range((unsigned long)state->bounce_buffer,
				(unsigned long)(state->bounce_buffer) +
					state->len_aligned);
*/
	return 0;
}

/**
 * bounce_buffer_start() -- Start the bounce buffer session
 * state:	stores state passed between bounce_buffer_{start,stop}
 * data:	pointer to buffer to be aligned
 * len:		length of the buffer
 * flags:	flags describing the transaction, see above.
 */
static int bounce_buffer_start(struct bounce_buffer *state, void *data,
			unsigned int len, unsigned int flags)
{
	return bounce_buffer_start_extalign(state, data, len, flags,
					    ARCH_DMA_MINALIGN,
					    addr_aligned);
}

int bounce_buffer_stop(struct bounce_buffer *state)
{
	if (state->bounce_buffer == state->user_buffer)
		return 0;

	if (state->flags & GEN_BB_WRITE)
		memcpy(state->user_buffer, state->bounce_buffer, state->len);

	free(state->bounce_buffer);

	return 0;
}

static int dwmci_set_transfer_mode(struct dwmci_host *host,
		struct mmc_data *data)
{
	unsigned long mode;

	mode = DWMCI_CMD_DATA_EXP;
	if (data->flags & DATA_DIR_WRITE)
		mode |= DWMCI_CMD_RW;

	return mode;
}

static void dwmci_set_idma_desc(struct dwmci_idmac *idmac,
				uint32_t desc0, uint32_t desc1, uint32_t desc2)
{
	struct dwmci_idmac *desc = idmac;

	desc->flags = desc0;
	desc->cnt = desc1;
	desc->addr = desc2;
	desc->next_addr = (unsigned long)desc + sizeof(struct dwmci_idmac);
}

enum { PAGE_SIZE = 4096, };

static void dwmci_prepare_data(struct dwmci_host *host,
			       struct mmc_data *data,
			       struct dwmci_idmac *cur_idmac,
			       void *bounce_buffer)
{
	unsigned long ctrl;
	unsigned int i = 0, flags, cnt, blk_cnt;
	unsigned long data_start, data_end;

	blk_cnt = data->blocks;

	dwmci_wait_reset(host, DWMCI_CTRL_FIFO_RESET);

	/* Clear IDMAC interrupt */
	dwmci_writel(host, DWMCI_IDSTS, 0xFFFFFFFF);

	data_start = (unsigned long)cur_idmac;
	dwmci_writel(host, DWMCI_DBADDR, (unsigned long)cur_idmac);

	do {
		flags = DWMCI_IDMAC_OWN | DWMCI_IDMAC_CH ;
		flags |= (i == 0) ? DWMCI_IDMAC_FS : 0;
		if (blk_cnt <= 8) {
			flags |= DWMCI_IDMAC_LD;
			cnt = data->blocksize * blk_cnt;
		} else
			cnt = data->blocksize * 8;

		dwmci_set_idma_desc(cur_idmac, flags, cnt,
				    (unsigned long)bounce_buffer + (i * PAGE_SIZE));

		cur_idmac++;
		if (blk_cnt <= 8)
			break;
		blk_cnt -= 8;
		i++;
	} while(1);

	data_end = (unsigned long)cur_idmac;
	//flush_dcache_range(data_start, roundup(data_end, ARCH_DMA_MINALIGN));

	ctrl = dwmci_readl(host, DWMCI_CTRL);
	ctrl |= DWMCI_IDMAC_EN | DWMCI_DMA_EN;
	dwmci_writel(host, DWMCI_CTRL, ctrl);

	ctrl = dwmci_readl(host, DWMCI_BMOD);
	ctrl |= DWMCI_BMOD_IDMAC_FB | DWMCI_BMOD_IDMAC_EN;
	dwmci_writel(host, DWMCI_BMOD, ctrl);

	dwmci_writel(host, DWMCI_BLKSIZ, data->blocksize);
	dwmci_writel(host, DWMCI_BYTCNT, data->blocksize * data->blocks);
}

static int dwmci_fifo_ready(struct dwmci_host *host, uint32_t bit, uint32_t *len)
{
	uint32_t timeout = 20000;

	*len = dwmci_readl(host, DWMCI_STATUS);
	while (--timeout && (*len & bit)) {
		sys_udelay(200);
		*len = dwmci_readl(host, DWMCI_STATUS);
	}

	if (!timeout) {
		printf("%s: FIFO underflow timeout\n", __func__);
		return -ETIMEOUT;
	}

	return 0;
}

static unsigned int dwmci_get_timeout(struct dwmci_host *host, const unsigned int size)
{
	unsigned int timeout;

	timeout = size * 8;	/* counting in bits */
	timeout *= 10;		/* wait 10 times as long */
	timeout /= host->clock;
	timeout /= host->buswidth;
	timeout /= host->ddr_mode ? 2 : 1;
	timeout *= 1000;	/* counting in msec */
	timeout = (timeout < 1000) ? 1000 : timeout;

	return timeout;
}

static int dwmci_data_transfer(struct dwmci_host *host, struct mmc_data *data)
{
	int ret = 0;
	uint32_t timeout, mask, size, i, len = 0;
	uint32_t *buf = NULL;
	unsigned long start, end;
	uint32_t fifo_depth = (((host->fifoth_val & RX_WMARK_MASK) >>
			    RX_WMARK_SHIFT) + 1) * 2;

	size = data->blocksize * data->blocks;
	if (data->flags == DATA_DIR_READ)
		buf = (unsigned int *)data->dest;
	else
		buf = (unsigned int *)data->src;

	timeout = dwmci_get_timeout(host, size);

	size /= 4;

	start = sys_cur_time_ms();
	for (;;) {
		mask = dwmci_readl(host, DWMCI_RINTSTS);
		/* Error during data transfer. */
		if (mask & (DWMCI_DATA_ERR | DWMCI_DATA_TOUT)) {
			printf("%s: DATA ERROR!\n", __func__);
			ret = -EINVAL;
			break;
		}

		if (host->fifo_mode && size) {
			len = 0;
			if (data->flags == DATA_DIR_READ &&
			    (mask & (DWMCI_INT_RXDR | DWMCI_INT_DATA_OVER))) {
				dwmci_writel(host, DWMCI_RINTSTS,
					     DWMCI_INT_RXDR | DWMCI_INT_DATA_OVER);
				while (size) {
					ret = dwmci_fifo_ready(host,
							DWMCI_FIFO_EMPTY,
							&len);
					if (ret < 0)
						break;

					len = (len >> DWMCI_FIFO_SHIFT) &
						    DWMCI_FIFO_MASK;
					len = min(size, len);
					for (i = 0; i < len; i++)
						*buf++ =
						dwmci_readl(host, DWMCI_DATA);
					size = size > len ? (size - len) : 0;
				}
			} else if (data->flags == DATA_DIR_WRITE &&
				   (mask & DWMCI_INT_TXDR)) {
				while (size) {
					ret = dwmci_fifo_ready(host,
							DWMCI_FIFO_FULL,
							&len);
					if (ret < 0)
						break;

					len = fifo_depth - ((len >>
						   DWMCI_FIFO_SHIFT) &
						   DWMCI_FIFO_MASK);
					len = min(size, len);
					for (i = 0; i < len; i++)
						dwmci_writel(host, DWMCI_DATA,
							     *buf++);
					size = size > len ? (size - len) : 0;
				}
				dwmci_writel(host, DWMCI_RINTSTS,
					     DWMCI_INT_TXDR);
			}
		}

		/* Data arrived correctly. */
		if (mask & DWMCI_INT_DATA_OVER) {
			ret = 0;
			data->err = 0;
			break;
		}

		/* Check for timeout. */
		end = sys_cur_time_ms();
		if ((end - start) > timeout) {
			printf("%s: Timeout waiting for data!\n", __func__);
			data->err = -ETIMEOUT;
			ret = -ETIMEOUT;
			break;
		}
	}

	dwmci_writel(host, DWMCI_RINTSTS, mask);

	return ret;
}


int hal_dwmci_send_cmd(struct dwmci_host *host, struct mmc_cmd *cmd,
			  struct mmc_data *data)
{
	ALLOC_CACHE_ALIGN_BUFFER(struct dwmci_idmac, cur_idmac,
				 data ? DIV_ROUND_UP(data->blocks, 8) : 0);

	int ret = 0, flags = 0, i;
	uint32_t retry = 1000000;
	uint32_t mask, ctrl;
	struct bounce_buffer bbstate;

	dwmci_writel(host, DWMCI_RINTSTS, DWMCI_INTMSK_ALL);

	if (data) {
		if (host->fifo_mode) {
			dwmci_writel(host, DWMCI_BLKSIZ, data->blocksize);
			dwmci_writel(host, DWMCI_BYTCNT,
				     data->blocksize * data->blocks);

			if (!dwmci_wait_reset(host, DWMCI_CTRL_FIFO_RESET)) {
				printf("%s: Ctrl FIFO reset failed!!\n", __func__);
				return -ETIMEOUT;
        		}
		} else {
			if (data->flags == DATA_DIR_READ) {
				ret = bounce_buffer_start(&bbstate,
						(void*)data->dest,
						data->blocksize *
						data->blocks, GEN_BB_WRITE);
			} else {
				ret = bounce_buffer_start(&bbstate,
						(void*)data->src,
						data->blocksize *
						data->blocks, GEN_BB_READ);
			}

			if (ret) {
				printf("No memory for newly allocated bounce buffer\n");
				return ret;
			}

			dwmci_prepare_data(host, data, cur_idmac,
					   bbstate.bounce_buffer);
		}
	}

	dwmci_writel(host, DWMCI_CMDARG, cmd->cmdarg);

	if (data)
		flags = dwmci_set_transfer_mode(host, data);

	//if ((cmd->resp_type & MMC_RSP_136) && (cmd->resp_type & MMC_RSP_BUSY))
	//	return -1;

	if (cmd->cmdidx == MMC_CMD_STOP_TRANSMISSION)
		flags |= DWMCI_CMD_ABORT_STOP;
	else
		flags |= DWMCI_CMD_PRV_DAT_WAIT;
	if (cmd->cmdidx == SD_SWITCH_VOLTAGE)
		flags |= DWMCI_CMD_VOLT_SWITCH; /* Special bit makes CMD11 not die */

	if (RESP_TYPE(cmd) != MMC_RSP_NONE) {
		flags |= DWMCI_CMD_RESP_EXP;
		if (RESP_TYPE(cmd) == RESP_R2)
			flags |= DWMCI_CMD_RESP_LENGTH;
	}

	if ((RESP_TYPE(cmd) != RESP_R3) && (RESP_TYPE(cmd) != RESP_R4))
		flags |= DWMCI_CMD_CHECK_CRC;

	flags |= (cmd->cmdidx | DWMCI_CMD_START | DWMCI_CMD_USE_HOLD_REG);

	dwmci_writel(host, DWMCI_CMD, flags);


	for (i = 0; i < retry; i++) {
		mask = dwmci_readl(host, DWMCI_RINTSTS);
		if (mask & DWMCI_INT_CMD_DONE) {
			if (!data)
				dwmci_writel(host, DWMCI_RINTSTS, mask);
			break;
		} else if (cmd->cmdidx == SD_SWITCH_VOLTAGE) {
			if (mask & DWMCI_INTMSK_VOLT_SWITCH) {
				if (!data)
					dwmci_writel(host, DWMCI_RINTSTS,
						     DWMCI_INTMSK_VOLT_SWITCH);
				break;
			}
		}
	}

	if (i == retry) {
		printf("%s: Timeout.\n", __func__);
		cmd->err = -ETIMEOUT;
		return -ETIMEOUT;
	}

	if (mask & DWMCI_INT_RTO) {
		/*
		 * Timeout here is not necessarily fatal. (e)MMC cards
		 * will splat here when they receive CMD55 as they do
		 * not support this command and that is exactly the way
		 * to tell them apart from SD cards. Thus, this output
		 * below shall be debug(). eMMC cards also do not favor
		 * CMD8, please keep that in mind.
		 */
		printf("Send CMD%d Response Timeout. resp0=0x%x\n", cmd->cmdidx,
			dwmci_readl(host, DWMCI_RESP0));
		cmd->err = -ETIMEOUT;
		return -ETIMEOUT;
	} else if (mask & DWMCI_INT_RESP_ERR) {
		printf("%s: Response Error.\n", __func__);
		cmd->err = -EIO;
		return -EIO;
	} else if ((flags & DWMCI_CMD_CHECK_CRC) && (mask & DWMCI_INT_RCRC)) {
		printf("%s: Response CRC Error.\n", __func__);
		cmd->err = -EIO;
		return -EIO;
	}

/*
	SD_LOG("sd response: 0x%08x, 0x%08x, 0x%08x, 0x%08x\n",
			dwmci_readl(host, DWMCI_RESP0),
			dwmci_readl(host, DWMCI_RESP1),
			dwmci_readl(host, DWMCI_RESP2),
			dwmci_readl(host, DWMCI_RESP3));
*/

	if (cmd->resp_type & RESP_MASK) {
		if (RESP_TYPE(cmd) == RESP_R2) {
			cmd->response[0] = dwmci_readl(host, DWMCI_RESP3);
			cmd->response[1] = dwmci_readl(host, DWMCI_RESP2);
			cmd->response[2] = dwmci_readl(host, DWMCI_RESP1);
			cmd->response[3] = dwmci_readl(host, DWMCI_RESP0);
		} else {
			cmd->response[0] = dwmci_readl(host, DWMCI_RESP0);
			cmd->response[1] = 0;
			cmd->response[2] = 0;
			cmd->response[3] = 0;
		}
	}

	if (data) {
		sys_udelay(100);
		ret = dwmci_data_transfer(host, data);

		/* only dma mode need it */
		if (!host->fifo_mode) {
			if (data->flags == DATA_DIR_READ)
				mask = DWMCI_IDINTEN_RI;
			else
				mask = DWMCI_IDINTEN_TI;
			ret = wait_for_bit_le32(host->ioaddr + DWMCI_IDSTS,
						mask, true, 1000, false);
			if (ret)
				printf("%s: DWMCI_IDINTEN mask 0x%x timeout.\n",
				      __func__, mask);
			/* clear interrupts */
			dwmci_writel(host, DWMCI_IDSTS, DWMCI_IDINTEN_MASK);

			ctrl = dwmci_readl(host, DWMCI_CTRL);
			ctrl &= ~(DWMCI_DMA_EN);
			dwmci_writel(host, DWMCI_CTRL, ctrl);
			bounce_buffer_stop(&bbstate);
		}
	}

	sys_udelay(100);

	return ret;
}

void hal_dwmci_set_ios(struct dwmci_host *host)
{
	uint32_t ctype, regs;

	SD_LOG("Buswidth = %d, clock: %d\r\n", host->buswidth, host->clock);

	dwmci_setup_bus(host, host->clock);

	switch (host->buswidth) {
	case 8:
		ctype = DWMCI_CTYPE_8BIT;
		break;
	case 4:
		ctype = DWMCI_CTYPE_4BIT;
		break;
	default:
		/*set default 1 bit mode*/
		ctype = DWMCI_CTYPE_1BIT;
		break;
	}

	dwmci_writel(host, DWMCI_CTYPE, ctype);

	regs = dwmci_readl(host, DWMCI_UHS_REG);
	if (host->ddr_mode)
		regs |= DWMCI_DDR_MODE;
	else
		regs &= ~DWMCI_DDR_MODE;

	dwmci_writel(host, DWMCI_UHS_REG, regs);
}

void hal_dwmci_power_onoff(struct dwmci_host *host, int enable)
{
	/* 
	 * 0: host stops supplying SDCLK signal,
	 * 1: host start supplying SDCLK signal
	 */
	dwmci_writel(host, DWMCI_CLKENA, enable);
}

int hal_dwmci_init(struct dwmci_host *host)
{
	uint32_t ctrl;

	dwmci_writel(host, DWMCI_PWREN, 1);

	if (!dwmci_wait_reset(host, DWMCI_RESET_ALL)) {
		printf("%s: Fail-reset!!\n", __func__);
		return -ETIMEOUT;
	}

	/* Enumerate at 400KHz */
	dwmci_setup_bus(host, host->mmc_cfg.f_min);

	dwmci_writel(host, DWMCI_RINTSTS, 0xFFFFFFFF);

	/*
         * Enable interrupts for command done, data over, data empty,
         * receive ready and error such as transmit, receive timeout, crc error
         */
	dwmci_writel(host, DWMCI_INTMASK, DWMCI_INT_CMD_DONE | DWMCI_INT_DATA_OVER |
					  DWMCI_INT_TXDR | DWMCI_INT_RXDR |
					  DW_MCI_ERROR_FLAGS); //walker
	dwmci_writel(host, DWMCI_TMOUT, 0xFFFFFFFF);
	dwmci_writel(host, DWMCI_IDINTEN, 0);
	dwmci_writel(host, DWMCI_BMOD, 1);

	/* Enable mci interrupt */
	ctrl = dwmci_readl(host, DWMCI_CTRL) | DWMCI_CTRL_INT_EN;
	dwmci_writel(host, DWMCI_CTRL, ctrl);

	if (!host->fifoth_val) {
		uint32_t fifo_size;

		fifo_size = dwmci_readl(host, DWMCI_FIFOTH);
		fifo_size = ((fifo_size & RX_WMARK_MASK) >> RX_WMARK_SHIFT) + 1;
		host->fifoth_val = MSIZE(0x2) | RX_WMARK(fifo_size / 2 - 1) |
				TX_WMARK(fifo_size / 2);
	}
	dwmci_writel(host, DWMCI_FIFOTH, host->fifoth_val);

	dwmci_writel(host, DWMCI_CLKENA, 0);
	dwmci_writel(host, DWMCI_CLKSRC, 0);

	if (!host->fifo_mode)
		dwmci_writel(host, DWMCI_IDINTEN, DWMCI_IDINTEN_MASK);

	return 0;
}

#define TIMING_MODE	3
#define TIMING_CFG_NUM	10
#define NUM_PHASES	40
#define GENCLK_DIV	7
#define GPIO_CLK_ENABLE                   BIT(16)
#define GPIO_CLK_DIV_MASK                 GENMASK(11, 8)
#define GPIO_USE_SAMPLE_DLY_MASK          GENMASK(13, 13)
#define UHS_REG_EXT_SAMPLE_PHASE_MASK     GENMASK(20, 16)
#define UHS_REG_EXT_SAMPLE_DRVPHASE_MASK  GENMASK(25, 21)
#define UHS_REG_EXT_SAMPLE_DLY_MASK       GENMASK(30, 26)

#define ENABLE_SHIFT_MIN_SMPL (4)
#define ENABLE_SHIFT_MAX_SMPL (12)
#define USE_DLY_MIN_SMPL (11)
#define USE_DLY_MAX_SMPL (14)

static struct hs_timing hs_timing_cfg[TIMING_MODE][TIMING_CFG_NUM] = {
	{ /* reserved */ },
	{ /* SD */
		{7, 0, 15, 15,},  /* 0: LEGACY 400k */
		{6, 0,  4,  4,},  /* 1: MMC_HS */
		{6, 0,  3,  3,},  /* 2: SD_HS */
		{6, 0, 15, 15,},  /* 3: SDR12 */
		{6, 0,  2,  2,},  /* 4: SDR25 */
		{4, 0, 11,  0,},  /* 5: SDR50 */
		{6, 4, 15,  0,},  /* 6: SDR104 */
		{0},              /* 7: DDR50 */
		{0},              /* 8: DDR52 */
		{0},              /* 9: HS200 */
	},
	{ /* EMMC */
		{7, 0, 15, 15,},  /* 0: LEGACY 400k */
		{0},              /* 1: MMC_HS */
		{6, 0, 15, 15,},  /* 2: SD_HS */
		{6, 0, 15, 15,},  /* 3: SDR12 */
		{6, 0,  0,  0,},  /* 4: SDR25 */
		{4, 0, 12,  0,},  /* 5: SDR50 */
		{5, 4, 15,  0,},  /* 6: SDR104 */
		{0},              /* 7: DDR50 */
		{0},              /* 8: DDR52 */
		{0},              /* 9: HS200 */
	}
};

static void dwmci_hs_set_timing(struct dwmci_host *host, int timing,
				     int smpl_phase)
{
	uint32_t drv_phase;
	uint32_t smpl_dly;
	uint32_t use_smpl_dly = 0;
	uint32_t enable_shift = 0;
	uint32_t reg_value;
	int ctrl_id;

	ctrl_id = host->timing_ctrl_id;

	drv_phase = hs_timing_cfg[ctrl_id][timing].drv_phase;
	smpl_dly   = hs_timing_cfg[ctrl_id][timing].smpl_dly;
	if (smpl_phase == -1)
		smpl_phase = (hs_timing_cfg[ctrl_id][timing].smpl_phase_max +
			     hs_timing_cfg[ctrl_id][timing].smpl_phase_min) / 2;

	switch (timing) {
	case MMC_TIMING_UHS_SDR104:
		if (smpl_phase >= USE_DLY_MIN_SMPL &&
				smpl_phase <= USE_DLY_MAX_SMPL)
			use_smpl_dly = 1;
		//fallthrough;
	case MMC_TIMING_UHS_SDR50:
		if (smpl_phase >= ENABLE_SHIFT_MIN_SMPL &&
				smpl_phase <= ENABLE_SHIFT_MAX_SMPL)
			enable_shift = 1;
		break;
	}

	dwmci_writel(host, DWMCI_GPIO, 0x0);
	sys_udelay(10);

	reg_value = FIELD_PREP(UHS_REG_EXT_SAMPLE_PHASE_MASK, smpl_phase) |
		    FIELD_PREP(UHS_REG_EXT_SAMPLE_DLY_MASK, smpl_dly) |
		    FIELD_PREP(UHS_REG_EXT_SAMPLE_DRVPHASE_MASK, drv_phase);
	dwmci_writel(host, DWMCI_UHS_REG_EXT, reg_value);

	dwmci_writel(host, DWMCI_ENABLE_SHIFT, enable_shift);

	reg_value = FIELD_PREP(GPIO_CLK_DIV_MASK, GENCLK_DIV) |
			     FIELD_PREP(GPIO_USE_SAMPLE_DLY_MASK, use_smpl_dly);
	dwmci_writel(host, DWMCI_GPIO, (unsigned int)reg_value | GPIO_CLK_ENABLE);

	/* We should delay 1ms wait for timing setting finished. */
	sys_mdelay(1);
}

static int dwmci_get_best_clksmpl(unsigned int sample_flag)
{
	int i;
	int interval;
	unsigned int v;
	unsigned int len;
	unsigned int range_start = 0;
	unsigned int range_length = 0;
	unsigned int middle_range = 0;

	if (!sample_flag)
		return -EIO;

	if (~sample_flag == 0)
		return 0;

	i = ffs(sample_flag) - 1;

	/*
	* A clock cycle is divided into 32 phases,
	* each of which is represented by a bit,
	* finding the optimal phase.
	*/
	while (i < 32) {
		v = ror32(sample_flag, i);
		len = ffs(~v) - 1;

		if (len > range_length) {
			range_length = len;
			range_start = i;
		}

		interval = ffs(v >> len) - 1;
		if (interval < 0)
			break;

		i += len + interval;
	}

	middle_range = range_start + range_length / 2;
	if (middle_range >= 32)
		middle_range %= 32;

	return middle_range;
}

static const uint8_t tuning_blk_pattern_4bit[] = {
	0xff, 0x0f, 0xff, 0x00, 0xff, 0xcc, 0xc3, 0xcc,
	0xc3, 0x3c, 0xcc, 0xff, 0xfe, 0xff, 0xfe, 0xef,
	0xff, 0xdf, 0xff, 0xdd, 0xff, 0xfb, 0xff, 0xfb,
	0xbf, 0xff, 0x7f, 0xff, 0x77, 0xf7, 0xbd, 0xef,
	0xff, 0xf0, 0xff, 0xf0, 0x0f, 0xfc, 0xcc, 0x3c,
	0xcc, 0x33, 0xcc, 0xcf, 0xff, 0xef, 0xff, 0xee,
	0xff, 0xfd, 0xff, 0xfd, 0xdf, 0xff, 0xbf, 0xff,
	0xbb, 0xff, 0xf7, 0xff, 0xf7, 0x7f, 0x7b, 0xde,
};

static const uint8_t tuning_blk_pattern_8bit[] = {
	0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00, 0x00,
	0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc, 0xcc,
	0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff, 0xff,
	0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee, 0xff,
	0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd, 0xdd,
	0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff, 0xbb,
	0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff, 0xff,
	0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee, 0xff,
	0xff, 0xff, 0xff, 0x00, 0xff, 0xff, 0xff, 0x00,
	0x00, 0xff, 0xff, 0xcc, 0xcc, 0xcc, 0x33, 0xcc,
	0xcc, 0xcc, 0x33, 0x33, 0xcc, 0xcc, 0xcc, 0xff,
	0xff, 0xff, 0xee, 0xff, 0xff, 0xff, 0xee, 0xee,
	0xff, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xdd,
	0xdd, 0xff, 0xff, 0xff, 0xbb, 0xff, 0xff, 0xff,
	0xbb, 0xbb, 0xff, 0xff, 0xff, 0x77, 0xff, 0xff,
	0xff, 0x77, 0x77, 0xff, 0x77, 0xbb, 0xdd, 0xee,
};

static int mmc_send_tuning(struct dwmci_host *host, uint32_t opcode, int *cmd_error)
{
	struct mmc_cmd cmd = {};
	struct mmc_data data = {};
	const uint8_t *tuning_block_pattern;
	int size, err = 0;
	uint8_t *data_buf;

	/* need fix MMC_BUS_WIDTH_8  */
	if (host->buswidth == MMC_BUS_WIDTH_8) {
		tuning_block_pattern = tuning_blk_pattern_8bit;
		size = sizeof(tuning_blk_pattern_8bit);
	} else if (host->buswidth == MMC_BUS_WIDTH_4) {
		tuning_block_pattern = tuning_blk_pattern_4bit;
		size = sizeof(tuning_blk_pattern_4bit);
	} else
		return -EINVAL;

	data_buf = (uint8_t *)malloc(size);
	if (!data_buf)
		return -ENOMEM;

	cmd.cmdidx = opcode;
	cmd.resp_type = MMC_RSP_R1 | MMC_CMD_ADTC;

	data.blocksize = size;
	data.blocks = 1;
	data.flags = DATA_DIR_READ;
	data.dest = data_buf;

	/*
	 * According to the tuning specs, Tuning process
	 * is normally shorter 40 executions of CMD19,
	 * and timeout value should be shorter than 150 ms
	 */
	hal_dwmci_send_cmd(host, &cmd, &data);

	if (cmd_error)
		*cmd_error = cmd.err;

	if (cmd.err) {
		err = cmd.err;
		goto out;
	}

	if (data.err) {
		err = data.err;
		goto out;
	}

	if (memcmp(data_buf, tuning_block_pattern, size))
		err = -EIO;

out:
	free(data_buf);
	return err;
}

int hal_dwmci_execute_tuning(struct dwmci_host *host, uint32_t opcode)
{
	int i = 0;
	int smpl_phase = 0;
	uint32_t tuning_sample_flag = 0;
	int best_clksmpl = 0;

	for (i = 0; i < NUM_PHASES; ++i, ++smpl_phase) {
		smpl_phase %= 32;

		dwmci_writel(host, DWMCI_TMOUT, ~0);
		dwmci_hs_set_timing(host, host->timing, smpl_phase);

		if (!mmc_send_tuning(host, opcode, NULL))
			tuning_sample_flag |= (1 << smpl_phase);
		else
			tuning_sample_flag &= ~(1 << smpl_phase);
	}

	best_clksmpl = dwmci_get_best_clksmpl(tuning_sample_flag);
	if (best_clksmpl < 0) {
		printf("All phases bad!\n");
		return -EIO;
	}

	dwmci_hs_set_timing(host, host->timing, best_clksmpl);

	SD_LOG("tuning ok best_clksmpl %u tuning_sample_flag %x\n",
		best_clksmpl, tuning_sample_flag);
	return 0;
}
