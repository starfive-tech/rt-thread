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
#include <rtdbg.h>
#include "board.h"
#include "drv_sdmmc.h"

void *mmc_priv(struct rt_mmcsd_host *mmc)
{
	return (void *)mmc->private_data;
}

static void sdmmc_request(struct rt_mmcsd_host *mmc, struct rt_mmcsd_req *req)
{
	struct rt_mmcsd_cmd *cmd;
	struct rt_mmcsd_data *data;
	struct mmc_cmd hal_cmd;
	struct mmc_data hal_data = {0};
	struct mmc_data *pdata = RT_NULL;
	struct dwmci_host *host = mmc_priv(mmc);
	unsigned long timeout = rt_tick_get() + 1000;
	rt_uint32_t is_busy = 0;
	uint8_t *ptr;

	/* Card may still be sending BUSY after a previous operation,
	 * typically some kind of write.  If so, we can't proceed yet.
	 */
	LOG_D("Sending CMD%d", req->cmd->cmd_code);
	LOG_D("\t\tARG\t\t\t 0x%08x", req->cmd->arg);

	while (rt_tick_get() < timeout) {
		is_busy = hal_dwmci_card_busy(host);
		if (!is_busy)
			break;
	}

	if (is_busy) {
		LOG_E("sd card is still BUSY? bad ... \n");
		req->cmd->err = -RT_ETIMEOUT;
		return;
	}

	/* Need to convert to mmc_cmd structure of hal */
	cmd = req->cmd;
	hal_cmd.cmdidx = cmd->cmd_code;
	hal_cmd.cmdarg = cmd->arg;
	hal_cmd.resp_type = cmd->flags;

	/* Need to convert to mmc_data structure of hal */
	if (req->data != RT_NULL) {
		data = req->data;
		hal_data.dest = (char *)data->buf;
		hal_data.src = (const char *)data->buf;
		hal_data.blocks = data->blks;
		hal_data.blocksize = data->blksize;
		hal_data.flags = data->flags;
		LOG_D("data->flags: 0x%x", data->flags); //READ or WRITE
		pdata = &hal_data;
	}

	rt_memset(hal_cmd.response, 0, sizeof(hal_cmd.response));
	hal_cmd.err = 0;
	hal_dwmci_send_cmd(host, &hal_cmd, pdata);

	cmd->err = hal_cmd.err;
	if (req->data != RT_NULL) {
		data->err = hal_data.err;
	}

	if ((cmd->flags & RESP_MASK) == RESP_R2) {
		cmd->resp[3] = hal_cmd.response[3];
		cmd->resp[2] = hal_cmd.response[2];
		cmd->resp[1] = hal_cmd.response[1];
		cmd->resp[0] = hal_cmd.response[0];
	} else {
		cmd->resp[0] = hal_cmd.response[0];
	}

	LOG_D("hal_cmd.resp_type = 0x%x", hal_cmd.resp_type);

	switch (cmd->flags & RESP_MASK) {
	case MMC_RSP_NONE:
		LOG_D("\t\tMMC_RSP_NONE");
		break;
	case RESP_R2:
		LOG_D("resp0=0x%08x, resp1=0x%08x, resp2=0x%08x, resp3=0x%08x",
			cmd->resp[0], cmd->resp[1], cmd->resp[2], cmd->resp[3]);
		break;
	default:
		LOG_D("resp0=0x%08x", cmd->resp[0]);
		break;
	}

	if (req->stop != RT_NULL) {
		cmd = req->stop;
		hal_cmd.cmdidx = cmd->cmd_code;
		hal_cmd.cmdarg = cmd->arg;
		hal_cmd.resp_type = cmd->flags;
		rt_memset(hal_cmd.response, 0, sizeof(hal_cmd.response));
		hal_cmd.err = 0;

		LOG_D("Sending CMD%d", cmd->cmd_code);
		LOG_D("\t\tARG\t\t\t 0x%08x", cmd->arg);

		hal_dwmci_send_cmd(host, &hal_cmd, RT_NULL);
		cmd->err = hal_cmd.err;
		cmd->resp[0] = hal_cmd.response[0];
		LOG_D("resp0=0x%08x", cmd->resp[0]);
	}
	mmcsd_req_complete(mmc);
}

static void sdmmc_set_ios(struct rt_mmcsd_host *mmc, struct rt_mmcsd_io_cfg *ios)
{
	struct dwmci_host *host = mmc_priv(mmc);

	switch (ios->power_mode) {
	case MMCSD_POWER_ON:
	case MMCSD_POWER_UP:
		/* Enable PCLK into SDI Block */
		hal_dwmci_power_onoff(host, 1);
		break;

	case MMCSD_POWER_OFF:
		hal_dwmci_power_onoff(host, 0);
		break;
	default:
		break;
	}

	switch (ios->bus_width) {
	case MMCSD_BUS_WIDTH_8:
		host->buswidth = 8;
		break;
	case MMCSD_BUS_WIDTH_4:
		host->buswidth = 4;
		break;
	case MMCSD_BUS_WIDTH_1:
		host->buswidth = 1;
		break;
	}

	host->clock = ios->clock;

	if (ios->clock > host->mmc_cfg.f_max)
		host->clock = host->mmc_cfg.f_max;

	if (ios->clock < host->mmc_cfg.f_min)
		host->clock = host->mmc_cfg.f_min;

	hal_dwmci_set_ios(host);
}

static rt_int32_t sdmmc_execute_tuning(struct rt_mmcsd_host *mmc, rt_int32_t opcode)
{
	struct dwmci_host *host = mmc_priv(mmc);

	host->timing = mmc->io_cfg.timing;

	return hal_dwmci_execute_tuning(host, opcode);
}

static const struct rt_mmcsd_host_ops dwmci_ops =
{
	sdmmc_request,
	sdmmc_set_ios,
	RT_NULL,
	RT_NULL,//sdmmc_enable_sdio_irq,
	sdmmc_execute_tuning,
};

int rt_hw_sdmmc_init(void)
{
	struct dwmci_host *host = RT_NULL;
	struct stf_sdio_device *sdio_dev = RT_NULL;
	struct rt_mmcsd_host *mmc = RT_NULL;

	mmc = mmcsd_alloc_host();
	if (!mmc) {
		LOG_E("alloc mmc failed\n");
		return -RT_ERROR;
	}

	sdio_dev = rt_malloc(sizeof(struct stf_sdio_device));
	if (!sdio_dev) {
		LOG_E("alloc stf_sdio_device failed\n");
		goto err_sdio;
	}

	host = rt_malloc(sizeof(struct dwmci_host));
	if (!host) {
		LOG_E("alloc dw_mci failed\n");
		goto err_host;
	}
	rt_memset(host, 0, sizeof(struct dwmci_host));

	sdio_plat_init(host);

	mmc->ops = &dwmci_ops;
	mmc->freq_min = 400000;
	mmc->freq_max = 100000000;
	mmc->valid_ocr = VDD_32_33 | VDD_33_34 | VDD_165_195;
	mmc->max_blk_size = 512;
	mmc->max_blk_count = 65535;
	mmc->flags = MMCSD_MUTBLKWRITE | MMCSD_SUP_HIGHSPEED | MMCSD_SUP_SDIO_IRQ;
	host->fifo_depth = 32;
	host->fifoth_val = 0;
#ifdef BSP_USING_SDIO0
	rt_memcpy(mmc->name, "SDIO0", 6);
	mmc->flags |= MMCSD_BUSWIDTH_8;
	host->buswidth = 8;
#endif
#ifdef BSP_USING_SDIO1
	rt_memcpy(mmc->name, "SDIO1", 6);
	mmc->flags |= MMCSD_BUSWIDTH_4;
	host->buswidth = 4;
#endif
	sdio_dev->mmc = mmc;
	sdio_dev->host = host;
	mmc->private_data = host;

	//rt_hw_interrupt_install(host->irq_num, mmc_dwmci_irq, (void *)host, "SDIO1");
	//rt_hw_interrupt_umask(host->irq_num);

	/* init sdio controller */
	hal_dwmci_init(host);

	mmcsd_change(mmc);

	return RT_EOK;

err_host:
	rt_free(sdio_dev);
err_sdio:
	mmcsd_free_host(mmc);
	return -RT_ENOMEM;
}
