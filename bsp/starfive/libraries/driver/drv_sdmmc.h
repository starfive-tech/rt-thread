/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_SDMMC_H__
#define __DRV_SDMMC_H__

#include <sdmmc/hal_sdmmc.h>

#define CONFIG_SYS_MMC_MAX_BLK_COUNT	65535

struct stf_sdio_device {
	struct rt_mmcsd_host *mmc;
	struct rt_mmcsd_req *req;
	struct rt_mmcsd_data *data;
	struct rt_mmcsd_cmd *cmd;

	struct dwmci_host *host;
};


void sdio_plat_init(struct dwmci_host *host);
int rt_hw_sdmmc_init(void);

#endif /* __DRV_SDMMC_H__ */
