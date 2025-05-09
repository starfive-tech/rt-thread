/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_QSPI_H__
#define __DRV_QSPI_H__

#include "hal_cadence_qspi.h"

struct stf_qspi_bus {
	struct rt_spi_bus qspi_device;
	struct cadence_spi_plat *plat;
	char *bus_name;
};

rt_err_t rt_hw_spi_device_attach(const char *bus_name, const char *device_name,
				 rt_base_t cs_pin);
void qspi_plat_init(struct stf_qspi_bus *qspi);
int rt_hw_qspi_bus_init(void);

#endif /* __DRV_QSPI_H__ */
