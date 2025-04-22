/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */

#ifndef __DRV_CAN_H__
#define __DRV_CAN_H__

#include "hal_can.h"

struct starfive_can {
	const char *name;
	struct hal_canfd can_handle;
	struct rt_can_device can_dev;
};

void can_plat_init(struct starfive_can *can);
void can_set_board_config(struct hal_canfd *canfd);
int rt_hw_can_init(void);

#endif /* __DRV_CAN_H__ */
