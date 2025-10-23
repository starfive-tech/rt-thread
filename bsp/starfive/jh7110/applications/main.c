/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */

#include "board.h"
#include "ethercat.h"
#include "rpmsg_lite.h"
#include <ktime.h>
#include <rtthread.h>
#include <stdio.h>
#include <string.h>

extern void jh7110_driver_init(void);

#ifdef USING_RPMSG_ECHO_TEST
int rpmsg_test();
#endif
#ifdef BSP_USING_RPMSG_LITE
struct rpmsg_lite_instance *rpmsg_lite[8];

#define VIRTIO_INSTANCE_SIZE 0x4000
#define RPMSG_CTRL_NUM 12
void rpmsg_lite_insance_init(void)
{
	int i;
	void *rpmsg_mem = get_rpmsg_base();

	for (i = 0; i < RPMSG_CTRL_NUM; i++) {
		if (rpmsg_lite[i] == NULL) {
			rpmsg_lite[i] = rpmsg_lite_remote_init((void *)rpmsg_mem, i, RL_NO_FLAGS);
	}
    rpmsg_mem += VIRTIO_INSTANCE_SIZE;
	}
}

struct rpmsg_lite_instance *get_rpmsg_lite_instance(int id) {
	return rpmsg_lite[id];
}
#endif

void jh7110_app_init(void) {
	struct timeval cur_time;

	rt_ktime_boottime_get_us(&cur_time);
	printf("tv_sec:%lld,tv_usec:%lld\n", cur_time.tv_sec, cur_time.tv_usec);

#ifdef USING_RPMSG_ECHO_TEST
	rpmsg_test();
#endif
#ifdef RTOS2
	open_ethercat_soem();
#endif
}

int main(void) {
	printf("Hello RISC-V\n");

#ifdef BSP_USING_RPMSG_LITE
	rpmsg_lite_insance_init();
#endif
	jh7110_driver_init();

	jh7110_app_init();

  return 0;
}
