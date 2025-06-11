/*
 * Copyright (c) 2006-2023, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2019-06-28     misonyo     the first version.
 */

#ifndef __HAL_CAN_H__
#define __HAL_CAN_H__

#define CAN_RX_IND  0x1
#define CAN_TX_DONE 0x2
#define CAN_RX_OVERFLOW 0x4
#define CAN_ERROR 0x8

#define CAN_CTRLMODE_LOOPBACK		0x01	/* Loopback mode */
#define CAN_CTRLMODE_LISTENONLY		0x02	/* Listen-only mode */
#define CAN_CTRLMODE_3_SAMPLES		0x04	/* Triple sampling mode */
#define CAN_CTRLMODE_ONE_SHOT		0x08	/* One-Shot mode */
#define CAN_CTRLMODE_BERR_REPORTING	0x10	/* Bus-error reporting */
#define CAN_CTRLMODE_FD			0x20	/* CAN FD mode */
#define CAN_CTRLMODE_PRESUME_ACK	0x40	/* Ignore missing CAN ACKs */
#define CAN_CTRLMODE_FD_NON_ISO		0x80	/* CAN FD in non-ISO mode */
#define CAN_CTRLMODE_CC_LEN8_DLC	0x100	/* Classic CAN DLC option */

struct canfd_cfg {
	int clk_freq;
	int is_canfd;
	int index;
};

struct hal_canfd {
	struct canfd_cfg cfg;
	void *base;
	int index;
	int irq;
	uint32_t int_flag;
	uint32_t baudrate;
	void *priv;
};

/*---------------- Public Function Declare -------------*/
int hal_can_init(struct hal_canfd *can_handle, int ctrlmode);
int hal_can_send(struct hal_canfd *can_handle, const void *buf, int is_canfd);
int hal_can_recv(struct hal_canfd *can_handle, void *buf);
unsigned int canfd_interrupt(void *ipms_priv);

#endif /* __HAL_CAN_H__ */
