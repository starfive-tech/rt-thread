// SPDX-License-Identifier: GPL-2.0
/*
 * StarFive Controller Area Network Host Controller Driver
 *
 * Copyright (c) 2022 StarFive Technology Co., Ltd.
 */

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <riscv_io.h>
#include "hal_io.h"
#include "hal_errno.h"
#include "hal_can.h"
#include "ipms_canfd.h"

#define DRIVER_NAME "ipms_canfd"

/* seg1,seg2,sjw,prescaler all have 8 bits */
#define BITS_OF_BITTIMING_REG		8

/* in can_bittiming strucure every field has 32 bits---->unsigned int */
#define FBITS_IN_BITTIMING_STR		32
#define SEG_1_SHIFT			0
#define SEG_2_SHIFT			8
#define SJW_SHIFT			16
#define PRESC_SHIFT			24

/* TTSEN bit used for 32 bit register read or write */
#define TTSEN_8_32_SHIFT		24
#define RTR_32_8_SHIFT			24

/* transmit mode */
#define XMIT_FULL			0
#define XMIT_SEP_FIFO			1
#define XMIT_SEP_PRIO			2
#define XMIT_PTB_MODE			3


/* special address description flags for the CAN_ID */
#define CAN_EFF_FLAG 0x80000000U /* EFF/SFF is set in the MSB */
#define CAN_RTR_FLAG 0x40000000U /* remote transmission request */
#define CAN_ERR_FLAG 0x20000000U /* error message frame */

/* valid bits in CAN ID for frame formats */
#define CAN_SFF_MASK 0x000007FFU /* standard frame format (SFF) */
#define CAN_EFF_MASK 0x1FFFFFFFU /* extended frame format (EFF) */
#define CAN_ERR_MASK 0x1FFFFFFFU /* omit EFF, RTR, ERR flags */

#define CANFD_BRS 0x01 /* bit rate switch (second bitrate for payload data) */
#define CANFD_ESI 0x02 /* error state indicator of the transmitting node */
#define CANFD_FDF 0x04 /* mark CAN FD for dual use of struct canfd_frame */

enum IPMS_CAN_TYPE {
	IPMS_CAN_TYPY_CAN 	= 0,
	IPMS_CAN_TYPE_CANFD,
};

#define CAN_MAX_DLC 8
#define CANFD_MAX_DLC 15

#define min_t(type, x, y) ({			\
	type __min1 = (x);			\
	type __min2 = (y);			\
	__min1 < __min2 ? __min1: __min2; })

#define max_t(type, x, y) ({			\
	type __max1 = (x);			\
	type __max2 = (y);			\
	__max1 > __max2 ? __max1: __max2; })

#define get_can_dlc(i)		(min_t(uint8_t, (i), CAN_MAX_DLC))
#define get_canfd_dlc(i)	(min_t(uint8_t, (i), CANFD_MAX_DLC))

static struct ipms_baud_rate bt_table[] =
{	/*actrate sample_cnt tc p_seg p_seg1 p_seg2 sjw brp */
	{CAN1MBaud,   {990000,     750,   126,  2,   3,     2,     1,   5}},
	{CAN800kBaud, {792000,     800,   126,  3,   4,     2,     1,   5}},
	{CAN500kBaud, {495000,     875,   126,  6,   7,     2,     1,   5}},
	{CAN250kBaud, {247500,     875,   251,  6,   7,     2,     1,  10}},
	{CAN125kBaud, {124528,     666,  1338,  1,   2,     2,     1,  53}},
	{CAN100kBaud, {100000,     833,   833,  4,   5,     2,     1,  33}},
	{CAN50kBaud,  {50000,      833,  1666,  4,   5,     2,     1,  66 }},
	{CAN20kBaud,  {20000,      866,  3333,  6,   6,     2,     1,  132}},
	{CAN10kBaud,  {10000,      866,  6666,  6,   6,     2,     1,  264}},
};

static struct ipms_baud_rate dbt_table[] =
{	/*actrate sample_cnt tc p_seg p_seg1 p_seg2 sjw brp */
	{CAN1MBaud,   {990000,     750,   126,  2,   3,     2,     1,   5}},
	{CAN800kBaud, {792000,     800,   126,  3,   4,     2,     1,   5}},
	{CAN500kBaud, {495000,     875,   126,  6,   7,     2,     1,   5}},
	{CAN250kBaud, {247500,     875,   251,  6,   7,     2,     1,  10}},
	{CAN125kBaud, {125316,     500,  1994,  0,   1,     2,     1,  79}},
	{CAN100kBaud, {100000,     833,   833,  4,   5,     2,     1,  33}},
	{CAN50kBaud,  {50000,      833,  1666,  4,   5,     2,     1,  66 }},
	{CAN20kBaud,  {20000,      866,  3333,  6,   6,     2,     1,  132}},
	{CAN10kBaud,  {10000,      866,  6666,  6,   6,     2,     1,  264}},
};

static struct can_bittiming_const canfd_bittiming_const = {
	.name = DRIVER_NAME,
	.tseg1_min = 2,
	.tseg1_max = 16,
	.tseg2_min = 2,
	.tseg2_max = 8,
	.sjw_max = 4,
	.brp_min = 1,
	.brp_max = 512,
	.brp_inc = 1,
};

static struct can_bittiming_const canfd_data_bittiming_const = {
	.name = DRIVER_NAME,
	.tseg1_min = 1,
	.tseg1_max = 16,
	.tseg2_min = 2,
	.tseg2_max = 8,
	.sjw_max = 8,
	.brp_min = 1,
	.brp_max = 512,
	.brp_inc = 1,
};

static const unsigned char len2dlc[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8,      /* 0 - 8 */
        9, 9, 9, 9,                     /* 9 - 12 */
        10, 10, 10, 10,                 /* 13 - 16 */
        11, 11, 11, 11,                 /* 17 - 20 */
        12, 12, 12, 12,                 /* 21 - 24 */
        13, 13, 13, 13, 13, 13, 13, 13, /* 25 - 32 */
        14, 14, 14, 14, 14, 14, 14, 14, /* 33 - 40 */
        14, 14, 14, 14, 14, 14, 14, 14, /* 41 - 48 */
        15, 15, 15, 15, 15, 15, 15, 15, /* 49 - 56 */
        15, 15, 15, 15, 15, 15, 15, 15  /* 57 - 64 */
};

/* map the sanitized data length to an appropriate data length code */
static unsigned char can_fd_len2dlc(unsigned char len)
{
        if (len > CANFD_MAX_DLEN)
                return CANFD_MAX_DLC;

        return len2dlc[len];
}

static void canfd_write_reg_le(const struct ipms_canfd_priv *priv,
				enum canfd_device_reg reg, unsigned int val)
{
	sys_writel(val, priv->reg_base + reg);
}

static unsigned int canfd_read_reg_le(const struct ipms_canfd_priv *priv,
				enum canfd_device_reg reg)
{
	return sys_readl(priv->reg_base + reg);
}

#define ALIGN_DOWN(addr, align) ((addr) + (align) & ~(align))

#define __ALIGN_MASK(x,mask)    (((x) + (mask))&~(mask))
#define ALIGN(x,a)		__ALIGN_MASK((x),(typeof(x))(a)-1)
#define ALIGN_DOWN(x, a)	ALIGN((x) - ((a) - 1), (a))

static inline unsigned char can_ioread8(const void *addr)
{
	void  *addr_down;
	union val {
		unsigned char val_8[4];
		unsigned int val_32;
	} val;
	unsigned char offset = 0;

	addr_down = (void *)ALIGN_DOWN((unsigned long)addr, 4);
	offset = addr - addr_down;
	val.val_32 = sys_readl(addr_down);

	return val.val_8[offset];
}

static inline void can_iowrite8(unsigned char value, void  *addr)
{
	void  *addr_down;
	union val {
		unsigned char val_8[4];
		unsigned int val_32;
	} val;
	unsigned char offset = 0;

	addr_down = (void *)ALIGN_DOWN((unsigned long)addr, 4);
	offset = addr - addr_down;
	val.val_32 = sys_readl(addr_down);
	val.val_8[offset] = value;
	sys_writel(val.val_32, addr_down);
}

static void canfd_reigister_set_bit(const struct ipms_canfd_priv *priv,
				    enum canfd_device_reg reg,
				    enum canfd_reg_bitchange set_mask)
{
	uint8_t temp;

	temp = can_ioread8(priv->reg_base + reg);
	can_iowrite8(temp | set_mask, priv->reg_base + reg);
}

static void canfd_reigister_off_bit(const struct ipms_canfd_priv *priv,
					enum canfd_device_reg reg,
					enum canfd_reg_bitchange set_mask)
{
	uint8_t temp;

	temp = can_ioread8(priv->reg_base + reg);
	can_iowrite8(temp & set_mask, priv->reg_base + reg);
}

static int canfd_device_driver_bittime_configuration(struct ipms_canfd_priv *priv)
{
	struct can_bittiming *bt = &priv->can_priv.bittiming;
	struct can_bittiming *dbt = &priv->can_priv.data_bittiming;
	unsigned int reset_test, bittiming_temp, dat_bittiming;

	reset_test = can_ioread8(priv->reg_base + CANFD_CFG_STAT_OFFSET);

	if (!(reset_test & CAN_FD_SET_RST_MASK)) {
		printf("CAN%d Not in reset mode, cannot set bit timing\n",
			priv->can_cfg->index);
		return -1;
	}

	bittiming_temp = ((bt->phase_seg1 + bt->prop_seg + 1 - 2) << SEG_1_SHIFT) |
			 ((bt->phase_seg2 - 1) << SEG_2_SHIFT) |
			 ((bt->sjw - 1) << SJW_SHIFT) |
			 ((bt->brp - 1) << PRESC_SHIFT);

	/* Check the bittime parameter */
	if ((((int)(bt->phase_seg1 + bt->prop_seg + 1) - 2) < 0) ||
		(((int)(bt->phase_seg2) - 1) < 0) ||
		(((int)(bt->sjw) - 1) < 0) ||
		(((int)(bt->brp) - 1) < 0)) {
		printf("CAN%d bittime fail\n", priv->can_cfg->index);
		return -1;
	}
	priv->write_reg(priv, CANFD_S_SEG_1_OFFSET, bittiming_temp);

	if (priv->can_cfg->is_canfd == IPMS_CAN_TYPE_CANFD) {
		dat_bittiming = ((dbt->phase_seg1 + dbt->prop_seg + 1 - 2) << SEG_1_SHIFT) |
				((dbt->phase_seg2 - 1) << SEG_2_SHIFT) |
				((dbt->sjw - 1) << SJW_SHIFT) |
				((dbt->brp - 1) << PRESC_SHIFT);

		if ((((int)(dbt->phase_seg1 + dbt->prop_seg + 1) - 2) < 0) ||
			(((int)(dbt->phase_seg2) - 1) < 0) ||
			(((int)(dbt->sjw) - 1) < 0) ||
			(((int)(dbt->brp) - 1) < 0)) {
			printf("CAN%d canfd bittime fail\n", priv->can_cfg->index);
			return -1;
		}

		priv->write_reg(priv, CANFD_F_SEG_1_OFFSET, dat_bittiming);
	}

	canfd_reigister_off_bit(priv, CANFD_CFG_STAT_OFFSET, CAN_FD_OFF_RST_MASK);

/*
	printf("CAN%d Slow bit rate: %08x\n", priv->can_cfg->index,
		priv->read_reg(priv, CANFD_S_SEG_1_OFFSET));
	printf("CAN%d Fast bit rate: %08x\n", priv->can_cfg->index,
		priv->read_reg(priv, CANFD_F_SEG_1_OFFSET));
*/

	return 0;
}

static void canfd_tx_interrupt(struct ipms_canfd_priv *priv, unsigned char isr)
{
	/* wait till transmission of the PTB or STB finished */
	//while (isr & (CAN_FD_SET_TPIF_MASK | CAN_FD_SET_TSIF_MASK)) {
	if (isr & (CAN_FD_SET_TPIF_MASK | CAN_FD_SET_TSIF_MASK)) {
		if (isr & CAN_FD_SET_TPIF_MASK)
			canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET, CAN_FD_SET_TPIF_MASK);

		if (isr & CAN_FD_SET_TSIF_MASK)
			canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET, CAN_FD_SET_TSIF_MASK);

		isr = can_ioread8(priv->reg_base + CANFD_RTIF_OFFSET);
	}
}

static int can_rx(struct ipms_canfd_priv *priv, void *data)
{
	struct can_frame *cf = (void *)data;
	unsigned int can_id;
	unsigned char  dlc, control, rx_status;

	rx_status = can_ioread8(priv->reg_base + CANFD_RCTRL_OFFSET);

	if (!(rx_status & CAN_FD_RSTAT_NOT_EMPTY_MASK))
		return -1;
	control = can_ioread8(priv->reg_base + CANFD_RBUF_CTL_OFFSET);
	can_id = priv->read_reg(priv, CANFD_RUBF_ID_OFFSET);
	dlc = can_ioread8(priv->reg_base + CANFD_RBUF_CTL_OFFSET) & CAN_FD_SET_DLC_MASK;

	cf->can_dlc = get_can_dlc(dlc);

	/* change the CANFD id into socketcan id format */
	if (control & CAN_FD_SET_IDE_MASK) {
		cf->can_id = can_id;
		cf->can_id |= CAN_EFF_FLAG;
	} else {
		cf->can_id = can_id;
		cf->can_id &= (~CAN_EFF_FLAG);
	}

	if (control & CAN_FD_SET_RTR_MASK)
		cf->can_id |= CAN_RTR_FLAG;

	if (!(control & CAN_FD_SET_RTR_MASK)) {
		*((unsigned int *)(cf->data + 0)) =
			priv->read_reg(priv, CANFD_RBUF_DATA_OFFSET);
		*((unsigned int *)(cf->data + 4)) =
			priv->read_reg(priv, CANFD_RBUF_DATA_OFFSET + 4);
	}

	canfd_reigister_set_bit(priv, CANFD_RCTRL_OFFSET, CAN_FD_SET_RREL_MASK);

	return 0;
}

static int canfd_rx(struct ipms_canfd_priv *priv, struct canfd_frame *cf)
{
	unsigned int can_id;
	unsigned char dlc, control, rx_status;
	int i;

	rx_status = can_ioread8(priv->reg_base + CANFD_RCTRL_OFFSET);

	if (!(rx_status & CAN_FD_RSTAT_NOT_EMPTY_MASK))
		return -1;
	control = can_ioread8(priv->reg_base + CANFD_RBUF_CTL_OFFSET);
	can_id = priv->read_reg(priv, CANFD_RUBF_ID_OFFSET);
	dlc = can_ioread8(priv->reg_base + CANFD_RBUF_CTL_OFFSET) & CAN_FD_SET_DLC_MASK;

	/* change the CANFD or CAN2.0 data into socketcan data format */
	if (control & CAN_FD_SET_EDL_MASK)
		cf->len = get_canfd_dlc(dlc);
	else
		cf->len = get_can_dlc(dlc);

	/* change the CANFD id into socketcan id format */
	if (control & CAN_FD_SET_EDL_MASK) {
		cf->can_id = can_id;
		if (control & CAN_FD_SET_IDE_MASK)
			cf->can_id |= CAN_EFF_FLAG;
		else
			cf->can_id &= (~CAN_EFF_FLAG);
	} else {
		cf->can_id = can_id;
		if (control & CAN_FD_SET_IDE_MASK)
			cf->can_id |= CAN_EFF_FLAG;
		else
			cf->can_id &= (~CAN_EFF_FLAG);

		if (control & CAN_FD_SET_RTR_MASK)
			cf->can_id |= CAN_RTR_FLAG;
	}

	/* CANFD frames handed over to SKB */
	if (control & CAN_FD_SET_EDL_MASK) {
		for (i = 0; i < cf->len; i += 4)
			*((unsigned int *)(cf->data + i)) =
				priv->read_reg(priv, CANFD_RBUF_DATA_OFFSET + i);
	} else {
		/* skb reads the received datas, if the RTR bit not set */
		if (!(control & CAN_FD_SET_RTR_MASK)) {
			*((unsigned int *)(cf->data + 0)) =
				priv->read_reg(priv, CANFD_RBUF_DATA_OFFSET);
			*((unsigned int *)(cf->data + 4)) =
				priv->read_reg(priv, CANFD_RBUF_DATA_OFFSET + 4);
		}
	}

	canfd_reigister_set_bit(priv, CANFD_RCTRL_OFFSET, CAN_FD_SET_RREL_MASK);

	return 1;
}

int hal_can_recv(struct hal_canfd *can_handle, void *buf)
{
	struct ipms_canfd_priv *priv = (struct ipms_canfd_priv *)can_handle->priv;
	struct canfd_frame *cf = (void *)buf;
	int ret = 0;
	unsigned char rx_status = 0, control = 0;

	control = can_ioread8(priv->reg_base + CANFD_RBUF_CTL_OFFSET);
	rx_status = can_ioread8(priv->reg_base + CANFD_RCTRL_OFFSET);

	/* clear receive interrupt and deal with all the received frames */

	if ((rx_status & CAN_FD_RSTAT_NOT_EMPTY_MASK)) {
		if (control & CAN_FD_SET_EDL_MASK)
			ret = canfd_rx(priv, cf);
		else
			ret = can_rx(priv, buf);
	} else
		ret = -1;

	canfd_reigister_set_bit(priv, CANFD_RTIE_OFFSET, CAN_FD_SET_RIE_MASK);
	return ret;
}

static void canfd_rxfull_interrupt(struct ipms_canfd_priv *priv, unsigned char isr)
{
	if (isr & CAN_FD_SET_RAFIF_MASK)
		canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET, CAN_FD_SET_RAFIF_MASK);

	if (isr & (CAN_FD_SET_RAFIF_MASK | CAN_FD_SET_RFIF_MASK))
		canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET,
					(CAN_FD_SET_RAFIF_MASK | CAN_FD_SET_RFIF_MASK));
}

static int set_canfd_xmit_mode(struct ipms_canfd_priv *priv)
{
	switch (priv->tx_mode) {
	case XMIT_FULL:
		canfd_reigister_set_bit(priv, CANFD_TCTRL_OFFSET, CAN_FD_SET_FULLCAN_MASK);
		break;
	case XMIT_SEP_FIFO:
		canfd_reigister_off_bit(priv, CANFD_TCTRL_OFFSET, CAN_FD_OFF_FULLCAN_MASK);
		canfd_reigister_set_bit(priv, CANFD_TCTRL_OFFSET, CAN_FD_SET_FIFO_MASK);
		canfd_reigister_off_bit(priv, CANFD_TCMD_OFFSET, CAN_FD_SET_TBSEL_MASK);
		break;
	case XMIT_SEP_PRIO:
		canfd_reigister_off_bit(priv, CANFD_TCTRL_OFFSET, CAN_FD_OFF_FULLCAN_MASK);
		canfd_reigister_off_bit(priv, CANFD_TCTRL_OFFSET, CAN_FD_OFF_FIFO_MASK);
		canfd_reigister_off_bit(priv, CANFD_TCMD_OFFSET, CAN_FD_SET_TBSEL_MASK);
		break;
	case XMIT_PTB_MODE:
		canfd_reigister_off_bit(priv, CANFD_TCMD_OFFSET, CAN_FD_OFF_TBSEL_MASK);
		break;
	default:
		break;
	}
	return 0;
}

int hal_can_send(struct hal_canfd *can_handle, const void *buf, int is_canfd)
{
	struct ipms_canfd_priv *priv = (struct ipms_canfd_priv *)can_handle->priv;
	struct canfd_frame *cf = (void *)buf;
	uint32_t ttsen, id, ctl, addr_off;
	int i;

	switch (priv->tx_mode) {
	case XMIT_PTB_MODE:
		set_canfd_xmit_mode(priv);
		canfd_reigister_off_bit(priv, CANFD_TCMD_OFFSET, CAN_FD_OFF_STBY_MASK);

		if (cf->can_id & CAN_EFF_FLAG) {
			id = (cf->can_id & CAN_EFF_MASK);
			ttsen = 0 << TTSEN_8_32_SHIFT;
			id |= ttsen;
		} else {
			id = (cf->can_id & CAN_SFF_MASK);
			ttsen = 0 << TTSEN_8_32_SHIFT;
			id |= ttsen;
		}

		ctl = can_fd_len2dlc(cf->len);

		/* transmit can fd frame */
		if (priv->can_cfg->is_canfd == IPMS_CAN_TYPE_CANFD) {
			if (is_canfd) {
				if (cf->can_id & CAN_EFF_FLAG)
					ctl |= CAN_FD_SET_IDE_MASK;
				else
					ctl &= CAN_FD_OFF_IDE_MASK;

				if (cf->flags & CANFD_BRS)
					ctl |= CAN_FD_SET_BRS_MASK;

				ctl |= CAN_FD_SET_EDL_MASK;

				addr_off = CANFD_TBUF_DATA_OFFSET;

				for (i = 0; i < cf->len; i += 4) {
					priv->write_reg(priv, addr_off,
							*((unsigned int *)(cf->data + i)));
					addr_off += 4;
				}
			} else {
				ctl &= CAN_FD_OFF_EDL_MASK;
				ctl &= CAN_FD_OFF_BRS_MASK;

				if (cf->can_id & CAN_EFF_FLAG)
					ctl |= CAN_FD_SET_IDE_MASK;
				else
					ctl &= CAN_FD_OFF_IDE_MASK;

				if (cf->can_id & CAN_RTR_FLAG) {
					ctl |= CAN_FD_SET_RTR_MASK;
					priv->write_reg(priv,
						CANFD_TBUF_ID_OFFSET, id);
					priv->write_reg(priv,
						CANFD_TBUF_CTL_OFFSET, ctl);
				} else {
					ctl &= CAN_FD_OFF_RTR_MASK;
					addr_off = CANFD_TBUF_DATA_OFFSET;
					priv->write_reg(priv, addr_off,
							*((unsigned int *)(cf->data + 0)));
					priv->write_reg(priv, addr_off + 4,
							*((unsigned int *)(cf->data + 4)));
				}
			}
			priv->write_reg(priv, CANFD_TBUF_ID_OFFSET, id);
			priv->write_reg(priv, CANFD_TBUF_CTL_OFFSET, ctl);
			addr_off = CANFD_TBUF_DATA_OFFSET;
		} else {
			ctl &= CAN_FD_OFF_EDL_MASK;
			ctl &= CAN_FD_OFF_BRS_MASK;

			if (cf->can_id & CAN_EFF_FLAG)
				ctl |= CAN_FD_SET_IDE_MASK;
			else
				ctl &= CAN_FD_OFF_IDE_MASK;

			if (cf->can_id & CAN_RTR_FLAG) {
				ctl |= CAN_FD_SET_RTR_MASK;
				priv->write_reg(priv, CANFD_TBUF_ID_OFFSET, id);
				priv->write_reg(priv, CANFD_TBUF_CTL_OFFSET, ctl);
			} else {
				ctl &= CAN_FD_OFF_RTR_MASK;
				priv->write_reg(priv, CANFD_TBUF_ID_OFFSET, id);
				priv->write_reg(priv, CANFD_TBUF_CTL_OFFSET, ctl);
				addr_off = CANFD_TBUF_DATA_OFFSET;
				priv->write_reg(priv, addr_off,
						*((unsigned int *)(cf->data + 0)));
				priv->write_reg(priv, addr_off + 4,
						*((unsigned int *)(cf->data + 4)));
			}
		}
		canfd_reigister_set_bit(priv, CANFD_TCMD_OFFSET, CAN_FD_SET_TPE_MASK);
		break;
	default:
		break;
	}

	return 0;
}

static int set_reset_mode(struct ipms_canfd_priv *priv)
{
	unsigned char ret;

	ret = can_ioread8(priv->reg_base + CANFD_CFG_STAT_OFFSET);
	ret |= CAN_FD_SET_RST_MASK;
	can_iowrite8(ret, priv->reg_base + CANFD_CFG_STAT_OFFSET);

	return 0;
}

static enum can_state get_of_chip_status(struct ipms_canfd_priv *priv)
{
	unsigned char can_stat, eir;

	can_stat = can_ioread8(priv->reg_base + CANFD_CFG_STAT_OFFSET);
	eir = can_ioread8(priv->reg_base + CANFD_ERRINT_OFFSET);

	if (can_stat & CAN_FD_SET_BUSOFF_MASK)
		return CAN_STATE_BUS_OFF;

	if ((eir & CAN_FD_SET_EPASS_MASK) && ~(can_stat & CAN_FD_SET_BUSOFF_MASK))
		return CAN_STATE_ERROR_PASSIVE;

	if (eir & CAN_FD_SET_EWARN_MASK && ~(eir & CAN_FD_SET_EPASS_MASK))
		return CAN_STATE_ERROR_WARNING;

	if (~(eir & CAN_FD_SET_EPASS_MASK))
		return CAN_STATE_ERROR_ACTIVE;

	return CAN_STATE_ERROR_ACTIVE;
}

static void canfd_error_interrupt(struct ipms_canfd_priv *priv, unsigned char isr, unsigned char eir)
{
	unsigned char koer, recnt = 0, tecnt = 0, can_stat = 0;

	koer = can_ioread8(priv->reg_base + CANFD_EALCAP_OFFSET) & CAN_FD_SET_KOER_MASK;
	recnt = can_ioread8(priv->reg_base + CANFD_RECNT_OFFSET);
	tecnt = can_ioread8(priv->reg_base + CANFD_TECNT_OFFSET);

	/*Read can status*/
	can_stat = can_ioread8(priv->reg_base + CANFD_CFG_STAT_OFFSET);

	/* Bus off --->active error mode */
	if ((isr & CAN_FD_SET_EIF_MASK) && priv->can_priv.state == CAN_STATE_BUS_OFF)
		priv->can_priv.state = get_of_chip_status(priv);

	/* State selection */
	if (can_stat & CAN_FD_SET_BUSOFF_MASK) {
		priv->can_priv.state = get_of_chip_status(priv);
		canfd_reigister_set_bit(priv, CANFD_CFG_STAT_OFFSET, CAN_FD_SET_BUSOFF_MASK);
	} else if ((eir & CAN_FD_SET_EPASS_MASK) && ~(can_stat & CAN_FD_SET_BUSOFF_MASK)) {
		priv->can_priv.state = get_of_chip_status(priv);
	} else if (eir & CAN_FD_SET_EWARN_MASK && ~(eir & CAN_FD_SET_EPASS_MASK)) {
		priv->can_priv.state = get_of_chip_status(priv);
	}

	/* Check for in protocol defined error interrupt */
	if (eir & CAN_FD_SET_BEIF_MASK) {
#if 0
		if (skb)
			cf->can_id |= CAN_ERR_BUSERROR | CAN_ERR_PROT;
#endif
		/* bit error interrupt */
		if (koer == CAN_FD_SET_BIT_ERROR_MASK) {
#if 0
			stats->tx_errors++;
			if (skb) {
				cf->can_id |= CAN_ERR_PROT;
				cf->data[2] = CAN_ERR_PROT_BIT;
			}
#endif
		}
		/* format error interrupt */
		if (koer == CAN_FD_SET_FORM_ERROR_MASK) {
#if 0
			stats->rx_errors++;
			if (skb) {
				cf->can_id |= CAN_ERR_PROT;
				cf->data[2] = CAN_ERR_PROT_FORM;
			}
#endif
		}
		/* stuffing error interrupt */
		if (koer == CAN_FD_SET_STUFF_ERROR_MASK) {
#if 0
			stats->rx_errors++;
			if (skb) {
				cf->can_id |= CAN_ERR_PROT;
				cf->data[3] = CAN_ERR_PROT_STUFF;
			}
#endif
		}
		/* ack error interrupt */
		if (koer == CAN_FD_SET_ACK_ERROR_MASK) {
#if 0
			stats->tx_errors++;
			if (skb) {
				cf->can_id |= CAN_ERR_PROT;
				cf->data[2] = CAN_ERR_PROT_LOC_ACK;
			}
#endif
		}
		/* crc error interrupt */
		if (koer == CAN_FD_SET_CRC_ERROR_MASK) {
#if 0
			stats->rx_errors++;
			if (skb) {
				cf->can_id |= CAN_ERR_PROT;
				cf->data[2] = CAN_ERR_PROT_LOC_CRC_SEQ;
			}
#endif
		}
		//priv->can.can_stats.bus_error++;
	}
}

unsigned int canfd_interrupt(void *ipms_priv)
{
	unsigned char isr, eir;
	unsigned char isr_handled = 0, eir_handled = 0;
	struct ipms_canfd_priv *priv = (void *)ipms_priv;
	unsigned int ret = 0;

	/* read the value of interrupt status register */
	isr = can_ioread8(priv->reg_base + CANFD_RTIF_OFFSET);

	/* read the value of error interrupt register */
	eir = can_ioread8(priv->reg_base + CANFD_ERRINT_OFFSET);

	/* Check for Tx interrupt and Processing it */
	if (isr & (CAN_FD_SET_TPIF_MASK | CAN_FD_SET_TSIF_MASK)) {
		canfd_tx_interrupt(priv, isr);
		isr_handled |= (CAN_FD_SET_TPIF_MASK | CAN_FD_SET_TSIF_MASK);
		ret |= CAN_TX_DONE;

		canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET, CAN_FD_SET_TPIF_MASK);
		canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET, CAN_FD_SET_TSIF_MASK);
	}
	if (isr & (CAN_FD_SET_RAFIF_MASK | CAN_FD_SET_RFIF_MASK)) {
		canfd_rxfull_interrupt(priv, isr);
		isr_handled |= (CAN_FD_SET_RAFIF_MASK | CAN_FD_SET_RFIF_MASK);
		ret |= CAN_RX_OVERFLOW;
	}

	/* Check Rx interrupt and Processing the receive interrupt routine */
	if (isr & CAN_FD_SET_RIF_MASK) {
		canfd_reigister_off_bit(priv, CANFD_RTIE_OFFSET, CAN_FD_OFF_RIE_MASK);
		canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET, CAN_FD_SET_RIF_MASK);

		isr_handled |= CAN_FD_SET_RIF_MASK;
		ret |= CAN_RX_IND;
	}
	if ((isr & CAN_FD_SET_EIF_MASK) | (eir & (CAN_FD_SET_EPIF_MASK | CAN_FD_SET_BEIF_MASK))) {
		/* reset EPIF and BEIF. Reset EIF */
		canfd_reigister_set_bit(priv, CANFD_ERRINT_OFFSET,
					eir & (CAN_FD_SET_EPIF_MASK | CAN_FD_SET_BEIF_MASK));
		canfd_reigister_set_bit(priv, CANFD_RTIF_OFFSET,
					isr & CAN_FD_SET_EIF_MASK);

		canfd_error_interrupt(priv, isr, eir);

		isr_handled |= CAN_FD_SET_EIF_MASK;
		eir_handled |= (CAN_FD_SET_EPIF_MASK | CAN_FD_SET_BEIF_MASK);
		ret |= CAN_ERROR;
	}

	//if ((isr_handled == 0) && (eir_handled == 0))
	//	printf("Unhandled interrupt!\n");

	return ret;
}

static int canfd_chip_start(struct ipms_canfd_priv *priv)
{
	int err;
	unsigned char ret;

	set_reset_mode(priv);

	err = canfd_device_driver_bittime_configuration(priv);
	if (err) {
		printf("CAN%d Bittime Setting Failed!\n", priv->can_cfg->index);
		return err;
	}

	//printf(">>>>>>>>canfd_chip_start enter\n");

	/* Set Almost Full Warning Limit */
	canfd_reigister_set_bit(priv, CANFD_LIMIT_OFFSET, CAN_FD_SET_AFWL_MASK);
	//printf(">>>>>>>>1.canfd_chip_start\n");

	/* Programmable Error Warning Limit = (EWL+1)*8. Set EWL=11->Error Warning=96 */
	canfd_reigister_set_bit(priv, CANFD_LIMIT_OFFSET, CAN_FD_SET_EWL_MASK);
	//printf(">>>>>>>>2.canfd_chip_start\n");

	/* Interrupts enable */
	/* todo set by control */
	can_iowrite8(CAN_FD_INTR_ALL_MASK, priv->reg_base + CANFD_RTIE_OFFSET);
	//printf(">>>>>>>>3.canfd_chip_start\n");

	/* Error Interrupts enable(Error Passive and Bus Error) */
	canfd_reigister_set_bit(priv, CANFD_ERRINT_OFFSET, CAN_FD_SET_EPIE_MASK);

	ret = can_ioread8(priv->reg_base + CANFD_CFG_STAT_OFFSET);

	/* Check whether it is loopback mode or normal mode */
	if (priv->can_priv.ctrlmode & CAN_CTRLMODE_LOOPBACK) {
		ret |= CAN_FD_LBMIMOD_MASK;
	} else {
		ret &= ~CAN_FD_LBMEMOD_MASK;
		ret &= ~CAN_FD_LBMIMOD_MASK;
	}

	can_iowrite8(ret, priv->reg_base + CANFD_CFG_STAT_OFFSET);

	priv->can_priv.state = CAN_STATE_ERROR_ACTIVE;
	//printf(">>>>>>>>4.canfd_chip_start\n");

	return 0;
}

int hal_can_init(struct hal_canfd *can_handle, int ctrl_mode)
{
	struct ipms_canfd_priv *priv;
	int ret;
	int i;

	if (!can_handle->priv) {
		priv = malloc(sizeof(*priv));
		if (!priv)
			return -1;

		priv->can_priv.bittiming_const = &canfd_bittiming_const;
		priv->can_priv.canfd_data_bittiming_const = &canfd_data_bittiming_const;
		/* in user space the execution mode can be chosen */
		if (can_handle->cfg.is_canfd)
			priv->can_priv.ctrlmode_supported = CAN_CTRLMODE_LOOPBACK | CAN_CTRLMODE_FD;
		else
			priv->can_priv.ctrlmode_supported = CAN_CTRLMODE_LOOPBACK;

		priv->reg_base = can_handle->base;
		priv->write_reg = canfd_write_reg_le;
		priv->read_reg = canfd_read_reg_le;

		priv->can_cfg = &can_handle->cfg;
		can_handle->priv = (void *)priv;
	}
	priv->tx_mode = XMIT_PTB_MODE;
	priv->can_priv.ctrlmode = ctrl_mode;

	for (i = 0; i < sizeof(bt_table) /sizeof(bt_table[0]); i++) {
		if (can_handle->baudrate == bt_table[i].baud_rate) {
			memcpy(&priv->can_priv.bittiming, &bt_table[i].bittiming,
				sizeof(struct can_bittiming));
			memcpy(&priv->can_priv.data_bittiming, &dbt_table[i].bittiming,
				sizeof(struct can_bittiming));
	     }
	}
	//ret = request_irq(ndev->irq, canfd_interrupt, IRQF_SHARED, ndev->name, ndev);

	ret = canfd_chip_start(priv);
	//printf(">>>>>>>>canfd_chip_start, ret=%d\n", ret);
	if (ret) {
		free(priv);
		return ret;
	}

	return 0;
}
