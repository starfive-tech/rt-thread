#ifndef __IPMS_CANFD_H__
#define __IPMS_CANFD_H__

/* CAN registers set */
enum canfd_device_reg {
	CANFD_RUBF_OFFSET           =   0x00,	/* Receive Buffer Registers 0x00-0x4f */
	CANFD_RUBF_ID_OFFSET        =   0x00,
	CANFD_RBUF_CTL_OFFSET       =   0x04,
	CANFD_RBUF_DATA_OFFSET      =   0x08,
	CANFD_TBUF_OFFSET           =   0x50,	/* Transmit Buffer Registers 0x50-0x97 */
	CANFD_TBUF_ID_OFFSET        =   0x50,
	CANFD_TBUF_CTL_OFFSET       =   0x54,
	CANFD_TBUF_DATA_OFFSET      =   0x58,
	CANFD_TTS_OFFSET            =   0x98,	/* Transmission Time Stamp 0x98-0x9f */
	CANFD_CFG_STAT_OFFSET       =   0xa0,
	CANFD_TCMD_OFFSET           =   0xa1,
	CANFD_TCTRL_OFFSET          =   0xa2,
	CANFD_RCTRL_OFFSET          =   0xa3,
	CANFD_RTIE_OFFSET           =   0xa4,
	CANFD_RTIF_OFFSET           =   0xa5,
	CANFD_ERRINT_OFFSET         =   0xa6,
	CANFD_LIMIT_OFFSET          =   0xa7,
	CANFD_S_SEG_1_OFFSET        =   0xa8,
	CANFD_S_SEG_2_OFFSET        =   0xa9,
	CANFD_S_SJW_OFFSET          =   0xaa,
	CANFD_S_PRESC_OFFSET        =   0xab,
	CANFD_F_SEG_1_OFFSET        =   0xac,
	CANFD_F_SEG_2_OFFSET        =   0xad,
	CANFD_F_SJW_OFFSET          =   0xae,
	CANFD_F_PRESC_OFFSET        =   0xaf,
	CANFD_EALCAP_OFFSET         =   0xb0,
	CANFD_RECNT_OFFSET          =   0xb2,
	CANFD_TECNT_OFFSET          =   0xb3,
};

enum can_baudrate_t {
	CAN1MBaud   = 1000UL * 1000,/* 1 MBit/sec   */
	CAN800kBaud = 1000UL * 800, /* 800 kBit/sec */
	CAN500kBaud = 1000UL * 500, /* 500 kBit/sec */
	CAN250kBaud = 1000UL * 250, /* 250 kBit/sec */
	CAN125kBaud = 1000UL * 125, /* 125 kBit/sec */
	CAN100kBaud = 1000UL * 100, /* 100 kBit/sec */
	CAN50kBaud  = 1000UL * 50,  /* 50 kBit/sec  */
	CAN20kBaud  = 1000UL * 20,  /* 20 kBit/sec  */
	CAN10kBaud  = 1000UL * 10   /* 10 kBit/sec  */
};

enum canfd_reg_bitchange {
	CAN_FD_SET_RST_MASK         =   0x80,	/* Set Reset Bit */
	CAN_FD_OFF_RST_MASK         =   0x7f,	/* Reset Off Bit */
	CAN_FD_SET_FULLCAN_MASK     =   0x10,	/* set TTTBM as 1->full TTCAN mode */
	CAN_FD_OFF_FULLCAN_MASK     =   0xef,	/* set TTTBM as 0->separate PTB and STB mode */
	CAN_FD_SET_FIFO_MASK        =   0x20,	/* set TSMODE as 1->FIFO mode */
	CAN_FD_OFF_FIFO_MASK        =   0xdf,	/* set TSMODE as 0->Priority mode */
	CAN_FD_SET_TSONE_MASK       =   0x04,
	CAN_FD_OFF_TSONE_MASK       =   0xfb,
	CAN_FD_SET_TSALL_MASK       =   0x02,
	CAN_FD_OFF_TSALL_MASK       =   0xfd,
	CAN_FD_LBMEMOD_MASK         =   0x40,	/* set loop back mode, external */
	CAN_FD_LBMIMOD_MASK         =   0x20,	/* set loopback internal mode */
	CAN_FD_SET_BUSOFF_MASK      =   0x01,
	CAN_FD_OFF_BUSOFF_MASK      =   0xfe,
	CAN_FD_SET_TTSEN_MASK       =   0x80,	/* set ttsen, tts update enable */
	CAN_FD_SET_BRS_MASK         =   0x10,	/* can fd Bit Rate Switch mask */
	CAN_FD_OFF_BRS_MASK         =   0xef,
	CAN_FD_SET_EDL_MASK         =   0x20,	/* Extended Data Length */
	CAN_FD_OFF_EDL_MASK         =   0xdf,
	CAN_FD_SET_DLC_MASK         =   0x0f,
	CAN_FD_SET_TENEXT_MASK      =   0x40,
	CAN_FD_SET_IDE_MASK         =   0x80,
	CAN_FD_OFF_IDE_MASK         =   0x7f,
	CAN_FD_SET_RTR_MASK         =   0x40,
	CAN_FD_OFF_RTR_MASK         =   0xbf,
	CAN_FD_INTR_ALL_MASK        =   0xff,	/* all interrupts enable mask */
	CAN_FD_SET_RIE_MASK         =   0x80,
	CAN_FD_OFF_RIE_MASK         =   0x7f,
	CAN_FD_SET_RFIE_MASK        =   0x20,
	CAN_FD_OFF_RFIE_MASK        =   0xdf,
	CAN_FD_SET_RAFIE_MASK       =   0x10,
	CAN_FD_OFF_RAFIE_MASK       =   0xef,
	CAN_FD_SET_EIE_MASK         =   0x02,
	CAN_FD_OFF_EIE_MASK         =   0xfd,
	CAN_FD_TASCTIVE_MASK        =   0x02,
	CAN_FD_RASCTIVE_MASK        =   0x04,
	CAN_FD_SET_TBSEL_MASK       =   0x80,	/* message writen in STB */
	CAN_FD_OFF_TBSEL_MASK       =   0x7f,	/* message writen in PTB */
	CAN_FD_SET_STBY_MASK        =   0x20,
	CAN_FD_OFF_STBY_MASK        =   0xdf,
	CAN_FD_SET_TPE_MASK         =   0x10,	/* Transmit primary enable */
	CAN_FD_SET_TPA_MASK         =   0x08,
	CAN_FD_SET_SACK_MASK        =   0x80,
	CAN_FD_SET_RREL_MASK        =   0x10,
	CAN_FD_RSTAT_NOT_EMPTY_MASK =   0x03,
	CAN_FD_SET_RIF_MASK         =   0x80,
	CAN_FD_OFF_RIF_MASK         =   0x7f,
	CAN_FD_SET_RAFIF_MASK       =   0x10,
	CAN_FD_SET_RFIF_MASK        =   0x20,
	CAN_FD_SET_TPIF_MASK        =   0x08,	/* Transmission Primary Interrupt Flag */
	CAN_FD_SET_TSIF_MASK        =   0x04,
	CAN_FD_SET_EIF_MASK         =   0x02,
	CAN_FD_SET_AIF_MASK         =   0x01,
	CAN_FD_SET_EWARN_MASK       =   0x80,
	CAN_FD_SET_EPASS_MASK       =   0x40,
	CAN_FD_SET_EPIE_MASK        =   0x20,
	CAN_FD_SET_EPIF_MASK        =   0x10,
	CAN_FD_SET_ALIE_MASK        =   0x08,
	CAN_FD_SET_ALIF_MASK        =   0x04,
	CAN_FD_SET_BEIE_MASK        =   0x02,
	CAN_FD_SET_BEIF_MASK        =   0x01,
	CAN_FD_OFF_EPIE_MASK        =   0xdf,
	CAN_FD_OFF_BEIE_MASK        =   0xfd,
	CAN_FD_SET_AFWL_MASK        =   0x40,
	CAN_FD_SET_EWL_MASK         =   0x0b,
	CAN_FD_SET_KOER_MASK        =   0xe0,
	CAN_FD_SET_BIT_ERROR_MASK   =   0x20,
	CAN_FD_SET_FORM_ERROR_MASK  =   0x40,
	CAN_FD_SET_STUFF_ERROR_MASK =   0x60,
	CAN_FD_SET_ACK_ERROR_MASK   =   0x80,
	CAN_FD_SET_CRC_ERROR_MASK   =   0xa0,
	CAN_FD_SET_OTH_ERROR_MASK   =   0xc0,
};

enum can_state {
	CAN_STATE_ERROR_ACTIVE = 0,	/* RX/TX error count < 96 */
	CAN_STATE_ERROR_WARNING,	/* RX/TX error count < 128 */
	CAN_STATE_ERROR_PASSIVE,	/* RX/TX error count < 256 */
	CAN_STATE_BUS_OFF,		/* RX/TX error count >= 256 */
	CAN_STATE_STOPPED,		/* Device is stopped */
	CAN_STATE_SLEEPING,		/* Device is sleeping */
	CAN_STATE_MAX
};

struct can_bittiming {
	uint32_t act_bitrate;		/* Bit-rate in bits/second */
	uint32_t sample_point;	/* Sample point in one-tenth of a percent */
	uint32_t tq;		/* Time quanta (TQ) in nanoseconds */
	uint32_t prop_seg;		/* Propagation segment in TQs */
	uint32_t phase_seg1;	/* Phase buffer segment 1 in TQs */
	uint32_t phase_seg2;	/* Phase buffer segment 2 in TQs */
	uint32_t sjw;		/* Synchronisation jump width in TQs */
	uint32_t brp;		/* Bit-rate prescaler */
};

struct can_bittiming_const {
	char name[16];		/* Name of the CAN controller hardware */
	uint32_t tseg1_min;	/* Time segment 1 = prop_seg + phase_seg1 */
	uint32_t tseg1_max;
	uint32_t tseg2_min;	/* Time segment 2 = phase_seg2 */
	uint32_t tseg2_max;
	uint32_t sjw_max;		/* Synchronisation jump width */
	uint32_t brp_min;		/* Bit-rate prescaler */
	uint32_t brp_max;
	uint32_t brp_inc;
};

#define CAN_MAX_DLEN 8
#define CANFD_MAX_DLEN 64
struct can_priv {
	struct can_bittiming_const *bittiming_const;
	struct can_bittiming_const *canfd_data_bittiming_const;
	struct can_bittiming bittiming;
	struct can_bittiming data_bittiming;
	uint32_t ctrlmode_supported;	/* options that can be modified by netlink */
	uint32_t ctrlmode;
	enum can_state state;
};

struct can_frame {
	uint32_t can_id;  /* 32 bit CAN_ID + EFF/RTR/ERR flags */
	union {
		/* CAN frame payload length in byte (0 .. CAN_MAX_DLEN)
		 * was previously named can_dlc so we need to carry that
		 * name for legacy support
		 */
		unsigned char len;
		unsigned char can_dlc; /* deprecated */
	} __attribute__((packed)); /* disable padding added in some ABIs */
	unsigned char __pad; /* padding */
	unsigned char __res0; /* reserved / padding */
	unsigned char len8_dlc; /* optional DLC for 8 byte payload length (9 .. 15) */
	unsigned char data[CAN_MAX_DLEN] __attribute__((aligned(8)));
};

struct canfd_frame {
	uint32_t can_id;  /* 32 bit CAN_ID + EFF/RTR/ERR flags */
	unsigned char    len;     /* frame payload length in byte */
	unsigned char    flags;   /* additional flags for CAN FD */
	unsigned char    __res0;  /* reserved / padding */
	unsigned char    __res1;  /* reserved / padding */
	unsigned char    data[CANFD_MAX_DLEN] __attribute__((aligned(8)));
};

struct ipms_baud_rate {
	uint32_t baud_rate;
	struct can_bittiming bittiming;
};


struct ipms_canfd_priv {
	struct can_priv can_priv;
	void *reg_base;
	uint32_t (*read_reg)(const struct ipms_canfd_priv *priv, enum canfd_device_reg reg);
	void (*write_reg)(const struct ipms_canfd_priv *priv, enum canfd_device_reg reg, uint32_t val);
	uint32_t tx_mode;
	struct canfd_cfg *can_cfg;
};

#endif /* #define __IPMS_CANFD_H__ */
