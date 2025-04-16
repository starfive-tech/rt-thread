/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Copyright (c) 2025 StarFive Technology Co., Ltd.
 */

#ifndef __HAL_UART_H__
#define __HAL_UART_H__

/***************************** MACRO Definition ******************************/
/* Out: Interrupt Enable Register */
#define UART_IER_PTIME 0x80 /**< Enable Programmable THRE Interrupt Mode */
#define UART_IER_MSI   0x08 /**< Enable Modem status interrupt */
#define UART_IER_RLSI  0x04 /**< Enable receiver line status interrupt */
#define UART_IER_THRI  0x02 /**< Enable Transmitter holding register int. */
#define UART_IER_RDI   0x01 /**< Enable receiver data interrupt */

/* In:  Interrupt ID Register */
#define UART_IIR_MASK       0x0f /**< Interrupt ID Mask */
#define UART_IIR_NO_INT     0x01 /**< No interrupts pending */
#define UART_IIR_ID         0x0e /**< Mask for the interrupt ID */
#define UART_IIR_MSI        0x00 /**< Modem status interrupt */
#define UART_IIR_THRI       0x02 /**< Transmitter holding register empty */
#define UART_IIR_RDI        0x04 /**< Receiver data interrupt */
#define UART_IIR_RLSI       0x06 /**< Receiver line status interrupt */
#define UART_IIR_BUSY       0x07 /**< DesignWare APB Busy Detect */
#define UART_IIR_RX_TIMEOUT 0x0c /**< RX Timeout interrupt */

/* Out: FIFO Control Register */
#define UART_FCR_ENABLE_FIFO 0x01 /**< Enable the FIFO */
#define UART_FCR_CLEAR_RCVR  0x02 /**< Clear the RCVR FIFO */
#define UART_FCR_CLEAR_XMIT  0x04 /**< Clear the XMIT FIFO */
#define UART_FCR_DMA_SELECT  0x08 /**< For DMA applications */

#define UART_FCR_R_TRIG_00 0x00
#define UART_FCR_R_TRIG_01 0x40
#define UART_FCR_R_TRIG_10 0x80
#define UART_FCR_R_TRIG_11 0xc0
#define UART_FCR_T_TRIG_00 0x00
#define UART_FCR_T_TRIG_01 0x10
#define UART_FCR_T_TRIG_10 0x20
#define UART_FCR_T_TRIG_11 0x30

#define UART_FCR_TRIGGER_MASK 0xC0 /**< Mask for the FIFO trigger range */
#define UART_FCR_TRIGGER_1    0x00 /**< Mask for trigger set at 1 */
#define UART_FCR_TRIGGER_4    0x40 /**< Mask for trigger set at 4 */
#define UART_FCR_TRIGGER_8    0x80 /**< Mask for trigger set at 8 */
#define UART_FCR_TRIGGER_14   0xC0 /**< Mask for trigger set at 14 */
/* 16650 definitions */
#define UART_FCR6_R_TRIGGER_8  0x00 /**< Mask for receive trigger set at 1 */
#define UART_FCR6_R_TRIGGER_16 0x40 /**< Mask for receive trigger set at 4 */
#define UART_FCR6_R_TRIGGER_24 0x80 /**< Mask for receive trigger set at 8 */
#define UART_FCR6_R_TRIGGER_28 0xC0 /**< Mask for receive trigger set at 14 */
#define UART_FCR6_T_TRIGGER_16 0x00 /**< Mask for transmit trigger set at 16 */
#define UART_FCR6_T_TRIGGER_8  0x10 /**< Mask for transmit trigger set at 8 */
#define UART_FCR6_T_TRIGGER_24 0x20 /**< Mask for transmit trigger set at 24 */
#define UART_FCR6_T_TRIGGER_30 0x30 /**< Mask for transmit trigger set at 30 */
#define UART_FCR7_64BYTE       0x20
/* Go into 64 byte mode (TI16C750 and some Freescale UARTs) */

#define UART_FCR_R_TRIG_SHIFT     6
#define UART_FCR_R_TRIG_BITS(x)   (((x)&UART_FCR_TRIGGER_MASK) >> UART_FCR_R_TRIG_SHIFT)
#define UART_FCR_R_TRIG_MAX_STATE 4

/* Out: Line Control Register */
/*
 * Note: if the word length is 5 bits (UART_LCR_WLEN5), then setting
 * UART_LCR_STOP will select 1.5 stop bits, not 2 stop bits.
 */
#define UART_LCR_DLAB   0x80 /**< Divisor latch access bit */
#define UART_LCR_SBC    0x40 /**< Set break control */
#define UART_LCR_SPAR   0x20 /**< Stick parity (?) */
#define UART_LCR_EPAR   0x10 /**< Even parity select */
#define UART_LCR_PARITY 0x08 /**< Parity Enable */
#define UART_LCR_STOP   0x04 /**< Stop bits: 0=1 bit, 1=2 bits */
#define UART_LCR_WLEN5  0x00 /**< Wordlength: 5 bits */
#define UART_LCR_WLEN6  0x01 /**< Wordlength: 6 bits */
#define UART_LCR_WLEN7  0x02 /**< Wordlength: 7 bits */
#define UART_LCR_WLEN8  0x03 /**< Wordlength: 8 bits */

/* Out: Modem Control Register */
#define UART_MCR_CLKSEL 0x80 /**< Divide clock by 4 (TI16C752, EFR[4]=1) */
#define UART_MCR_TCRTLR 0x40 /**< Access TCR/TLR (TI16C752, EFR[4]=1) */
#define UART_MCR_XONANY 0x20 /**< Enable Xon Any (TI16C752, EFR[4]=1) */
#define UART_MCR_AFE    0x20 /**< Enable auto-RTS/CTS (TI16C550C/TI16C750) */
#define UART_MCR_LOOP   0x10 /**< Enable loopback test mode */
#define UART_MCR_OUT2   0x08 /**< Out2 complement */
#define UART_MCR_OUT1   0x04 /**< Out1 complement */
#define UART_MCR_RTS    0x02 /**< RTS complement */
#define UART_MCR_DTR    0x01 /**< DTR complement */

/* In:  Line Status Register */
#define UART_LSR_FIFOE          0x80 /**< Fifo error */
#define UART_LSR_TEMT           0x40 /**< Transmitter empty */
#define UART_LSR_THRE           0x20 /**< Transmit-hold-register empty */
#define UART_LSR_BI             0x10 /**< Break interrupt indicator */
#define UART_LSR_FE             0x08 /**< Frame error indicator */
#define UART_LSR_PE             0x04 /**< Parity error indicator */
#define UART_LSR_OE             0x02 /**< Overrun error indicator */
#define UART_LSR_DR             0x01 /**< Receiver data ready */
#define UART_LSR_BRK_ERROR_BITS 0x1E /**< BI, FE, PE, OE bits */

/* In:  Modem Status Register */
#define UART_MSR_DCD       0x80 /**< Data Carrier Detect */
#define UART_MSR_RI        0x40 /**< Ring Indicator */
#define UART_MSR_DSR       0x20 /**< Data Set Ready */
#define UART_MSR_CTS       0x10 /**< Clear to Send */
#define UART_MSR_DDCD      0x08 /**< Delta DCD */
#define UART_MSR_TERI      0x04 /**< Trailing edge ring indicator */
#define UART_MSR_DDSR      0x02 /**< Delta DSR */
#define UART_MSR_DCTS      0x01 /**< Delta CTS */
#define UART_MSR_ANY_DELTA 0x0F /**< Any of the delta bits! */

#define UART_USR_RX_FIFO_FULL      0x10 /**< Receive FIFO full */
#define UART_USR_RX_FIFO_NOT_EMPTY 0x08 /**< Receive FIFO not empty */
#define UART_USR_TX_FIFO_EMPTY     0x04 /**< Transmit FIFO empty */
#define UART_USR_TX_FIFO_NOT_FULL  0x02 /**< Transmit FIFO not full */
#define UART_USR_BUSY              0x01 /**< UART busy indicator */

#define UART_SRR_UR  0x1 /**< UART Reset */
#define UART_SRR_RFR 0X2 /**< RCVR FIFO Reset */
#define UART_SRR_XFR 0x4 /**< XMIT FIFO Reset */

#define MODE_X_DIV 16 /**< baud = f / 16 / div */

#define __I	volatile const	/* Defines 'read only' permissions */
#define __O	volatile	/* Defines 'write only' permissions */
#define __IO	volatile	/* Defines 'read / write' permissions */

typedef struct {
    union {
        __I uint32_t rbr;         /*!< Receive Buffer Register,                 offset = 0x00 */
        __O uint32_t thr;         /*!< Transmit Holding Register,               offset = 0x00 */
        __IO uint32_t dll;        /*!< Divisor Latch (Low),                     offset = 0x00 */
    };
    union {
        __IO uint32_t dlh;        /*!< Divisor Latch (High),                    offset = 0x04 */
        __IO uint32_t ier;        /*!< Interrupt Enable Register,               offset = 0x04 */
    };
    union {
        __I uint32_t iir;         /*!< Interrupt Identification Register,       offset = 0x08 */
        __O uint32_t fcr;         /*!< FIFO Control Register,                   offset = 0x08 */
    };
    __IO uint32_t lcr;            /*!< Line Control Register,                   offset = 0x0C  */
    __IO uint32_t mcr;            /*!< Modem Control Register,                  offset = 0x10  */
    __I uint32_t lsr;             /*!< Line Status Register,                    offset = 0x14  */
    __I uint32_t msr;             /*!< Modem Status Register,                   offset = 0x18  */
    __IO uint32_t scr;            /*!< Scratchpad Register,                     offset = 0x1C  */
    __IO uint32_t lpdll;          /*!< Low Power Divisor Latch (Low) Register,  offset = 0x20  */
    __IO uint32_t lpdlh;          /*!< Low Power Divisor Latch (High) Register, offset = 0x24  */
    uint8_t rsvd_0[8];            /*!< Reserved,                                offset = 0x28 -0x2C */
    union {
        __I uint32_t srbr[16];    /*!< Shadow Receive Buffer Register,          offset = 0x30 -0x6C */
        __O uint32_t sthr[16];    /*!< Shadow Transmit Holding Register,        offset = 0x30 -0x6C */
    };
    __IO uint32_t far;            /*!< FIFO Access Register,                    offset = 0x70  */
    __I uint32_t tfr;             /*!< Transmit FIFO Read,                      offset = 0x74  */
    __O uint32_t rfw;             /*!< Receive FIFO Write,                      offset = 0x78  */
    __I uint32_t usr;             /*!< UART Status Register,                    offset = 0x7C  */
    __I uint32_t tfl;             /*!< Transmit FIFO Level,                     offset = 0x80  */
    __I uint32_t rfl;             /*!< Receive FIFO Level,                      offset = 0x84  */
    __O uint32_t srr;             /*!< Software Reset Register,                 offset = 0x88  */
    __IO uint32_t srts;           /*!< Shadow Request to Send,                  offset = 0x8C  */
    __IO uint32_t sbcr;           /*!< Shadow Break Control Register,           offset = 0x90  */
    __IO uint32_t sdmam;          /*!< Shadow DMA Mode,                         offset = 0x94  */
    __IO uint32_t sfe;            /*!< Shadow FIFO Enable,                      offset = 0x98  */
    __IO uint32_t srt;            /*!< Shadow RCVR Trigger,                     offset = 0x9C  */
    __IO uint32_t stet;           /*!< Shadow TX Empty Trigger,                 offset = 0xA0  */
    __IO uint32_t htx;            /*!< Halt TX,                                 offset = 0xA4  */
    __O uint32_t dmasa;           /*!< DMA Software Acknowledge,                offset = 0xA8  */
    __IO uint32_t tcr;            /*!< Transceiver Control Register,            offset = 0xAC  */
    __IO uint32_t de_en;          /*!< Driver Output Enable Register.,          offset = 0xB0  */
    __IO uint32_t re_en;          /*!< Receiver Output Enable Register.,        offset = 0xB4  */
    __IO uint32_t det;            /*!< Driver Output Enable Timing Register.,   offset = 0xB8  */
    __IO uint32_t tat;            /*!< TurnAround Timing Register.,             offset = 0xBC  */
    __IO uint32_t dlf;            /*!< Divisor Latch Fractional Value.,         offset = 0xC0  */
    __IO uint32_t rar;            /*!< Receive Address Register,                offset = 0xC4  */
    __IO uint32_t tar;            /*!< Transmit Address Register,               offset = 0xC8  */
    __IO uint32_t lcr_ext;        /*!< Line Extended Control Register,          offset = 0xCC  */
    uint8_t rsvd_1[36];           /*!< Reserved,                                offset = 0xD0 -0xF0 */
    __I uint32_t cpr;             /*!< Component Parameter Register,            offset = 0xF4  */
    __I uint32_t ucv;             /*!< UART Component Version,                  offset = 0xF8  */
    __I uint32_t ctr;             /*!< Component Type Register,                 offset = 0xFC  */
} uart_regs_t;


/***************************** Structure Definition **************************/

/* UART baud rate definition. */
typedef enum {
	UART_BAUDRATE_300	= 300,
	UART_BAUDRATE_600	= 600,
	UART_BAUDRATE_1200	= 1200,
	UART_BAUDRATE_2400	= 2400,
	UART_BAUDRATE_4800	= 4800,
	UART_BAUDRATE_9600 	= 9600,
	UART_BAUDRATE_14400	= 14400,
	UART_BAUDRATE_19200	= 19200,
	UART_BAUDRATE_38400	= 38400,
	UART_BAUDRATE_57600	= 57600,
	UART_BAUDRATE_115200	= 115200,
	UART_BAUDRATE_230400	= 230400,
	UART_BAUDRATE_380400	= 380400,
	UART_BAUDRATE_460800	= 460800,
	UART_BAUDRATE_921600	= 921600,
	UART_BAUDRATE_1000000	= 1000000,
	UART_BAUDRATE_1500000	= 1500000,
	UART_BAUDRATE_2000000	= 2000000,
	UART_BAUDRATE_3000000	= 3000000,
	UART_BAUDRATE_4000000	= 4000000,
} uart_baudrate_t;

/* This enum defines word length of the UART frame. */
typedef enum {
	UART_WORD_LENGTH_5 = 5,
	UART_WORD_LENGTH_6,
	UART_WORD_LENGTH_7,
	UART_WORD_LENGTH_8,
} uart_word_length_t;

/* This enum defines stop bit of the UART frame. */
typedef enum {
	UART_STOPBITS_1,        /*!< UART frame with 1 stop bit    */
	UART_STOPBITS_1_5,      /*!< UART frame with 1.5 stop bits */
	UART_STOPBITS_2,        /*!< UART frame with 2 stop bits   */
} uart_stopbits_t;

/* This enum defines parity of the UART frame. */
typedef enum {
	UART_PARITY_NONE = 0,
	UART_PARITY_ODD,
	UART_PARITY_EVEN
} uart_parity_t;

/* This struct defines UART configure parameters. */
struct hal_uart_config {
	uart_baudrate_t baudrate;
	uart_word_length_t word_length;
	uart_stopbits_t stopbit;
	uart_parity_t parity;
};


/***************************** Function Declare ******************************/
/** @defgroup UART_Public_Function_Declare Public Function Declare
 *  @{
 */

int hal_uart_init(uart_regs_t *regs, const struct hal_uart_config *config);
void hal_uart_enable_irq(uart_regs_t *regs);
void hal_uart_disable_irq(uart_regs_t *regs);
void hal_uart_putc(uart_regs_t *regs, char c);
int hal_uart_get_string(uart_regs_t *regs, uint8_t *pdata, uint32_t cnt);

#endif
