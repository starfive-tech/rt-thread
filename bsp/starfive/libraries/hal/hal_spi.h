/*
 * Copyright (c) 2006-2023, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author      		 Notes
 * 2025-04-25     Walker Chen     	the first version.
 */

#ifndef __HAL_SPI_H__
#define __HAL_SPI_H__

#define SSP_CR0		0x000
#define SSP_CR1		0x004
#define SSP_DR		0x008
#define SSP_SR		0x00C
#define SSP_CPSR	0x010
#define SSP_IMSC	0x014
#define SSP_RIS		0x018
#define SSP_MIS		0x01C
#define SSP_ICR		0x020
#define SSP_DMACR	0x024

/* SSP Control Register 0  - SSP_CR0 */
#define SSP_CR0_SPO		(0x1 << 6)
#define SSP_CR0_SPH		(0x1 << 7)
#define SSP_CR0_BIT_MODE(x)	((x) - 1)
#define SSP_SCR_MIN		(0x00)
#define SSP_SCR_MAX		(0xFF)
#define SSP_SCR_SHFT		8
#define DFLT_CLKRATE		2

/* SSP Control Register 1  - SSP_CR1 */
#define SSP_CR1_MASK_SSE	(0x1 << 1)
#define SSP_CR1_SLAVE		(0x1 << 2)


#define CPSDVR_MIN		0x02
#define CPSDVR_MAX		0xFE
#define SCR_MIN			0x00
#define SCR_MAX			0xFF
#define DFLT_PRESCALE		(0x40)

/* SSP Status Register - SSP_SR */
#define SSP_SR_MASK_TFE		(0x1 << 0) /* Transmit FIFO empty */
#define SSP_SR_MASK_TNF		(0x1 << 1) /* Transmit FIFO not full */
#define SSP_SR_MASK_RNE		(0x1 << 2) /* Receive FIFO not empty */
#define SSP_SR_MASK_RFF		(0x1 << 3) /* Receive FIFO full */
#define SSP_SR_MASK_BSY		(0x1 << 4) /* Busy Flag */

typedef enum spi_role {
	SPI_AS_MASTER = 0,
	SPI_AS_SLAVE
} hal_spi_role_t;

typedef struct spi_clk_params {
	uint8_t cpsdvsr;
	uint8_t scr;
} hal_spi_clk_params_t;

typedef struct hal_spi_config {
	uint32_t max_freq;		/* max bus freq supported */
	uint32_t bits_per_word;

	/*
	 * Clock polarity setting:
	 * cpol = 0: Active high level
	 * cpol = 1: Active low level
	 */
	uint8_t cpol;

	/*
	 * Clock phase setting:
	 * cpha = 0: Sampling data starts at the first clock edge.
	 * cpha = 1: Sampling data starts at the second clock edge.
	 */
	uint8_t cpha;
	hal_spi_role_t spi_role;
} hal_spi_config_t;

typedef struct hal_spi {
	void *base;
	unsigned int clk;		/*module ref clk*/
	//unsigned int fifo_depth;
	//unsigned int dma_tx_request_chanel;
	//unsigned int dma_rx_request_chanel;
	int irq;
	int index;
	hal_spi_config_t spi_config;
	//void *priv;
} hal_spi_t;

/*---------------- Public Function Declare -------------*/
int hal_spi_hw_config(hal_spi_t *spi_handle, hal_spi_config_t *spi_config);
int hal_spi_init(struct hal_spi *spi_handle, int core_clk);
int hal_spi_xfer(hal_spi_t *spi_handle, unsigned int bitlen, const void *dout, void *din);

#endif /* __HAL_SPI_H__ */
