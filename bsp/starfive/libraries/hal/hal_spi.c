/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-04-27         Walker Chen	first version
 */

#include <stdio.h>
#include <string.h>
#include <riscv_io.h>

#include "hal_soc.h"
#include "hal_spi.h"

static hal_spi_clk_params_t clk_params;

static void ssp_enable(struct hal_spi *spi_handle, int enable)
{
	uint16_t val = 0;

	val = sys_readw(spi_handle->base + SSP_CR1);
	if (enable)
		val |= SSP_CR1_MASK_SSE;
	else
		val &= ~SSP_CR1_MASK_SSE;
	sys_writew(val, spi_handle->base + SSP_CR1);
}

static int calculate_effective_freq(hal_spi_t *spi_handle, int freq)
{
	/* Lets calculate the frequency parameters */
	uint16_t cpsdvsr = 2;
	uint16_t scr = 0;
	int freq_found = 0;
	uint32_t rate;
	uint32_t max_tclk, min_tclk;

	/* get SSPCLK */
	rate = spi_handle->clk;
	max_tclk = (rate / (CPSDVR_MIN * (1 + SCR_MIN)));
	min_tclk = (rate / (CPSDVR_MAX * (1 + SCR_MAX)));

	if ((freq <= max_tclk) && (freq >= min_tclk)) {
		while (cpsdvsr <= CPSDVR_MAX && !freq_found) {
			while (scr <= SCR_MAX && !freq_found) {
				if ((rate /(cpsdvsr * (1 + scr))) > freq)
					scr += 1;
				else {
				/*
				 * This bool is made true when
				 * effective frequency >= target frequency is found
				 */
					freq_found = 1;
					if ((rate /(cpsdvsr * (1 + scr))) != freq) {
						if (scr == SCR_MIN) {
							cpsdvsr -= 2;
							scr = SCR_MAX;
						} else
							scr -= 1;
					}
				}
			}

			if (!freq_found) {
				cpsdvsr += 2;
				scr = SCR_MIN;
			}
		}

		if (cpsdvsr != 0) {
			clk_params.cpsdvsr = (uint8_t) (cpsdvsr & 0xFF);
			clk_params.scr = (uint8_t) (scr & 0xFF);
			//printf("cpsdvsr=%d, scr=%d\n", clk_params.cpsdvsr, clk_params.scr);
		}
	} else {
		return -1;
	}

	return 0;
}

int hal_spi_hw_config(hal_spi_t *spi_handle, hal_spi_config_t *spi_config)
{
	uint16_t val = 0;
	int ret = 0;

	/* First disable spi, then do the configuration as follows */
	ssp_enable(spi_handle, 0);

	/* Setting data size */
	val = SSP_CR0_BIT_MODE(spi_config->bits_per_word);

	/* Setting CPOL */
	if (spi_config->cpol == 1)
		val |= SSP_CR0_SPO;

	/* Setting CPHA */
	if (spi_config->cpha == 1)
		val |= SSP_CR0_SPH;

	/* Setting clock frequency */
	// spi_config->max_freq = (spi_handle->clk/20);
	//printf("spi_config->max_freq = %d\n", spi_config->max_freq);
	ret = calculate_effective_freq(spi_handle, spi_config->max_freq);
	if (ret < 0)
		printf("spi calculate_effective_freq failed\n");
	val |= (clk_params.scr << SSP_SCR_SHFT);

	sys_writew(val, spi_handle->base + SSP_CR0);
	sys_writew(clk_params.cpsdvsr, spi_handle->base + SSP_CPSR);

	/* mask all interrupt */
	sys_writew(0, spi_handle->base + SSP_IMSC);

	/* Setting master or slave mode */
	val = sys_readw(spi_handle->base + SSP_CR1);
	if (spi_config->spi_role == SPI_AS_SLAVE)
		val |= SSP_CR1_SLAVE;
	else
		val &= ~SSP_CR1_SLAVE;
	sys_writew(val, spi_handle->base + SSP_CR1);

	/* After the above configuration, re enable spi hardware */
	ssp_enable(spi_handle, 1);
	return ret;
}

int hal_spi_xfer(hal_spi_t *spi_handle, unsigned int bitlen,
		 const void *dout, void *din)
{
	struct hal_spi_config spi_cfg = spi_handle->spi_config;
	uint32_t len_tx = 0, len_rx = 0, len;
	const uint8_t *txp = dout;
	uint8_t *rxp = din, value;

	/* doesn't support non-multiple-of-8 bit transfers */
	if (bitlen % 8) {
		/* Errors always terminate an ongoing transfer */
		return -1;
	}

	len = bitlen / 8;
	//printf(">>>>>>>>>>>>>>hal_spi_xfer, len=%d\n", len);

	ssp_enable(spi_handle, 1);

	while (len_tx < len) {
		if (sys_readw(spi_handle->base + SSP_SR) & SSP_SR_MASK_TNF) {
			value = txp ? *txp++ : 0;
			sys_writew(value, spi_handle->base + SSP_DR);
			len_tx++;
		}

		if (sys_readw(spi_handle->base + SSP_SR) & SSP_SR_MASK_RNE) {
			value = sys_readw(spi_handle->base + SSP_DR);
			if (rxp)
				*rxp++ = value;
			len_rx++;
		}
	}

	while (len_rx < len_tx) {
		if (sys_readw(spi_handle->base + SSP_SR) & SSP_SR_MASK_RNE) {
			value = sys_readw(spi_handle->base + SSP_DR);
			if (rxp)
				*rxp++ = value;
			len_rx++;
		}
	}
}

int hal_spi_init(struct hal_spi *spi_handle, int core_clk)
{
	spi_handle->clk = core_clk;
}

