/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2012
 * Altera Corporation <www.altera.com>
 */

#ifndef __CADENCE_QSPI_H__
#define __CADENCE_QSPI_H__

#include <stdbool.h>

#define CQSPI_IS_ADDR(cmd_len)		(cmd_len > 1 ? 1 : 0)

#define CQSPI_NO_DECODER_MAX_CS		4
#define CQSPI_DECODER_MAX_CS		16
#define CQSPI_READ_CAPTURE_MAX_DELAY	16

enum qspi_cs_num_t {
	CS_NUM = 0,
};

struct cadence_spi_plat {
	unsigned int	ref_clk_hz;
	unsigned int	max_hz;
	void		*regbase;
	void		*ahbbase;
	bool		is_decoded_cs;
	uint32_t	fifo_depth;
	uint32_t	fifo_width;
	uint32_t	trigger_address;
	uint32_t	ahbsize;
	bool		use_dac_mode;
	int		read_delay;
	uint32_t	wr_delay;

	/* Flash parameters */
	uint32_t	page_size;
	uint32_t	block_size;
	uint32_t	tshsl_ns;
	uint32_t	tsd2d_ns;
	uint32_t	tchsh_ns;
	uint32_t	tslch_ns;

	/* Transaction protocol parameters. */
	uint8_t		inst_width;
	uint8_t		addr_width;
	uint8_t		data_width;
	bool		dtr;
};

/**
 * enum spi_mem_data_dir - describes the direction of a SPI memory data
 *			   transfer from the controller perspective
 * @SPI_MEM_NO_DATA: no data transferred
 * @SPI_MEM_DATA_IN: data coming from the SPI memory
 * @SPI_MEM_DATA_OUT: data sent the SPI memory
 */
enum spi_mem_data_dir {
	SPI_MEM_NO_DATA,
	SPI_MEM_DATA_IN,
	SPI_MEM_DATA_OUT,
};

struct spi_mem_op {
	struct {
		uint8_t nbytes;
		uint8_t buswidth;
		uint8_t dtr : 1;
		uint16_t opcode;
	} cmd;

	struct {
		uint8_t nbytes;
		uint8_t buswidth;
		uint8_t dtr : 1;
		uint64_t val;
	} addr;

	uint32_t dummy_cycles;

	struct {
		uint8_t buswidth;
		uint8_t dtr : 1;
		enum spi_mem_data_dir dir;
		unsigned int nbytes;
		/* buf.{in,out} must be DMA-able. */
		/*
		union {
			void *in;
			const void *out;
		} buf;
		*/
		void *recv_buf;
		const void *send_buf;
	} data;
};

#define SPI_MEM_OP_CMD(__opcode, __buswidth)			\
	{							\
		.buswidth = __buswidth,				\
		.opcode = __opcode,				\
		.nbytes = 1,					\
	}

#define SPI_MEM_OP_ADDR(__nbytes, __val, __buswidth)		\
	{							\
		.nbytes = __nbytes,				\
		.val = __val,					\
		.buswidth = __buswidth,				\
	}

#define SPI_MEM_OP_NO_ADDR	{ }

#define SPI_MEM_OP_DUMMY(__nbytes, __buswidth)			\
	{							\
		.nbytes = __nbytes,				\
		.buswidth = __buswidth,				\
	}


#define SPI_MEM_OP_DATA_IN(__nbytes, __buf, __buswidth)		\
	{							\
		.dir = SPI_MEM_DATA_IN,				\
		.nbytes = __nbytes,				\
		.recv_buf = __buf,				\
		.buswidth = __buswidth,				\
	}

#define SPI_MEM_OP(__cmd, __addr, __data)			\
	{							\
		.cmd = __cmd,					\
		.addr = __addr,					\
		.data = __data,					\
	}


struct cadence_spi_priv {
	size_t		cmd_len;
	uint8_t		cmd_buf[32];
	size_t		data_len;

	unsigned int	qspi_calibrated_hz;
	unsigned int	qspi_calibrated_cs;
	unsigned int	previous_hz;
};

/* Functions call declaration */
void cadence_qspi_apb_controller_init(struct cadence_spi_plat *plat);
int cadence_spi_set_speed(struct cadence_spi_plat *plat, unsigned int hz);
void cadence_spi_set_mode(struct cadence_spi_plat *plat, unsigned char mode);
int cadence_spi_xfer(struct cadence_spi_plat *plat, const struct spi_mem_op *op);

#endif /* __CADENCE_QSPI_H__ */
