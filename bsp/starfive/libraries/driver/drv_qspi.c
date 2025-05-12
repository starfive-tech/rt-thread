/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 */

#include <rtthread.h>
#include <rtdevice.h>

#include "drv_qspi.h"

#define BSP_SPI_MAX_HZ	50000000 /* Support Max 50Mhz */
#define QSPI_BUS_NAME	"qspi"
#define QSPI_BUS_DEVICE0_NAME	"qspi.0"

static struct stf_qspi_bus qspi_obj;

static void drv_spi_cs(uint32_t cs_num, uint8_t up_down)
{
	rt_pin_mode(cs_num, PIN_MODE_OUTPUT);

	if (up_down)
		rt_pin_write(cs_num, PIN_HIGH);
	else
		rt_pin_write(cs_num, PIN_LOW);
}

static rt_err_t spi_configure(struct rt_spi_device *device,
			      struct rt_spi_configuration *cfg)
{
	rt_err_t ret = RT_EOK;
	RT_ASSERT(cfg != RT_NULL);
	RT_ASSERT(device != RT_NULL);

	struct stf_qspi_bus *qspi = RT_NULL;

	//rt_kprintf("spi configure mode:%x, clk:%d\n", cfg->mode, cfg->max_hz);
	/* trans cfg to hal cfg */
	qspi = (struct stf_qspi_bus *)(device->parent.user_data);

	/* set spi mode */
	cadence_spi_set_mode(qspi->plat, cfg->mode);

	cadence_qspi_apb_controller_init(qspi->plat);

	/* set spi speed */
	ret = cadence_spi_set_speed(qspi->plat, cfg->max_hz);
	if (ret) {
		rt_kprintf("failed to set spi clock: %d\n", cfg->max_hz);
		return -RT_EIO;
	}

	return RT_EOK;
}

static rt_ssize_t spi_xfer(struct rt_spi_device *device, struct rt_spi_message *message)
{
	struct rt_qspi_message *qspi_message = (struct rt_qspi_message *)message;
	int ret = 0;
	rt_ssize_t ret_length = 0;
	static struct spi_mem_op op = {0};
	struct stf_qspi_bus *qspi = RT_NULL;

	RT_ASSERT(device != RT_NULL);
	RT_ASSERT(device->bus != RT_NULL);
	RT_ASSERT(device->parent.user_data != RT_NULL);

	qspi = (struct stf_qspi_bus *)(device->parent.user_data);

	/* cmd field */
	if (qspi_message->instruction.qspi_lines == 0)
		op.cmd.nbytes = 0;
	else
		op.cmd.nbytes = 1;
	op.cmd.buswidth = qspi_message->instruction.qspi_lines;
	op.cmd.dtr = 0;
	op.cmd.opcode = qspi_message->instruction.content;

	/* addr field */
	op.addr.nbytes = qspi_message->address.size/8;
	op.addr.buswidth = qspi_message->address.qspi_lines;
	op.addr.dtr = 0;
	op.addr.val = qspi_message->address.content;

	/* dummy field */
	op.dummy_cycles = qspi_message->dummy_cycles;

	/* data field */
	op.data.buswidth = qspi_message->qspi_data_lines;
	op.data.dtr = 0;
	op.data.nbytes = message->length;
	op.data.recv_buf = message->recv_buf;
	op.data.send_buf = message->send_buf;

	//rt_kprintf("cmd.nbytes=%d, cmd.buswidth=%d, cmd.opcode=0x%x, addr.nbytes=%d, addr.buswidth=%d, addr=0x%x, data.lines=%d, data.nbytes=%d\n", op.cmd.nbytes, op.cmd.buswidth, op.cmd.opcode, op.addr.nbytes, op.addr.buswidth, op.addr.val, op.data.buswidth, op.data.nbytes);

	ret = cadence_spi_xfer(qspi->plat, &op);
	if (ret == RT_EOK)
		ret_length = (message->length > 0) ? message->length : 1;
	else
		ret_length = 0;
	
	return ret_length;
}

/**
 * Attach a spi device on bus, this function must be used after initialization.
 */
rt_err_t rt_qspi_bus_attach_device(const char *bus_name, const char *device_name,
				   rt_uint8_t data_line_width,
				   void (*enter_qspi_mode)(),
				   void (*exit_qspi_mode)())
{
	rt_err_t ret = RT_EOK;
	struct stf_qspi_bus *qspi = RT_NULL;
	struct rt_qspi_device *qspi_device = RT_NULL;

	RT_ASSERT(data_line_width == 1 || data_line_width == 2 || data_line_width == 4);

	qspi_device = (struct rt_qspi_device *)rt_malloc(sizeof(struct rt_qspi_device));
	RT_ASSERT(qspi_device != RT_NULL);

	if (!rt_strcmp(bus_name, QSPI_BUS_NAME))
		qspi = &qspi_obj;
	else
		return -RT_EIO;

	qspi_device->enter_qspi_mode = enter_qspi_mode;
	qspi_device->exit_qspi_mode = exit_qspi_mode;
	qspi_device->config.qspi_dl_width = data_line_width;

	ret = rt_spi_bus_attach_device(&qspi_device->parent, device_name,
					bus_name, qspi);
	//rt_kprintf("rt_qspi_bus_attach_device ret=%d\n", ret);
	return ret;
}

static const struct rt_spi_ops qspi_ops =
{
	.configure = spi_configure,
	.xfer = spi_xfer,
};

int rt_hw_qspi_bus_init(void)
{
	rt_err_t ret = RT_EOK;
	struct cadence_spi_plat *qspi_plat = RT_NULL;

	qspi_plat = (struct cadence_spi_plat *)rt_malloc(sizeof(struct cadence_spi_plat));
	RT_ASSERT(qspi_plat != RT_NULL);

	qspi_obj.bus_name = "qspi";
	qspi_obj.plat = qspi_plat;
	qspi_plat_init(&qspi_obj);
	//cadence_qspi_apb_controller_init(qspi_plat);

	qspi_obj.qspi_device.parent.user_data = (void *)&qspi_obj;

	ret = rt_qspi_bus_register(&qspi_obj.qspi_device,
				   qspi_obj.bus_name,
				   &qspi_ops);
	if (ret == RT_EOK)
		rt_kprintf("%s register success\n", qspi_obj.bus_name);
	else {
		rt_kprintf("%s register failed, status=%d\n", qspi_obj.bus_name, ret);
		return ret;
	}

	rt_qspi_bus_attach_device(QSPI_BUS_NAME, QSPI_BUS_DEVICE0_NAME, 4, RT_NULL, RT_NULL);

	return ret;
}
