
#include <rthw.h>
#include <rtdevice.h>
#include <rtthread.h>
#include <riscv_io.h>

#include "board.h"
#include "hal_uart.h"
#include "drv_uart.h"

struct uart_config uart_config[6];

/*
 * UART interface
 */
static rt_err_t _uart_configure(struct rt_serial_device *serial,
				struct serial_configure *cfg)
{
	struct uart_8250_data *uart = RT_NULL;
	struct hal_uart_config uart_cfg;

	uart = (struct uart_8250_data *)serial->parent.user_data;
	uart_regs_t *regs = (uart_regs_t *)uart->remap_base;

	if (cfg->stop_bits == STOP_BITS_1)
		uart_cfg.stopbit = UART_STOPBITS_1;
	else if (cfg->stop_bits == STOP_BITS_2)
		uart_cfg.stopbit = UART_STOPBITS_2;
	else
		rt_kprintf("Other STOP_BITS are not supported\n");

	if (cfg->parity == PARITY_ODD)
		uart_cfg.parity = UART_PARITY_ODD;
	else if (cfg->parity == PARITY_EVEN)
		uart_cfg.parity = UART_PARITY_EVEN;
	else
		uart_cfg.parity = UART_PARITY_NONE;

	uart_cfg.baudrate = cfg->baud_rate;
	uart_cfg.word_length = cfg->data_bits;

	hal_uart_init(regs, &uart_cfg);

	return RT_EOK;
}

static rt_err_t _uart_control(struct rt_serial_device *serial, int cmd, void *arg)
{
	struct uart_8250_data *uart = RT_NULL;

	uart = (struct uart_8250_data *)serial->parent.user_data;
	uart_regs_t *regs = (uart_regs_t *)uart->remap_base;

	switch (cmd) {
	case RT_DEVICE_CTRL_CLR_INT:
		if ((size_t)arg == RT_DEVICE_FLAG_INT_RX)
			hal_uart_disable_irq(regs);
		break;

	case RT_DEVICE_CTRL_SET_INT:
		if ((size_t)arg == RT_DEVICE_FLAG_INT_RX)
			hal_uart_enable_irq(regs);
		break;
	}

	return RT_EOK;
}

static int _uart_putc(struct rt_serial_device *serial, char c)
{
	struct uart_8250_data *uart = RT_NULL;

	RT_ASSERT(serial != RT_NULL);
	uart = (struct uart_8250_data *)serial->parent.user_data;
	uart_regs_t *regs = (uart_regs_t *)uart->remap_base;

	hal_uart_putc(regs, c);
	return 1;
}

static int _uart_getc(struct rt_serial_device *serial)
{
	struct uart_8250_data *uart = RT_NULL;
	volatile uint32_t lsr;
	rt_uint8_t c = 0;
	int ret = -1;

	RT_ASSERT(serial != RT_NULL);
	uart = (struct uart_8250_data *)serial->parent.user_data;
	uart_regs_t *regs = (uart_regs_t *)uart->remap_base;

	ret = hal_uart_get_string(regs, &c, 1);
	if (ret <= 0)
		return -1;
	else {
		ret = c;
		return ret;
	}
}

const struct rt_uart_ops _uart_ops = {
	_uart_configure,
	_uart_control,
	_uart_putc,
	_uart_getc,
	// TODO: add DMA support
	RT_NULL};

/**
 * this function will called when uart interrupt occur!
 */
static void rt_hw_uart_isr(int irqno, void *param)
{
	rt_ubase_t level = rt_hw_interrupt_disable();
	struct rt_serial_device *serial = (struct rt_serial_device *)param;

	rt_hw_serial_isr(serial, RT_SERIAL_EVENT_RX_IND);
	rt_hw_interrupt_enable(level);
}

static void uart_init(struct uart_config *uart_cfg, const char *name)
{
	struct rt_serial_device *serial;
	struct uart_8250_data *uart = uart_cfg->priv;
	struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;

#ifdef RT_USING_SMART
	uart->remap_base = rt_ioremap(uart->hw_base, 4096);
#endif
	serial = &uart_cfg->serial;
	serial->ops = &_uart_ops;
	serial->config = config;
	serial->config.baud_rate = uart->uart8250_baudrate;
	rt_hw_serial_register(serial, name,
			RT_DEVICE_FLAG_STREAM | RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_INT_RX,
			uart);
	rt_hw_interrupt_install(uart->irqno, rt_hw_uart_isr, serial, name);
	rt_hw_interrupt_umask(uart->irqno);
}

/* register non-console serial port */
int rt_hw_uart_init(void)
{
	char name[] = "uart0";
	struct uart_config *config;
	struct uart_8250_data *uart;
	int i;

	for (i = 0; i < get_uart_config_num(); i++) {
		config = &uart_config[i];
		uart = get_uart_config(i);
		if (uart->is_console)
			continue;

		config->priv = uart;
		name[4] = uart->index + '0';
		uart_init(config, name);
	}
	return 0;
}

int rt_console_uart_init(void)
{
	struct uart_config *config;
	struct uart_8250_data *uart;
	int i;

	for (i = 0; i < get_uart_config_num(); i++) {
		config = &uart_config[i];
		uart = get_uart_config(i);
		if (uart->is_console) {
			config->priv = uart;
			uart_init(config, RT_CONSOLE_DEVICE_NAME);
			break;
		}
	}

	return 0;
}
