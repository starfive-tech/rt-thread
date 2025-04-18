/*
 * Copyright (c) 2006-2021, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date               Author       	Notes
 * 2025-04-16         Walker Chen	first version
 */

#include <rthw.h>
#include <rtdevice.h>
#include <interrupt.h>

#include <hal_gpio.h>

#define GPIO_NUM	128

#ifdef RT_USING_PIN

static void sf_pin_mode(struct rt_device *device, rt_base_t pin, rt_uint8_t mode)
{
	switch (mode) {
	case PIN_MODE_OUTPUT:
		hal_gpio_direction_output(pin, GPOUT_LOW);
		break;
	case PIN_MODE_INPUT:
		hal_gpio_direction_input(pin);
		break;
	case PIN_MODE_INPUT_PULLDOWN:
		hal_gpio_set_pull(pin, GPIO_PULL_DOWN);
		hal_gpio_direction_input(pin);
		break;
	case PIN_MODE_INPUT_PULLUP:
		hal_gpio_set_pull(pin, GPIO_PULL_UP);
		hal_gpio_direction_input(pin);
		break;
	case PIN_MODE_OUTPUT_OD:
		hal_gpio_set_pull(pin, GPIO_PULL_DOWN_DISABLED);
		hal_gpio_direction_output(pin, GPOUT_LOW);
		break;
	}
}

static void sf_pin_write(struct rt_device *device, rt_base_t pin, rt_uint8_t value)
{
	hal_gpio_set_value(pin, value);
}

static rt_int8_t sf_pin_read(struct rt_device *device, rt_base_t pin)
{
	gpio_data_t value;

	value = hal_gpio_get_value(pin);
	return (rt_int8_t)value;
}

static rt_err_t sf_pin_attach_irq(struct rt_device *device, rt_base_t pin,
				  rt_uint8_t mode, void (*hdr)(void *args),
				  void *args)
{
	int irqno;
	if (pin >= GPIO_NUM)
		return -RT_ERROR;

	irqno = hal_gpio_to_irq(pin);

	rt_hw_plic_irq_disable(irqno);
	
	hal_set_irq_mode(pin, mode, hdr, args);

	rt_hw_plic_irq_enable(irqno);

	return RT_EOK;
}

static rt_err_t sf_pin_detach_irq(struct rt_device *device, rt_base_t pin)
{
	rt_base_t level = 0;
	int irqno;
	int ret;

	irqno = hal_gpio_to_irq(pin);

	rt_hw_plic_irq_disable(irqno);

	hal_gpio_irq_detach(pin);

	rt_hw_plic_irq_enable(irqno);

	return RT_EOK;
}

static rt_err_t sf_pin_irq_enable(struct rt_device *device,
				  rt_base_t pin, rt_uint8_t enabled)
{
	int irqno = hal_gpio_to_irq(pin);

	rt_hw_plic_irq_disable(irqno);
	hal_gpio_irq_enable(pin, enabled);
	rt_hw_plic_irq_enable(irqno);

	return RT_EOK;
}

static void gpio_irq_handler(int vector, void *param)
{
	hal_gpio_irq_handler(NULL);
}

static int gpio_irq_sys_init_hw(void)
{
	int irqno;

	hal_gpio_irq_init();

	irqno = hal_gpio_to_irq(1);

	rt_hw_interrupt_install(irqno, gpio_irq_handler, NULL, "sys_gpio_irq");
	rt_hw_interrupt_umask(irqno);

	return 0;
}

static const struct rt_pin_ops gpio_ops =
{
	sf_pin_mode,
	sf_pin_write,
	sf_pin_read,
#ifdef BSP_USING_GPIO
	sf_pin_attach_irq,
	sf_pin_detach_irq,
	sf_pin_irq_enable,
#endif
	RT_NULL,
};

int rt_hw_gpio_init(void)
{
	int ret = RT_EOK;

#ifdef BSP_USING_GPIO
	gpio_irq_sys_init_hw();
#endif

	ret = rt_device_pin_register("pin", &gpio_ops, RT_NULL);

	return ret;
}

#endif /* RT_USING_PIN */
