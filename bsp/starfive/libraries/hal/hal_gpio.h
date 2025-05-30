
#ifndef __HAL_GPIO_H__
#define __HAL_GPIO_H__


#define GPI_NONE		255

#define GPOUT_HIGH		1
#define GPOUT_LOW		0

#define GPOEN_ENABLE		0
#define	GPOEN_DISABLE		1

enum { HAL_GPIO_NUM = 64, };

struct gpio_irq {
	void *arg;
	void (*irq_cb)(void *param);
	int mode;
};

typedef enum {
	IRQ_MODE_RISING	= 0x00,
	IRQ_MODE_FALLING = 0x01,
	IRQ_MODE_RISING_FALLING = 0x02,
	IRQ_MODE_HIGH_LEVEL = 0x03,
	IRQ_MODE_LOW_LEVEL = 0x04,
} gpio_interrupt_mode_t;

typedef enum {
	GPIO_DRIVING_LEVEL0    = 0,        /**< Defines GPIO driving current as level0.  */
	GPIO_DRIVING_LEVEL1    = 1,        /**< Defines GPIO driving current as level1.  */
	GPIO_DRIVING_LEVEL2    = 2,        /**< Defines GPIO driving current as level2. */
	GPIO_DRIVING_LEVEL3    = 3         /**< Defines GPIO driving current as level3. */
} gpio_driving_level_t;

typedef enum {
	GPIO_PULL_DOWN_DISABLED = 0,	/* Defines GPIO pull up and pull down disable. */
	GPIO_PULL_UP		= 1,	/* Defines GPIO is pull up state. */
	GPIO_PULL_DOWN		= 2,	/* Defines GPIO is pull down state. */
} gpio_pull_status_t;

/** This enum defines the GPIO direction. */
typedef enum {
	GPIO_LINE_DIRECTION_OUT	= 0,	/* GPIO output direction. */
	GPIO_LINE_DIRECTION_IN	= 1	/* GPIO input direction. */
} gpio_direction_t;

/** This enum defines the data type of GPIO. */
typedef enum {
	GPIO_DATA_LOW  = 0,		/* GPIO data low. */
	GPIO_DATA_HIGH = 1		/* GPIO data high. */
} gpio_data_t;


/** GPIO Public Function Declare */
void hal_set_gpiomux(unsigned int pin, unsigned int din,
		     unsigned int dout, unsigned int doen);
int hal_gpio_get_direction(int gpio);
int hal_gpio_set_value(int gpio, uint8_t value);
int hal_gpio_get_value(int gpio);
void hal_gpio_direction_input(int gpio);
int hal_gpio_direction_output(int gpio, int value);
void hal_gpio_set_pull(int gpio, gpio_pull_status_t pull);
void hal_gpio_input_enable(int gpio);
void hal_gpio_input_disable(int gpio);
void hal_gpio_set_schmitt(int gpio, int enable);
void hal_gpio_slew_rate_enable(int gpio, int enable);
int hal_gpio_set_drive_level(int gpio, gpio_driving_level_t level);
int hal_gpio_get_drive_level(int gpio, gpio_driving_level_t *level);
int hal_gpio_to_irq(int gpio);
void hal_set_irq_mode(int pin, unsigned char mode, void (*hdr)(void *args), void *args);
void hal_gpio_irq_detach(int gpio);
int hal_gpio_irq_enable(int gpio, unsigned char enabled);
void hal_gpio_irq_init(void);
void hal_gpio_irq_handler(void *param);

#endif /* __HAL_GPIO_H__ */
