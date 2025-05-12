
#include <rthw.h>
#include <rtthread.h>
#include <rtdevice.h>

#include "drv_uart.h"
#include "encoding.h"
#include "sbi.h"
#if defined(BSP_USING_GMAC)
#include "hal_gmac.h"
#endif

#include "hal_gpio.h"

#if defined(BSP_USING_CAN)
#include "hal_can.h"
#endif

struct uart_pin {
	char id;
	char tx_pins;
	char rx_pins;
	char cts_pin;
	char rts_pin;
	char tx_select;
	char rx_select;
	char cts_select;
	char rts_select;
};

static struct uart_pin uart_pins_array[] = {
/*
	{
		.id = 1,
		.tx_pins = 52,
		.rx_pins = 53,
		.cts_pin = 56,
		.rts_pin = 55,
		.tx_select = 68,	//dout
		.rx_select = 55,	//din
		.cts_select = 54,
		.rts_select = 67,
	},
	{
		.id = 3,
		.tx_pins = 52,
		.rx_pins = 53,
		.tx_select = 85,
		.rx_select = 68,
	},
	{
		.id = 4,
		.tx_pins = 52,
		.rx_pins = 53,
		.tx_select = 92,
		.rx_select = 75,
	},
*/
	{
		.id = 5,
		.tx_pins = 52,
		.rx_pins = 53,
		.tx_select = 99,
		.rx_select = 82,
	},
};

static struct uart_8250_data uart_config[] = {
	{ /* uart1 is used for testing */
		.hw_base = 0x10010000,
		.remap_base = (void *)0x10010000,
		.irqno = 33,
		.uart8250_in_freq = 24000000,
		.uart8250_baudrate = 115200,
		.uart8250_reg_width = 4,
		.uart8250_reg_shift = 2,
		.index = 1,
		.is_console = 0,
		.pinctrl = 1,
	},
	{/* uart2 */
		.hw_base = 0x10020000,
		.remap_base = (void *)0x10020000,
		.irqno = 34,
		.uart8250_in_freq = 24000000,
		.uart8250_baudrate = 115200,
		.uart8250_reg_width = 4,
		.uart8250_reg_shift = 2,
		.index = 2,
		.is_console = 1,	//use as console
		.pinctrl = 0,
	},
	{/* uart3 */
		.hw_base = 0x12000000,
		.remap_base = (void *)0x12000000,
		.irqno = 45,
		.uart8250_in_freq = 59400000,
		.uart8250_baudrate = 115200,
		.uart8250_reg_width = 4,
		.uart8250_reg_shift = 2,
		.index = 3,
		.is_console = 0,
		.pinctrl = 1,
	},
	{/* uart4 */
		.hw_base = 0x12010000,
		.remap_base = (void *)0x12010000,
		.irqno = 46,
		.uart8250_in_freq = 59400000,
		.uart8250_baudrate = 115200,
		.uart8250_reg_width = 4,
		.uart8250_reg_shift = 2,
		.index = 4,
		.is_console = 0,
		.pinctrl = 1,
	},
	{/* uart5 */
		.hw_base = 0x12020000,
		.remap_base = (void *)0x12020000,
		.irqno = 47,
		.uart8250_in_freq = 59400000,
		.uart8250_baudrate = 115200,
		.uart8250_reg_width = 4,
		.uart8250_reg_shift = 2,
		.index = 5,
		.is_console = 0,
		.pinctrl = 1,
	},
};

#if defined(BSP_USING_GMAC)
static struct phy_dts_config phy_dts[] = {
	{
		.rgmii_sw_dr_2 = 0x0,
		.rgmii_sw_dr = 0x3,
		.rgmii_sw_dr_rxc = 0x6,
		.tx_delay_sel_fe = 5,
#ifdef BSP_USING_DEVKITS
		.tx_delay_sel = 0xb,
#else
		.tx_delay_sel = 0xa,
#endif
		.rxc_dly_en = 0,
		.rx_delay_sel = 0xa,
		.tx_inverted_10 = 0x1,
		.tx_inverted_100 = 0x1,
		.tx_inverted_1000 = 0x1,
		.disable_llp = 0,
	},
	{
		.rgmii_sw_dr_2 = 0x0,
		.rgmii_sw_dr = 0x3,
#ifdef BSP_USING_DEVKITS
		.rgmii_sw_dr_rxc = 0x7,
#else
		.rgmii_sw_dr_rxc = 0x6,
#endif
		.tx_delay_sel_fe = 5,
		.tx_delay_sel = 0x0,
		.rxc_dly_en = 0,
		.rx_delay_sel = 0x2,
		.tx_inverted_10 = 0x1,
		.tx_inverted_100 = 0x1,
		.tx_inverted_1000 = 0,
		.disable_llp = 0,
	}
};

void gmac_set_board_config(gmac_handle_t *gmac)
{
    memcpy(&gmac->phy_config, &phy_dts[gmac->id], sizeof(struct phy_dts_config));
}
#endif
/*
 * UART Initiation
 */
int get_uart_config_num()
{
	return sizeof(uart_config)/sizeof(uart_config[0]);
}

struct uart_8250_data *get_uart_config(int i)
{
	return &uart_config[i];
}

void uart_set_pinctrl(int id)
{
	/* setting pinmux for uart1  */
/*
	jh7110_set_gpiomux(uart_pins_array[0].tx_pins, GPI_NONE,
			   uart_pins_array[0].tx_select, GPOEN_ENABLE);

	jh7110_set_gpiomux(uart_pins_array[0].rx_pins, uart_pins_array[0].rx_select,
			   GPOUT_LOW, GPOEN_DISABLE);

	jh7110_set_gpiomux(uart_pins_array[0].rts_pin, GPI_NONE,
			   uart_pins_array[0].rts_select, GPOEN_ENABLE);

	jh7110_set_gpiomux(uart_pins_array[0].cts_pin, uart_pins_array[0].cts_select,
			   GPOUT_LOW, GPOEN_DISABLE);
*/

	/* setting pinmux for uart5 */
	hal_set_gpiomux(uart_pins_array[0].tx_pins, GPI_NONE,
			   uart_pins_array[0].tx_select, GPOEN_ENABLE);

	hal_set_gpiomux(uart_pins_array[0].rx_pins, uart_pins_array[0].rx_select,
			   GPOUT_LOW, GPOEN_DISABLE);
}

#if defined(BSP_USING_PCIE)
int get_pcie_reset_gpio(int i)
{
	if (i == 0)
		return 26;
	else
		return 28;
}
#endif


#ifdef BSP_USING_CAN
struct can_pin {
	char tx_pins;
	char rx_pins;
	char stb_pins;
	char tx_select;
	char stb_select;
	char rx_select;
};

static struct can_pin can_pins_array[] = {
	{
		.tx_pins = 25,
		.rx_pins = 26,
		.stb_pins = 28,
		.tx_select = 0x6,
		.stb_select = 0x3,
		.rx_select = 1,
	},
	{
		.tx_pins = 25,
		.rx_pins = 26,
		.stb_pins = 28,
		.tx_select = 0x32,
		.stb_select = 0x2f,
		.rx_select = 0x26,
	}
};

static void can_set_pinctrl(int id)
{
	hal_set_gpiomux(can_pins_array[id].tx_pins, GPI_NONE,
			can_pins_array[id].tx_select, GPOEN_ENABLE);

	hal_set_gpiomux(can_pins_array[id].stb_pins, GPI_NONE,
			can_pins_array[id].stb_select, GPOEN_ENABLE);

	hal_set_gpiomux(can_pins_array[id].rx_pins,
			can_pins_array[id].rx_select,
			GPOUT_LOW, GPOEN_DISABLE);
}

void can_set_board_config(struct hal_canfd *can_handle)
{
	can_set_pinctrl(can_handle->index);
	can_handle->cfg.is_canfd = 0;
}
#endif

#ifdef BSP_USING_I2C

/* i2c0 config */
#define GPI_SYS_I2C0_CLK	9
#define GPI_SYS_I2C0_DATA	10
#define GPOEN_SYS_I2C0_CLK	5
#define GPOEN_SYS_I2C0_DATA	6

/* i2c1 config */
#define GPI_SYS_I2C1_CLK	39
#define GPI_SYS_I2C1_DATA	40
#define GPOEN_SYS_I2C1_CLK	17
#define GPOEN_SYS_I2C1_DATA	18

/* i2c5 config */
#define GPI_SYS_I2C5_CLK	79
#define GPI_SYS_I2C5_DATA	80
#define GPOEN_SYS_I2C5_CLK	42
#define GPOEN_SYS_I2C5_DATA	43

struct i2c_pin {
	char scl_pin;
	char sda_pin;
	char clk_select;
	char data_select;
	char doen_clk;
	char doen_data;
};

static struct i2c_pin i2c_pins_array[] = {
	// i2c0
	{
		.scl_pin = 57,
		.sda_pin = 58,
		.clk_select = GPI_SYS_I2C0_CLK,
		.data_select = GPI_SYS_I2C0_DATA,
		.doen_clk = GPOEN_SYS_I2C0_CLK,
		.doen_data = GPOEN_SYS_I2C0_DATA,
	},
/*
	// i2c1
	{
		.scl_pin = 42,
		.sda_pin = 43,
		.clk_select = GPI_SYS_I2C1_CLK,
		.data_select = GPI_SYS_I2C1_DATA,
		.doen_clk = GPOEN_SYS_I2C1_CLK,
		.doen_data = GPOEN_SYS_I2C1_DATA,
	}

	// i2c5
	{
		.scl_pin = 19,
		.sda_pin = 20,
		.clk_select = GPI_SYS_I2C5_CLK,
		.data_select = GPI_SYS_I2C5_DATA,
		.doen_clk = GPOEN_SYS_I2C5_CLK,
		.doen_data = GPOEN_SYS_I2C5_DATA,
	},
*/
};

void i2c_set_pinctrl(int id)
{
	hal_set_gpiomux(i2c_pins_array[id].scl_pin, i2c_pins_array[id].clk_select,
			GPOUT_LOW, i2c_pins_array[id].doen_clk);

	hal_set_gpiomux(i2c_pins_array[id].sda_pin, i2c_pins_array[id].data_select,
			GPOUT_LOW, i2c_pins_array[id].doen_data);
}
#endif

#ifdef BSP_USING_SPI
/* spi0 function config */
#define GPI_SYS_SPI0_RXD	28
#define GPOUT_SYS_SPI0_TXD	32
#define GPI_SYS_SPI0_CLK	26
#define GPOUT_SYS_SPI0_CLK	30
#define GPI_SYS_SPI0_FSS	27
#define GPOUT_SYS_SPI0_FSS	31

/* spi1 function config */
#define GPI_SYS_SPI1_RXD	58
#define GPOUT_SYS_SPI1_TXD	75
#define GPI_SYS_SPI1_CLK	56
#define GPOUT_SYS_SPI1_CLK	73
#define GPI_SYS_SPI1_FSS	57
#define GPOUT_SYS_SPI1_FSS	74

struct spi_pin {
	unsigned int mosi_pin;
	unsigned int miso_pin;
	unsigned int sclk_pin;
	unsigned int cs_pin;
};

static struct spi_pin spi_pins_array[] = {
	// spi0
	{
		.mosi_pin = 52,
		.miso_pin = 53,
		.sclk_pin = 48,
		.cs_pin = 49,
	},
};

void spi_set_pinctrl(int id)
{
	hal_set_gpiomux(spi_pins_array[id].mosi_pin, GPI_NONE,
			GPOUT_SYS_SPI0_TXD, GPOEN_ENABLE);

	hal_set_gpiomux(spi_pins_array[id].miso_pin, GPI_SYS_SPI0_RXD,
			GPOUT_LOW, GPOEN_DISABLE);

	hal_set_gpiomux(spi_pins_array[id].sclk_pin, GPI_SYS_SPI0_CLK,
			GPOUT_SYS_SPI0_CLK, GPOEN_ENABLE);

	hal_set_gpiomux(spi_pins_array[id].cs_pin, GPI_SYS_SPI0_FSS,
			GPOUT_SYS_SPI0_FSS, GPOEN_ENABLE);
}

unsigned int spi_get_chipselect_number(int id)
{
	unsigned int cs_num;

	cs_num = spi_pins_array[id].cs_pin;
	return cs_num;
}
#endif

#if defined(BSP_USING_PWM)
#define PWM_CHANNEL0_PIN	46
#define GPOUT_SYS_PWM_CHANNEL0	24
#define GPOEN_SYS_PWM0_CHANNEL0	9

void pwm_set_pinctrl(void)
{
	hal_set_gpiomux(PWM_CHANNEL0_PIN, GPI_NONE,
			GPOUT_SYS_PWM_CHANNEL0, GPOEN_SYS_PWM0_CHANNEL0);
}
#endif

void *get_rpmsg_sharemem_base()
{
	return (void *)0x6e400000;
}

unsigned long get_heap_base(void)
{
	return 0x6f000000;
}

unsigned long get_heap_size(void)
{
	return 16 * 1024 * 1024;
}

#ifdef BSP_USING_RPMSG_LITE
void *get_rpmsg_mbox_base()
{
	return (void *)0x6e402000;
}

void *get_rpmsg_base(void)
{
	return (void *)0x6e404000;
}
#endif

