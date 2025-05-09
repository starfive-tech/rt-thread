/*
 * Copyright (c) 2006-2018, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <stdio.h>

/*
 * 程序清单：这是一个 SPI 设备使用例程
 * 例程导出了 spi_w25q_sample 命令到控制终端
 * 命令调用格式：spi_w25q_sample spi10
 * 命令解释：命令第二个参数是要使用的SPI设备名称，为空则使用默认的SPI设备
 * 程序功能：通过SPI设备读取 w25q 的 ID 数据
 * Testing on VisionFive2 board with Waveshare W25Q128 flash.
*/

#define W25Q_SPI_DEVICE_NAME     "spi00"
#define IDCODE_LEN	3
#define CMD_W25_SE	0x20	/* Sector (4K) Erase */
#define CMD_W25_BE	0xd8	/* Block (64K) Erase */
#define CMD_PAGE_PROGRAM	0x02    /* Page Program */
#define CMD_WRITE_ENABLE	0x06 /* Write Enable */
#define CMD_WRITE_DISABLE	0x04    /* Write Disable */
#define CMD_READ_ARRAY_FAST	0x0B
#define CONFIG_SYS_TIMEOUT	12000000
#define SPI_FLASH_PAGE_ERASE_TIMEOUT	(5 * CONFIG_SYS_TIMEOUT)
#define SPI_FLASH_PROG_TIMEOUT	(2 * CONFIG_SYS_TIMEOUT)
#define CMD_READ_STATUS		0x05    /* Read Status Register */
#define STATUS_WIP		0x01
#define FLASH_ENABLE		0x02

#define min(a,b)		((a) < (b) ? (a) : (b))

static uint8_t tx_buf[4096];
static uint8_t rx_buf[4096];

int flash_cmd_status_poll_enable(struct rt_spi_device *spi_dev, unsigned long timeout)
{
    int ret;
    uint8_t status;
    uint32_t status_tmp = 0;
    uint32_t timebase = 0;
    uint8_t cmd = CMD_READ_STATUS;
    uint8_t poll_bit = FLASH_ENABLE; 

    do {
	// CQSPI_STIG_READ
        ret = rt_spi_send_then_recv(spi_dev, &cmd, 1, &status, 1);
        if (ret)
            return ret;
	//printf("read status = 0x%x\r\n", status);
        if ((status & poll_bit) == 0x2)
            break;
        timebase++;
    } while (timebase < timeout);

    return 0;
}

int flash_cmd_is_completed(struct rt_spi_device *spi_dev, unsigned long timeout)
{
	int ret;
	uint8_t status;
	uint32_t status_tmp = 0;
	uint32_t timebase = 0;
	uint8_t cmd = CMD_READ_STATUS;
	uint8_t poll_bit = STATUS_WIP;

    do {
	// CQSPI_STIG_READ
	ret = rt_spi_send_then_recv(spi_dev, &cmd, 1, &status, 1);
        if (ret)
            return ret;
	//printf("poll cmd status = 0x%x\r\n", status);
        if ((status & poll_bit) == 0)
            break;
        timebase++;
    } while (timebase < timeout);

    if ((status & poll_bit) == 0)
        return 0;
    else
	return -1;
}

int flash_write(struct rt_spi_device *spi_dev, uint32_t offset,
		uint32_t len, void *buf)
{
    unsigned long byte_addr;
    const unsigned int page_size = 256;
    uint32_t write_addr;
    uint32_t chunk_len, actual;
    int ret = 0;
    uint8_t cmd[4];
    int write_data = 1;
    unsigned long timeout = 10000; //SPI_FLASH_PAGE_ERASE_TIMEOUT;
    uint8_t write_enable_cmd = CMD_WRITE_ENABLE;
    uint8_t write_disable_cmd = CMD_WRITE_DISABLE;

    cmd[0] = CMD_PAGE_PROGRAM;

    for (actual = 0; actual < len; actual += chunk_len) {
        write_addr = offset;
        byte_addr = offset % page_size;
        chunk_len = min(len - actual, page_size - byte_addr);

	cmd[1] = (write_addr & 0x00FF0000) >> 16;
	cmd[2] = (write_addr & 0x0000FF00) >> 8;
	cmd[3] = (write_addr & 0x000000FF) >> 0;

	rt_spi_send(spi_dev, &write_enable_cmd, 1);

	flash_cmd_status_poll_enable(spi_dev, timeout);

	// CQSPI_WRITE because addr_len > 0
	ret = rt_spi_send_then_send(spi_dev, cmd, 4, (unsigned char *)buf + actual, chunk_len);
        if (ret < 0) {
            printf("SF: write failed\n");
            break;
        }

        ret = flash_cmd_is_completed(spi_dev, SPI_FLASH_PROG_TIMEOUT);
	if (ret < 0) {
            printf("SF: spi_flash_cmd_wait_ready failed\n");
            break;
        }

	rt_spi_send(spi_dev, &write_disable_cmd, 1);

        offset += chunk_len;
    }
    return ret;
}

int flash_erase_one_block(struct rt_spi_device *spi_dev, uint32_t addr)
{
	uint8_t cmd[4] = {0};
	uint8_t write_enable_cmd = CMD_WRITE_ENABLE;
	uint8_t write_disable_cmd = CMD_WRITE_DISABLE;
	uint32_t timeout = 50000;
	int ret;

	cmd[0] = CMD_W25_BE;
	cmd[1] = (addr & 0x00FF0000) >> 16;
	cmd[2] = (addr & 0x0000FF00) >> 8;
	cmd[3] = (addr & 0x000000FF) >> 0;

	ret = rt_spi_send(spi_dev, &write_enable_cmd, 1);
	//printf("send WRITE_ENABLE command, ret = %d\n", ret);

	flash_cmd_status_poll_enable(spi_dev, timeout);

	ret = rt_spi_send(spi_dev, cmd, sizeof(cmd));
	if (!ret) {
		printf("failed to send cmd\n");
		return -1;
	}

	ret = flash_cmd_is_completed(spi_dev, timeout);
	if (ret) {
		printf("Erase command timeout!\n");
	}

	rt_spi_send(spi_dev, &write_disable_cmd, 1);
}

int flash_read(struct rt_spi_device *spi_dev, uint32_t offset,
		uint32_t len, void *data)
{
    uint8_t cmd[5];
    int ret;
    int write_data = 0;
    uint8_t status[2] = {2};
    uint32_t chunk_len, actual;
    uint32_t read_addr, byte_addr;
    const unsigned int page_size = 256;

    cmd[0] = CMD_READ_ARRAY_FAST;

    for(actual = 0; actual < len; actual += chunk_len) {
        read_addr = offset;
        byte_addr = offset % page_size;
        chunk_len = min(len - actual, page_size - byte_addr);
	cmd[1] = (read_addr & 0x00FF0000) >> 16;
	cmd[2] = (read_addr & 0x0000FF00) >> 8;
	cmd[3] = (read_addr & 0x000000FF) >> 0;
        cmd[4] = 0x00;
/*
	ret = rt_spi_send(spi_dev, cmd, sizeof(cmd));
        if (!ret) {
            printf("Failed to send read command\n");
            return -1;
        }

	ret = rt_spi_recv(spi_dev, data + actual, chunk_len);
        if (!ret) {
            printf("flash_read failed\n");
            return -1;
        }
*/
	// CQSPI_READ
	ret = rt_spi_send_then_recv(spi_dev, cmd, sizeof(cmd), data + actual, chunk_len);
	if (ret != RT_EOK) {
		printf("flash_read failed\n");
		return -1;
	}

        offset += chunk_len;
    }
    return 0;
}

static void spi_w25q_sample(int argc, char *argv[])
{
	struct rt_spi_device *spi_dev;
	char name[RT_NAME_MAX];
	rt_uint8_t cmd_read_id = 0x9f;
	rt_uint8_t idcode[IDCODE_LEN] = {0};
	int ret = 0, i;

	if (argc == 2)
		rt_strncpy(name, argv[1], RT_NAME_MAX);
	else
		rt_strncpy(name, W25Q_SPI_DEVICE_NAME, RT_NAME_MAX);

	/* 查找 spi 设备获取设备句柄 */
	spi_dev = (struct rt_spi_device *)rt_device_find(name);
	if (!spi_dev) {
		rt_kprintf("spi sample run failed! can't find %s device!\n", name);
		return;
	}

	/* 方式1：使用 rt_spi_send_then_recv()发送命令读取ID */
	struct rt_spi_configuration spi_cfg;
	spi_cfg.max_hz = 5000000;	//5MHz
	spi_cfg.mode = RT_SPI_MASTER | RT_SPI_MODE_0 | RT_SPI_MSB;
	spi_cfg.data_width = 8;

	ret = rt_spi_configure(spi_dev, &spi_cfg);
	if (ret != RT_EOK) {
		rt_kprintf("rt_spi_configure failed!\n");
		return;
	}

	// CQSPI_STIG_READ
	rt_spi_send_then_recv(spi_dev, &cmd_read_id, 1, idcode, IDCODE_LEN);
	rt_kprintf("use rt_spi_send_then_recv() read w25q128 ID is:%x%x%x\n",
		   idcode[0], idcode[1], idcode[2]);

	/* 方式2：使用 rt_spi_transfer_message()发送命令读取ID */
/*
	struct rt_spi_message msg1, msg2;

	msg1.send_buf   = &cmd_read_id;
	msg1.recv_buf   = RT_NULL;
	msg1.length     = 1;
	msg1.cs_take    = 1;
	msg1.cs_release = 0;
	msg1.next       = &msg2;

	msg2.send_buf   = RT_NULL;
	msg2.recv_buf   = idcode;
	msg2.length     = IDCODE_LEN;
	msg2.cs_take    = 0;
	msg2.cs_release = 1;
	msg2.next       = RT_NULL;

	rt_spi_transfer_message(spi_dev, &msg1);
	rt_kprintf("use rt_spi_transfer_message() read w25q128 ID is:%x%x%x\n",
			idcode[0], idcode[1], idcode[2]);
*/

	/* test flash read/write/erase */
	printf("============> erase a data block from address 0x00\n");
	flash_erase_one_block(spi_dev, 0x0);
	
	memset(tx_buf, 0x18, sizeof(tx_buf));

	printf("\n============> write a data block from address 0x00\n");
	ret = flash_write(spi_dev, 0x0, sizeof(tx_buf), tx_buf);
	if (ret < 0) {
		printf("Failed to program spi flash!\n");
		return;
	}

	memset(rx_buf, 0x0, sizeof(rx_buf));
	printf("\n============> read 4096 byte of data from address 0x00\n");
	ret = flash_read(spi_dev, 0x0, sizeof(rx_buf), rx_buf);
	if (ret < 0) {
		printf("Failed to read spi flash!\n");
		return;
	}

	for (i = 0; i < sizeof(tx_buf); i++) {
		if (tx_buf[i] != rx_buf[i]) {
			printf("src=0x%x, dst=0x%x, i=%d\r\n ", tx_buf[i], rx_buf[i], i);
			break;
		}
	}

	printf("\n============> compare the written and read data is correct.\n");
}

MSH_CMD_EXPORT(spi_w25q_sample, spi w25q sample);
