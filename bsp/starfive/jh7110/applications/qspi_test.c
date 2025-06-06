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

#define QSPI_DEVICE_NAME     "qspi.0"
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

static int flash_cmd_status_poll_enable(struct rt_qspi_device *spi_dev, unsigned long timeout)
{
    int ret;
    uint8_t status;
    uint32_t status_tmp = 0;
    uint32_t timebase = 0;
    uint8_t cmd = CMD_READ_STATUS;
    uint8_t poll_bit = FLASH_ENABLE; 

    do {
	// CQSPI_STIG_READ
        ret = rt_qspi_send_then_recv(spi_dev, &cmd, 1, &status, 1);
	//printf("read status = 0x%x\r\n", status);
        if ((status & poll_bit) == 0x2)
            break;
        timebase++;
    } while (timebase < timeout);

    if (timebase >= timeout)
	return -110;
    else
    	return 0;
}

static int flash_cmd_is_completed(struct rt_qspi_device *spi_dev, unsigned long timeout)
{
	int ret;
	uint8_t status;
	uint32_t status_tmp = 0;
	uint32_t timebase = 0;
	uint8_t cmd = CMD_READ_STATUS;
	uint8_t poll_bit = STATUS_WIP;

    do {
	// CQSPI_STIG_READ
	ret = rt_qspi_send_then_recv(spi_dev, &cmd, 1, &status, 1);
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

int qspi_flash_write(struct rt_qspi_device *spi_dev, uint32_t offset,
		uint32_t len, void *buf)
{
    unsigned long byte_addr;
    const unsigned int page_size = 256;
    uint32_t write_addr;
    uint32_t chunk_len, actual;
    int ret = 0;
    uint8_t cmd[4];
    uint8_t send_buf[260] = {0};
    uint8_t *ptr = send_buf;
    int write_data = 1;
    unsigned long timeout = 10000; //SPI_FLASH_PAGE_ERASE_TIMEOUT;
    uint8_t write_enable_cmd = CMD_WRITE_ENABLE;
    uint8_t write_disable_cmd = CMD_WRITE_DISABLE;

    cmd[0] = CMD_PAGE_PROGRAM;
    send_buf[0] = cmd[0];

    for (actual = 0; actual < len; actual += chunk_len) {
        write_addr = offset;
        byte_addr = offset % page_size;
        chunk_len = min(len - actual, page_size - byte_addr);

	cmd[1] = (write_addr & 0x00FF0000) >> 16;
	cmd[2] = (write_addr & 0x0000FF00) >> 8;
	cmd[3] = (write_addr & 0x000000FF) >> 0;

	ret = rt_qspi_send(spi_dev, &write_enable_cmd, 1);
	rt_thread_mdelay(5);
	//printf("send WRITE_ENABLE command, ret = %d\n", ret);
	if (ret < 0) {
		printf("failed to send write_enable command!\n");
		break;
	}

	ret = flash_cmd_status_poll_enable(spi_dev, timeout);
	if (ret < 0) {
		printf("flash_write: write_enable timeout!\n");
		return ret;
	}

	// CQSPI_WRITE because addr_len > 0
	send_buf[1] = cmd[1];
	send_buf[2] = cmd[2];
	send_buf[3] = cmd[3];
	memcpy((void *)ptr+4, (unsigned char *)buf + actual, chunk_len);
	ret = rt_qspi_send(spi_dev, send_buf, chunk_len+4);
        if (ret < 0) {
            printf("SF: write failed, ret = %d\n", ret);
            break;
        }
	rt_thread_mdelay(5);

        ret = flash_cmd_is_completed(spi_dev, SPI_FLASH_PROG_TIMEOUT);
	if (ret < 0) {
            printf("SF: spi_flash_cmd_wait_ready failed\n");
            break;
        }

	ret = rt_qspi_send(spi_dev, &write_disable_cmd, 1);
	rt_thread_mdelay(5);
	//printf("send WRITE_DISABLE command, ret = %d\n", ret);
	if (ret < 0) {
		printf("failed to send write_disable command!\n");
		break;
	}

        offset += chunk_len;
    }
    return ret;
}

int qspi_flash_erase_one_block(struct rt_qspi_device *spi_dev, uint32_t addr)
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

	ret = rt_qspi_send(spi_dev, &write_enable_cmd, 1);
	//printf("send WRITE_ENABLE command, ret = %d\n", ret);

	ret = flash_cmd_status_poll_enable(spi_dev, timeout);
	if (ret < 0) {
		printf("flash_erase: write_enable timeout!\n");
		return ret;
	}

	// mode 1: CQSPI_STIG_WRITE because no data
	ret = rt_qspi_send(spi_dev, cmd, sizeof(cmd));
	printf("execute erase cmd ret: %d\n", ret);
	if (ret < 0) {
		printf("failed to send cmd\n");
		return -1;
	}

	ret = flash_cmd_is_completed(spi_dev, timeout);
	if (ret < 0) {
		printf("flash erase: send erase command timeout!\n");
		return ret;
	}

	ret = rt_qspi_send(spi_dev, &write_disable_cmd, 1);
	//printf("send WRITE_DISABLE command, ret = %d\n", ret);

	return 0;
}

int qspi_flash_read(struct rt_qspi_device *spi_dev, uint32_t offset,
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

	// mode 2: CQSPI_READ
	ret = rt_qspi_send_then_recv(spi_dev, cmd, sizeof(cmd), data + actual, chunk_len);
	if (ret < 0) {
		printf("flash_read failed\n");
		return -1;
	}

        offset += chunk_len;
    }
    return 0;
}

/*
static void output_data(unsigned char *ptr, unsigned int buf_len)
{
	unsigned char *buf = ptr;
	int i = 0;

	while (i < buf_len) {
		if (i % 16)
			printf("%02x ", *(buf+i));
		else
			printf("\n%02x ", *(buf+i));
		i++;
	}
	printf("\n");
}
*/

static void qspi_sample(int argc, char *argv[])
{
	struct rt_qspi_device *spi_dev;
	char name[RT_NAME_MAX];
	rt_uint8_t cmd_read_id = 0x9f;
	rt_uint8_t idcode[IDCODE_LEN] = {0};
	int ret = 0, i;
	const unsigned int flash_addr = 0xb00000;

	if (argc == 2)
		rt_strncpy(name, argv[1], RT_NAME_MAX);
	else
		rt_strncpy(name, QSPI_DEVICE_NAME, RT_NAME_MAX);

	spi_dev = (struct rt_qspi_device *)rt_device_find(name);
	if (!spi_dev) {
		rt_kprintf("spi sample run failed! can't find %s device!\n", name);
		return;
	}

	/* Get Flash ID */
	struct rt_qspi_configuration cfg;
	cfg.parent.max_hz = 500000;        //500 kHz
	cfg.parent.mode = RT_SPI_MASTER | RT_SPI_MODE_0 | RT_SPI_MSB;
	cfg.parent.data_width = 8;
	cfg.medium_size = 16 * 1024 * 1024;	//Flash size: 16 MB
	cfg.ddr_mode = 0;
	cfg.qspi_dl_width = 4;

	ret = rt_qspi_configure(spi_dev, &cfg);
	if (ret != RT_EOK) {
		rt_kprintf("rt_spi_configure failed!\n");
		return;
	}

	// mode 0: CQSPI_STIG_READ
	ret = rt_qspi_send_then_recv(spi_dev, &cmd_read_id, 1, idcode, IDCODE_LEN);
	//printf("rt_qspi_send_then_recv ret = %d\n", ret);
	rt_kprintf("Read GD25LQ128 ID is:%02x%02x%02x\n",
		   idcode[0], idcode[1], idcode[2]);


	/* test flash read/write/erase */
	printf("============> erase a data block from address 0x%x\n", flash_addr);
	qspi_flash_erase_one_block(spi_dev, flash_addr);

	memset(tx_buf, 0x1a, sizeof(tx_buf));
	printf("\n============> write a data block from address 0x%x\n", flash_addr);
	ret = qspi_flash_write(spi_dev, flash_addr, sizeof(tx_buf), tx_buf);
	if (ret < 0) {
		printf("Failed to program spi flash!\n");
		return;
	}

	rt_thread_mdelay(100);

	printf("\n============> read 4096 byte of data from address 0x%x\n", flash_addr);
	memset(rx_buf, 0x0, sizeof(rx_buf));
	ret = qspi_flash_read(spi_dev, flash_addr, sizeof(rx_buf), rx_buf);
	if (ret < 0) {
		printf("Failed to read spi flash!\n");
		return;
	}

	//output_data(rx_buf, 4096);
	for (i = 0; i < sizeof(tx_buf); i++) {
		if (tx_buf[i] != rx_buf[i]) {
			printf("src=0x%x, dst=0x%x, i=%d\r\n ", tx_buf[i], rx_buf[i], i);
			printf("\n============>the written and read data is not correct!!\n");
			return;
		}
	}

	printf("\n============> compare the written and read data is correct.\n");
}

MSH_CMD_EXPORT(qspi_sample, qspi test program);
