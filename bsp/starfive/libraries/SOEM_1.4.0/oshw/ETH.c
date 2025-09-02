#include "ETH.h"
// 移除lwip依赖，使用新的纯HAL层驱动接口
#include "drv_gmac.h"

#include <stdio.h>
#include <string.h>

int eth_recv_ect_frame(uint8_t* recv_buf)
{
    rt_ubase_t level = rt_hw_interrupt_disable();

    int recv_len = gmac_recv_packet(0, recv_buf, 1536, 0); // 非阻塞接收

    rt_hw_interrupt_enable(level);
    return recv_len > 0 ? recv_len : 0;
}

int eth_send_ect_frame(uint8_t* send_buf, uint32_t send_len)
{
    rt_ubase_t level = rt_hw_interrupt_disable();

    int send_ret = gmac_send_packet(0, send_buf, send_len);

    if (send_ret != RT_EOK)
    {
        printf("send_ret:%d\n", send_ret);
    }

    rt_hw_interrupt_enable(level);
    return send_ret == RT_EOK ? 0 : -1;
}