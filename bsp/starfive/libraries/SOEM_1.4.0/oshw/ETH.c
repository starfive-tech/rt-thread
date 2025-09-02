#include "ETH.h"
#include "lwip/pbuf.h"
#include "lwipopts.h"

#include <stdio.h>
#include <string.h>
int eth_recv_ect_frame(uint8_t* recv_buf)
{
    rt_ubase_t level = rt_hw_interrupt_disable();

    struct eth_device* gmac = (struct eth_device*)&dw_gmac[0].eth;

    int recv_len = 0; // 接收长度

    struct pbuf* p = gmac->eth_rx((void*)gmac);

    if (p != NULL)
    {
        recv_len = p->len;
        MEMCPY(recv_buf, p->payload, recv_len);
        pbuf_free(p);
    }
    rt_hw_interrupt_enable(level);
    return recv_len;
}

int eth_send_ect_frame(uint8_t* send_buf, uint32_t send_len)
{
    rt_ubase_t level = rt_hw_interrupt_disable();

    struct eth_device* gmac = (struct eth_device*)&dw_gmac[0].eth;
    // struct eth_device *ECT_eth;

    int send_ret = 0; // 发送返回
    struct pbuf p = {.next = NULL,
                     .flags = 0,
                     .len = send_len,
                     .tot_len = send_len,
                     .payload = send_buf,
                     .ref = 0,
                     .type = 0};
    send_ret = gmac->eth_tx((void*)gmac, &p);
    if (send_ret != RT_EOK)
    {
        printf("send_ret:%d\n", send_ret);
    }
    rt_hw_interrupt_enable(level);

    return 0;
}