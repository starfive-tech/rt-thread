#ifndef __ETH_H

#define __ETH_H

#include <stdint.h>
#include "drv_gmac.h"

int eth_recv_ect_frame(uint8_t *recv_buf);                    // 接收ECT数据帧
int eth_send_ect_frame(uint8_t *send_buf, uint32_t send_len); // 发送ECT数据帧
#endif