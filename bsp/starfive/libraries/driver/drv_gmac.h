/*
 * Copyright (c) 2006-2020, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 */

#ifndef __DRV_GMAC_H__
#define __DRV_GMAC_H__

#include "hal_gmac.h"

extern gmac_handle_t dw_gmac[];

/* New: Pure HAL layer GMAC interface function declarations */

/**
 * @brief Send Ethernet data packet
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @param data Data buffer
 * @param len Data length
 * @return 0 on success, negative on failure
 */
int gmac_send_packet(int gmac_id, const void *data, rt_size_t len);

/**
 * @brief Receive Ethernet data packet
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @param data Data buffer
 * @param max_len Maximum receive length
 * @param timeout Timeout (ms)
 * @return Success returns received data length, negative on failure
 */
int gmac_recv_packet(int gmac_id, void *data, rt_size_t max_len, rt_uint32_t timeout);

/**
 * @brief Get GMAC link status
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @return 1 for connected, 0 for disconnected
 */
int gmac_get_link_status(int gmac_id);

/**
 * @brief Get GMAC MAC address
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @param mac_addr MAC address buffer (6 bytes)
 * @return 0 on success, negative on failure
 */
int gmac_get_mac_address(int gmac_id, rt_uint8_t *mac_addr);

/**
 * @brief Set GMAC MAC address
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @param mac_addr MAC address buffer (6 bytes)
 * @return 0 on success, negative on failure
 */
int gmac_set_mac_address(int gmac_id, const rt_uint8_t *mac_addr);

/**
 * @brief Wait for GMAC link to be connected
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @param timeout Timeout (ms)
 * @return 0 on success, negative on failure
 */
int gmac_wait_link_up(int gmac_id, rt_uint32_t timeout);

/**
 * @brief Check if GMAC is ready
 * @param gmac_id GMAC device ID (0, 1, 2)
 * @return 1 for ready, 0 for not ready
 */
int gmac_is_ready(int gmac_id);

#endif /* __DRV_GMAC_H__ */
