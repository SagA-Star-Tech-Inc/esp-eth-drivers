/*
 * SPDX-FileCopyrightText: 2019-2021 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_eth_com.h"
#include "esp_eth_phy.h"

#ifdef __cplusplus
extern "C" {
#endif

// TODO: function description
/**
 * @brief
 *
 * @param config
 * @return esp_eth_phy_t*
 */
esp_eth_phy_t *esp_eth_phy_new_ksz8863(const eth_phy_config_t *config);

/**
 * @brief Set OTA in progress flag to bypass I2C operations
 *
 * CRITICAL: Call this before starting OTA to prevent I2C operations during flash writes.
 *
 * Problem: Flash write operations interfere with I2C peripheral hardware state,
 * causing NULL pointer dereferences in I2C ISR handlers. When eth_check_link_timer
 * triggers an I2C read during flash writes, it can corrupt I2C buffers/pointers.
 *
 * Solution: When enabled, all I2C read/write operations return immediately without
 * accessing hardware. Link monitoring is suspended but Ethernet data path stays active.
 *
 * @param in_progress true to bypass I2C operations during OTA, false to restore normal I2C access
 */
void ksz8863_set_ota_mode(bool in_progress);

#ifdef __cplusplus
}
#endif
