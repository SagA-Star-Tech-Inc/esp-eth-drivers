/*
 * SPDX-FileCopyrightText: 2021-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_eth_driver.h" // for esp_eth_handle_t

#ifdef __cplusplus
extern "C" {
#endif

#define KSZ8863_I2C_DEV_ADDR 0xBE

typedef enum {
    KSZ8863_I2C_MODE,
    KSZ8863_SPI_MODE,
    KSZ8863_SMI_MODE
} ksz8863_intf_mode_t;

typedef struct {
    uint8_t dev_addr;
    uint32_t scl_speed_hz;
    i2c_port_num_t i2c_port;
    i2c_master_bus_handle_t bus_handle;
} ksz8863_ctrl_i2c_config_t;

typedef struct {
    spi_host_device_t host_id;
    int32_t clock_speed_hz;
    int32_t spics_io_num;
} ksz8863_ctrl_spi_config_t;

typedef struct {
    ksz8863_intf_mode_t host_mode;
    union {
        ksz8863_ctrl_i2c_config_t *i2c_dev_config;
        ksz8863_ctrl_spi_config_t *spi_dev_config;
    };
} ksz8863_ctrl_intf_config_t;

/**
 * @brief Initialize control interface
 *
 * @param config interface configuration configuration
 * @return esp_err_t
 *          ESP_OK - on success
 *          ESP_ERR_NO_MEM - not enough memory to allocate internal infostructures
 */
esp_err_t ksz8863_ctrl_intf_init(ksz8863_ctrl_intf_config_t *config);

/**
 * @brief Read KSZ8863 register value
 *
 * @param eth_handle NA
 * @param phy_addr NA
 * @param phy_reg register address
 * @param reg_value read register value
 * @return esp_err_t
 *          ESP_OK - on success
 */
esp_err_t ksz8863_phy_reg_read(esp_eth_handle_t eth_handle, uint32_t phy_addr, uint32_t phy_reg, uint32_t *reg_value);

/**
 * @brief Write KSZ8863 register value
 *
 * @param eth_handle NA
 * @param phy_addr NA
 * @param phy_reg register address
 * @param reg_value register value to be written
 * @return esp_err_t
 *          ESP_OK - on success
 */
esp_err_t ksz8863_phy_reg_write(esp_eth_handle_t eth_handle, uint32_t phy_addr, uint32_t phy_reg, uint32_t reg_value);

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
