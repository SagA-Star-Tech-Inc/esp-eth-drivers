/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Per-port MIB counters (34 counters)
 *
 * Read-clear: counters are cleared after being read from the chip.
 * The driver accumulates values across reads.
 */
typedef struct {
    uint32_t rx_lo_priority_byte;
    uint32_t rx_hi_priority_byte;
    uint32_t rx_undersize_pkt;
    uint32_t rx_fragments;
    uint32_t rx_oversize;
    uint32_t rx_jabbers;
    uint32_t rx_symbol_error;
    uint32_t rx_crc_error;
    uint32_t rx_alignment_error;
    uint32_t rx_control_8808_pkts;
    uint32_t rx_pause_pkts;
    uint32_t rx_broadcast;
    uint32_t rx_multicast;
    uint32_t rx_unicast;
    uint32_t rx_64_octets;
    uint32_t rx_65_to_127_octets;
    uint32_t rx_128_to_255_octets;
    uint32_t rx_256_to_511_octets;
    uint32_t rx_512_to_1023_octets;
    uint32_t rx_1024_to_1522_octets;
    uint32_t tx_lo_priority_byte;
    uint32_t tx_hi_priority_byte;
    uint32_t tx_late_collision;
    uint32_t tx_pause_pkts;
    uint32_t tx_broadcast_pkts;
    uint32_t tx_multicast_pkts;
    uint32_t tx_unicast_pkts;
    uint32_t tx_deferred;
    uint32_t tx_total_collision;
    uint32_t tx_excessive_collision;
    uint32_t tx_single_collision;
    uint32_t tx_multiple_collision;
} ksz8863_port_mib_counters_t;

/**
 * @brief Port drop counters (shared across all ports)
 */
typedef struct {
    uint16_t tx_drop_packets;
    uint16_t rx_drop_packets;
} ksz8863_port_drop_counters_t;

/**
 * @brief Port status snapshot
 */
typedef struct {
    bool link_good;
    bool auto_nego_done;
    bool mdi_x_status;          /* 1=MDI, 0=MDI-X */
    bool partner_flow_control;
    bool partner_100bt_full;
    bool partner_100bt_half;
    bool partner_10bt_full;
    bool partner_10bt_half;
    bool speed_100;             /* 1=100Mbps, 0=10Mbps */
    bool full_duplex;
    bool rx_flow_ctrl_active;
    bool tx_flow_ctrl_active;
    bool polarity_reversed;
    bool far_end_fault;         /* port 1 only */
} ksz8863_port_status_t;

/**
 * @brief LinkMD cable diagnostic result
 */
typedef struct {
    uint8_t result;             /* 0=normal, 1=open, 2=short, 3=test failed */
    bool short_under_10m;
    uint16_t fault_count;       /* raw 9-bit value, distance ~= 0.4m * fault_count */
    float fault_distance_m;
} ksz8863_linkmd_result_t;

/**
 * @brief Link change interrupt status
 */
typedef struct {
    bool p1_or_p2_link_change;
    bool p1_link_change;
    bool p2_link_change;
    bool p3_link_change;
} ksz8863_link_change_status_t;

/**
 * @brief Read per-port MIB counters.
 *
 * @note MIB counters are read-clear in the chip. This function reads the raw
 *       values. Caller should accumulate if needed.
 *
 * @param port_num 0 for port 1, 1 for port 2, 2 for port 3
 * @param counters output structure
 * @return esp_err_t
 */
esp_err_t ksz8863_diag_read_mib_counters(int port_num, ksz8863_port_mib_counters_t *counters);

/**
 * @brief Read port drop counters (TX and RX drops).
 *
 * @note These counters are NOT read-clear and do NOT indicate overflow.
 *
 * @param port_num 0 for port 1, 1 for port 2, 2 for port 3
 * @param drops output structure
 * @return esp_err_t
 */
esp_err_t ksz8863_diag_read_drop_counters(int port_num, ksz8863_port_drop_counters_t *drops);

/**
 * @brief Read port status registers (link, speed, duplex, partner capabilities).
 *
 * @param port_num 0 for port 1, 1 for port 2 (port 3 has limited status)
 * @param status output structure
 * @return esp_err_t
 */
esp_err_t ksz8863_diag_read_port_status(int port_num, ksz8863_port_status_t *status);

/**
 * @brief Run LinkMD cable diagnostic on a port.
 *
 * @note This temporarily disables auto MDI/MDI-X. The test takes a short
 *       time to complete (polled). Only valid for port 1 and port 2.
 *       The link partner should be disconnected or the test may fail.
 *
 * @param port_num 0 for port 1, 1 for port 2
 * @param result output structure
 * @return esp_err_t
 */
esp_err_t ksz8863_diag_run_linkmd(int port_num, ksz8863_linkmd_result_t *result);

/**
 * @brief Read and clear link change interrupt register.
 *
 * @param status output structure (shows which ports had link changes)
 * @return esp_err_t
 */
esp_err_t ksz8863_diag_read_link_change(ksz8863_link_change_status_t *status);

/**
 * @brief Print a human-readable summary of port status and MIB counters to log.
 *
 * @param port_num 0 for port 1, 1 for port 2, 2 for port 3
 * @return esp_err_t
 */
esp_err_t ksz8863_diag_print_port_summary(int port_num);

#ifdef __cplusplus
}
#endif
