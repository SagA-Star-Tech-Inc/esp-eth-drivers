/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"

#include "ksz8863_diag.h"
#include "ksz8863.h"
#include "ksz8863_ctrl.h"

static const char *TAG = "ksz8863_diag";

/* MIB counter base offsets per port (32 per-port counters, 0x20 apart) */
#define MIB_PORT_BASE(port) ((port) * 0x20)
#define MIB_PER_PORT_COUNT  32

/* Drop counter offsets in indirect MIB address space */
#define MIB_TX_DROP_BASE    0x100
#define MIB_RX_DROP_BASE    0x103

/*
 * Indirect access to MIB counters.
 *
 * IACR0 (register 0x79) byte layout:
 *   bits [7:5] = reserved
 *   bit  [4]   = read(1)/write(0)
 *   bits [3:2] = table_sel (3 = MIB counters)
 *   bits [1:0] = addr[9:8]
 *
 * IACR1 (register 0x7A) = addr[7:0]  (write triggers the operation)
 *
 * Per-port MIB result is in IDR3..IDR0 (registers 0x80-0x83):
 *   bit 31 = overflow, bit 30 = valid, bits [29:0] = counter value
 *
 * Drop counter result is in IDR1..IDR0 (registers 0x82-0x83):
 *   bits [15:0] = counter value
 */

static esp_err_t mib_indirect_trigger(uint16_t mib_addr)
{
    /* Compute IACR0: read=1, table_sel=3 (MIB), addr high bits */
    uint8_t iacr0 = (1 << 4) | (3 << 2) | ((mib_addr >> 8) & 0x03);
    uint8_t iacr1 = mib_addr & 0xFF;

    /* Write IACR0 first, then IACR1 (writing IACR1 triggers the operation) */
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_write(NULL, 0, KSZ8863_IACR0_ADDR, iacr0),
                        TAG, "write IACR0 failed");
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_write(NULL, 0, KSZ8863_IACR1_ADDR, iacr1),
                        TAG, "write IACR1 failed");

    return ESP_OK;
}

/**
 * @brief Read a single per-port MIB counter.
 *
 * Format: bit31=overflow, bit30=valid, bits[29:0]=counter value.
 * Counters are read-clear.
 */
static esp_err_t read_one_mib_counter(uint16_t mib_addr, uint32_t *value, bool *overflow)
{
    ESP_RETURN_ON_ERROR(mib_indirect_trigger(mib_addr), TAG, "MIB trigger failed");

    /* Read 4 bytes: IDR3(0x80)=bits[31:24] .. IDR0(0x83)=bits[7:0] */
    uint32_t b[4];
    for (int i = 0; i < 4; i++) {
        ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, KSZ8863_IDR3_ADDR + i, &b[i]),
                            TAG, "read IDR failed");
    }

    uint32_t combined = ((b[0] & 0xFF) << 24) | ((b[1] & 0xFF) << 16) |
                        ((b[2] & 0xFF) << 8) | (b[3] & 0xFF);

    if (overflow) {
        *overflow = (combined >> 31) & 1;
    }
    /* bit 30 = count valid; bits 29:0 = counter value */
    bool valid = (combined >> 30) & 1;
    if (!valid) {
        ESP_LOGD(TAG, "MIB counter at 0x%03x not valid", mib_addr);
    }
    *value = combined & 0x3FFFFFFF;

    return ESP_OK;
}

/**
 * @brief Read a drop counter (16-bit, not read-clear).
 */
static esp_err_t read_one_drop_counter(uint16_t mib_addr, uint16_t *value)
{
    ESP_RETURN_ON_ERROR(mib_indirect_trigger(mib_addr), TAG, "MIB trigger failed");

    /* Drop counters are 16-bit: IDR1(0x82)=bits[15:8], IDR0(0x83)=bits[7:0] */
    uint32_t hi = 0, lo = 0;
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, KSZ8863_IDR1_ADDR, &hi), TAG, "read IDR1 failed");
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, KSZ8863_IDR0_ADDR, &lo), TAG, "read IDR0 failed");

    *value = ((uint16_t)(hi & 0xFF) << 8) | (uint16_t)(lo & 0xFF);

    return ESP_OK;
}

esp_err_t ksz8863_diag_read_mib_counters(int port_num, ksz8863_port_mib_counters_t *counters)
{
    ESP_RETURN_ON_FALSE(port_num >= 0 && port_num <= 2, ESP_ERR_INVALID_ARG, TAG, "port_num must be 0-2");
    ESP_RETURN_ON_FALSE(counters, ESP_ERR_INVALID_ARG, TAG, "counters must not be NULL");

    memset(counters, 0, sizeof(*counters));

    uint16_t base = MIB_PORT_BASE(port_num);
    uint32_t vals[MIB_PER_PORT_COUNT];

    for (int i = 0; i < MIB_PER_PORT_COUNT; i++) {
        bool overflow = false;
        ESP_RETURN_ON_ERROR(read_one_mib_counter(base + i, &vals[i], &overflow),
                            TAG, "MIB read failed at offset 0x%02x", base + i);
        if (overflow) {
            ESP_LOGW(TAG, "MIB counter overflow at port %d offset 0x%02x", port_num + 1, i);
        }
    }

    counters->rx_lo_priority_byte    = vals[0x00];
    counters->rx_hi_priority_byte    = vals[0x01];
    counters->rx_undersize_pkt       = vals[0x02];
    counters->rx_fragments           = vals[0x03];
    counters->rx_oversize            = vals[0x04];
    counters->rx_jabbers             = vals[0x05];
    counters->rx_symbol_error        = vals[0x06];
    counters->rx_crc_error           = vals[0x07];
    counters->rx_alignment_error     = vals[0x08];
    counters->rx_control_8808_pkts   = vals[0x09];
    counters->rx_pause_pkts          = vals[0x0A];
    counters->rx_broadcast           = vals[0x0B];
    counters->rx_multicast           = vals[0x0C];
    counters->rx_unicast             = vals[0x0D];
    counters->rx_64_octets           = vals[0x0E];
    counters->rx_65_to_127_octets    = vals[0x0F];
    counters->rx_128_to_255_octets   = vals[0x10];
    counters->rx_256_to_511_octets   = vals[0x11];
    counters->rx_512_to_1023_octets  = vals[0x12];
    counters->rx_1024_to_1522_octets = vals[0x13];
    counters->tx_lo_priority_byte    = vals[0x14];
    counters->tx_hi_priority_byte    = vals[0x15];
    counters->tx_late_collision      = vals[0x16];
    counters->tx_pause_pkts          = vals[0x17];
    counters->tx_broadcast_pkts      = vals[0x18];
    counters->tx_multicast_pkts      = vals[0x19];
    counters->tx_unicast_pkts        = vals[0x1A];
    counters->tx_deferred            = vals[0x1B];
    counters->tx_total_collision     = vals[0x1C];
    counters->tx_excessive_collision = vals[0x1D];
    counters->tx_single_collision    = vals[0x1E];
    counters->tx_multiple_collision  = vals[0x1F];

    return ESP_OK;
}

esp_err_t ksz8863_diag_read_drop_counters(int port_num, ksz8863_port_drop_counters_t *drops)
{
    ESP_RETURN_ON_FALSE(port_num >= 0 && port_num <= 2, ESP_ERR_INVALID_ARG, TAG, "port_num must be 0-2");
    ESP_RETURN_ON_FALSE(drops, ESP_ERR_INVALID_ARG, TAG, "drops must not be NULL");

    memset(drops, 0, sizeof(*drops));

    ESP_RETURN_ON_ERROR(read_one_drop_counter(MIB_TX_DROP_BASE + port_num, &drops->tx_drop_packets),
                        TAG, "TX drop read failed");
    ESP_RETURN_ON_ERROR(read_one_drop_counter(MIB_RX_DROP_BASE + port_num, &drops->rx_drop_packets),
                        TAG, "RX drop read failed");

    return ESP_OK;
}

esp_err_t ksz8863_diag_read_port_status(int port_num, ksz8863_port_status_t *status)
{
    ESP_RETURN_ON_FALSE(port_num >= 0 && port_num <= 1, ESP_ERR_INVALID_ARG, TAG, "port_num must be 0-1 for full status");
    ESP_RETURN_ON_FALSE(status, ESP_ERR_INVALID_ARG, TAG, "status must not be NULL");

    memset(status, 0, sizeof(*status));

    uint8_t port_offset = port_num * KSZ8863_PORT2_ADDR_OFFSET;

    /* Read PSR0 */
    uint32_t psr0_val = 0;
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, KSZ8863_PSR0_BASE_ADDR + port_offset, &psr0_val),
                        TAG, "read PSR0 failed");
    ksz8863_psr0_reg_t psr0 = { .val = psr0_val };

    status->link_good            = psr0.link_good;
    status->auto_nego_done       = psr0.auto_nego_done;
    status->mdi_x_status         = psr0.mdi_x_status;
    status->partner_flow_control = psr0.partner_flow_control;
    status->partner_100bt_full   = psr0.partner_100bt_fulldupx;
    status->partner_100bt_half   = psr0.partner_100bt_halfdupx;
    status->partner_10bt_full    = psr0.partner_10bt_fulldupx;
    status->partner_10bt_half    = psr0.partner_10bt_halfdupx;

    /* Read PSR1 */
    uint32_t psr1_val = 0;
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, KSZ8863_PSR1_BASE_ADDR + port_offset, &psr1_val),
                        TAG, "read PSR1 failed");
    ksz8863_psr1_reg_t psr1 = { .val = psr1_val };

    status->speed_100            = psr1.speed;
    status->full_duplex          = psr1.duplex;
    status->rx_flow_ctrl_active  = psr1.rx_flow_ctrl_en;
    status->tx_flow_ctrl_active  = psr1.tx_flow_ctrl_en;
    status->polarity_reversed    = psr1.pol_rvs;
    status->far_end_fault        = psr1.far_end_fault;

    return ESP_OK;
}

esp_err_t ksz8863_diag_run_linkmd(int port_num, ksz8863_linkmd_result_t *result)
{
    ESP_RETURN_ON_FALSE(port_num >= 0 && port_num <= 1, ESP_ERR_INVALID_ARG, TAG, "port_num must be 0-1");
    ESP_RETURN_ON_FALSE(result, ESP_ERR_INVALID_ARG, TAG, "result must not be NULL");

    memset(result, 0, sizeof(*result));

    uint8_t port_offset = port_num * KSZ8863_PORT2_ADDR_OFFSET;
    uint8_t scsr_addr  = KSZ8863_SCSR_BASE_ADDR + port_offset;   /* 0x1A or 0x2A */
    uint8_t lmdrr_addr = KSZ8863_LMDRR_BASE_ADDR + port_offset;  /* 0x1B or 0x2B */
    uint8_t pcr13_addr = KSZ8863_PCR13_BASE_ADDR + port_offset;   /* 0x1D or 0x2D */

    /* Step 1: Disable auto MDI/MDI-X (PCR13 bit 2) */
    uint32_t pcr13_val = 0;
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, pcr13_addr, &pcr13_val), TAG, "read PCR13 failed");
    uint32_t pcr13_orig = pcr13_val;
    pcr13_val |= (1 << 2);  /* auto_mdi_mdi_x_dis = 1 */
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_write(NULL, 0, pcr13_addr, pcr13_val), TAG, "write PCR13 failed");

    /* Step 2: Start cable diagnostic test (SCSR bit 4, self-clearing) */
    uint32_t scsr_val = 0;
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, scsr_addr, &scsr_val), TAG, "read SCSR failed");
    scsr_val |= (1 << 4);
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_write(NULL, 0, scsr_addr, scsr_val), TAG, "write SCSR failed");

    /* Step 3: Poll for completion (bit 4 self-clears when done) */
    bool completed = false;
    for (int retry = 0; retry < 100; retry++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, scsr_addr, &scsr_val), TAG, "read SCSR poll failed");
        if (!(scsr_val & (1 << 4))) {
            completed = true;
            break;
        }
    }

    if (!completed) {
        ESP_LOGW(TAG, "LinkMD test did not complete in time");
        ksz8863_phy_reg_write(NULL, 0, pcr13_addr, pcr13_orig);
        return ESP_ERR_TIMEOUT;
    }

    /* Step 4: Read results */
    result->result = (scsr_val >> 5) & 0x03;
    result->short_under_10m = (scsr_val >> 7) & 1;

    uint32_t lmdrr_val = 0;
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, lmdrr_addr, &lmdrr_val), TAG, "read LMDRR failed");

    result->fault_count = (((scsr_val >> 0) & 1) << 8) | (lmdrr_val & 0xFF);
    result->fault_distance_m = 0.4f * (float)result->fault_count;

    /* Step 5: Restore auto MDI/MDI-X setting */
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_write(NULL, 0, pcr13_addr, pcr13_orig), TAG, "restore PCR13 failed");

    return ESP_OK;
}

esp_err_t ksz8863_diag_read_link_change(ksz8863_link_change_status_t *status)
{
    ESP_RETURN_ON_FALSE(status, ESP_ERR_INVALID_ARG, TAG, "status must not be NULL");

    memset(status, 0, sizeof(*status));

    /* Register 188 (0xBC): Link Change Interrupt (W1C - write 1 to clear) */
    uint32_t reg_val = 0;
    ESP_RETURN_ON_ERROR(ksz8863_phy_reg_read(NULL, 0, 0xBC, &reg_val), TAG, "read link change reg failed");

    status->p1_link_change       = (reg_val >> 0) & 1;
    status->p2_link_change       = (reg_val >> 1) & 1;
    status->p3_link_change       = (reg_val >> 2) & 1;
    status->p1_or_p2_link_change = (reg_val >> 7) & 1;

    /* Write back the same value to clear the bits (W1C) */
    if (reg_val & 0x87) {
        ESP_RETURN_ON_ERROR(ksz8863_phy_reg_write(NULL, 0, 0xBC, reg_val), TAG, "clear link change reg failed");
    }

    return ESP_OK;
}

esp_err_t ksz8863_diag_print_port_summary(int port_num)
{
    ESP_RETURN_ON_FALSE(port_num >= 0 && port_num <= 2, ESP_ERR_INVALID_ARG, TAG, "port_num must be 0-2");

    ESP_LOGI(TAG, "========== Port %d Diagnostics ==========", port_num + 1);

    /* Port status (only for port 1 and 2) */
    if (port_num <= 1) {
        ksz8863_port_status_t status;
        if (ksz8863_diag_read_port_status(port_num, &status) == ESP_OK) {
            ESP_LOGI(TAG, "Link: %s", status.link_good ? "UP" : "DOWN");
            ESP_LOGI(TAG, "Speed: %s, Duplex: %s",
                     status.speed_100 ? "100Mbps" : "10Mbps",
                     status.full_duplex ? "Full" : "Half");
            ESP_LOGI(TAG, "AN done: %s, MDI-X: %s",
                     status.auto_nego_done ? "Yes" : "No",
                     status.mdi_x_status ? "MDI" : "MDI-X");
            ESP_LOGI(TAG, "Flow ctrl: RX=%s TX=%s",
                     status.rx_flow_ctrl_active ? "on" : "off",
                     status.tx_flow_ctrl_active ? "on" : "off");
            ESP_LOGI(TAG, "Partner caps: FC=%d 100F=%d 100H=%d 10F=%d 10H=%d",
                     status.partner_flow_control,
                     status.partner_100bt_full, status.partner_100bt_half,
                     status.partner_10bt_full, status.partner_10bt_half);
            if (status.link_good && !status.speed_100 && status.polarity_reversed) {
                ESP_LOGW(TAG, "Polarity REVERSED");
            }
            if (status.far_end_fault && port_num == 0) {
                ESP_LOGW(TAG, "Far-end fault detected!");
            }
        }
    }

    /* MIB counters (read-clear: values are since last read) */
    ksz8863_port_mib_counters_t mib;
    if (ksz8863_diag_read_mib_counters(port_num, &mib) == ESP_OK) {
        uint32_t rx_total = mib.rx_broadcast + mib.rx_multicast + mib.rx_unicast;
        uint32_t tx_total = mib.tx_broadcast_pkts + mib.tx_multicast_pkts + mib.tx_unicast_pkts;
        uint32_t rx_errors = mib.rx_crc_error + mib.rx_alignment_error + mib.rx_symbol_error +
                             mib.rx_fragments + mib.rx_jabbers + mib.rx_undersize_pkt + mib.rx_oversize;
        uint32_t tx_errors = mib.tx_late_collision + mib.tx_excessive_collision;

        ESP_LOGI(TAG, "--- Traffic (since last read) ---");
        ESP_LOGI(TAG, "RX: %"PRIu32" pkts (UC=%"PRIu32" MC=%"PRIu32" BC=%"PRIu32")",
                 rx_total, mib.rx_unicast, mib.rx_multicast, mib.rx_broadcast);
        ESP_LOGI(TAG, "TX: %"PRIu32" pkts (UC=%"PRIu32" MC=%"PRIu32" BC=%"PRIu32")",
                 tx_total, mib.tx_unicast_pkts, mib.tx_multicast_pkts, mib.tx_broadcast_pkts);
        ESP_LOGI(TAG, "RX bytes: lo=%"PRIu32" hi=%"PRIu32,
                 mib.rx_lo_priority_byte, mib.rx_hi_priority_byte);
        ESP_LOGI(TAG, "TX bytes: lo=%"PRIu32" hi=%"PRIu32,
                 mib.tx_lo_priority_byte, mib.tx_hi_priority_byte);

        ESP_LOGI(TAG, "--- Errors ---");
        ESP_LOGI(TAG, "RX errors total: %"PRIu32, rx_errors);
        if (mib.rx_crc_error)        ESP_LOGW(TAG, "  CRC errors: %"PRIu32, mib.rx_crc_error);
        if (mib.rx_alignment_error)  ESP_LOGW(TAG, "  Alignment errors: %"PRIu32, mib.rx_alignment_error);
        if (mib.rx_symbol_error)     ESP_LOGW(TAG, "  Symbol errors: %"PRIu32, mib.rx_symbol_error);
        if (mib.rx_fragments)        ESP_LOGW(TAG, "  Fragments: %"PRIu32, mib.rx_fragments);
        if (mib.rx_jabbers)          ESP_LOGW(TAG, "  Jabbers: %"PRIu32, mib.rx_jabbers);
        if (mib.rx_undersize_pkt)    ESP_LOGW(TAG, "  Undersize: %"PRIu32, mib.rx_undersize_pkt);
        if (mib.rx_oversize)         ESP_LOGW(TAG, "  Oversize: %"PRIu32, mib.rx_oversize);

        ESP_LOGI(TAG, "TX errors total: %"PRIu32, tx_errors);
        if (mib.tx_late_collision)       ESP_LOGW(TAG, "  Late collision: %"PRIu32, mib.tx_late_collision);
        if (mib.tx_excessive_collision)  ESP_LOGW(TAG, "  Excessive collision: %"PRIu32, mib.tx_excessive_collision);
        if (mib.tx_total_collision)      ESP_LOGI(TAG, "  Total collision: %"PRIu32, mib.tx_total_collision);
        if (mib.tx_deferred)             ESP_LOGI(TAG, "  Deferred: %"PRIu32, mib.tx_deferred);

        ESP_LOGI(TAG, "--- Flow Control ---");
        ESP_LOGI(TAG, "RX pause: %"PRIu32", TX pause: %"PRIu32,
                 mib.rx_pause_pkts, mib.tx_pause_pkts);
    }

    /* Drop counters (cumulative since last reset, not read-clear) */
    ksz8863_port_drop_counters_t drops;
    if (ksz8863_diag_read_drop_counters(port_num, &drops) == ESP_OK) {
        ESP_LOGI(TAG, "--- Drops (cumulative since reset) ---");
        ESP_LOGI(TAG, "TX dropped: %"PRIu16", RX dropped: %"PRIu16,
                 drops.tx_drop_packets, drops.rx_drop_packets);
        if (drops.tx_drop_packets > 500 || drops.rx_drop_packets > 500) {
            ESP_LOGW(TAG, "High drop count — possible sustained resource exhaustion");
        }
    }

    ESP_LOGI(TAG, "=========================================");
    return ESP_OK;
}
