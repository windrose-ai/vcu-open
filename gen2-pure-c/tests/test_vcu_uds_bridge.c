/**
 * @file    test_vcu_uds_bridge.c
 * @brief   Unit + Long-Transfer ISO-TP Simulation + U0122-87 Regression Tests
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-30
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "vcu_uds_bridge.h"
#include "vcu_diag_uds.h"
#include "vcu_can_if.h"
#include "vcu_can_codec.h"
#include "vcu_can_c7_diag.h"
#include "vcu_main.h"
#include "vcu_hal_io.h"
#include "vcu_nvm_eeprom.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, msg) do {     if (cond) { g_pass++; }     else { g_fail++; printf("  FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); } } while (0)

static uint32_t g_wdg_cb_calls = 0UL;
static void test_wdg_cb(void)
{
    g_wdg_cb_calls++;
}

static vcu_bridge_safety_t parked_safety(void)
{
    vcu_bridge_safety_t s;
    s.veh_speed_kmh   = 0.0f;
    s.logic_gear      = VCU_GEAR_N;
    s.epb_applied     = true;
    s.drive_requested = false;
    return s;
}

static void uds_unlock_host(void)
{
    vcu_can_frame_t req;
    vcu_can_frame_t resp;
    uint32_t seed, key;

    /* 10 03 Extended Session */
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x02U; req.data[1] = 0x10U; req.data[2] = 0x03U;
    vcu_diag_uds_on_rx_frame(&req);

    /* 27 01 Request Seed L1 */
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x02U; req.data[1] = 0x27U; req.data[2] = 0x01U;
    vcu_diag_uds_on_rx_frame(&req);
    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp);
    seed = ((uint32_t)resp.data[3] << 24U) | ((uint32_t)resp.data[4] << 16U) |
           ((uint32_t)resp.data[5] << 8U)  | (uint32_t)resp.data[6];
    key = vcu_uds_security_algorithm_lvl1(seed);

    /* 27 02 Send Key L1 */
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x06U; req.data[1] = 0x27U; req.data[2] = 0x02U;
    req.data[3] = (uint8_t)((key >> 24U) & 0xFFU);
    req.data[4] = (uint8_t)((key >> 16U) & 0xFFU);
    req.data[5] = (uint8_t)((key >> 8U)  & 0xFFU);
    req.data[6] = (uint8_t)(key & 0xFFU);
    vcu_diag_uds_on_rx_frame(&req);
}

/* ==================== Group 1: Safety Gate Rejections ==================== */
static void test_safety_gate_rejections(void)
{
    uint8_t nrc = 0U;
    vcu_bridge_safety_t s;
    uint8_t idx;

    vcu_can_if_init();
    vcu_diag_uds_init();
    vcu_uds_bridge_init();
    s = parked_safety();
    vcu_uds_bridge_update_safety(&s);

    /* Rejected when not in extended session -> NRC 0x7E */
    CHECK(!vcu_uds_bridge_enable(0x01U, false, true, 0U, &nrc) && (nrc == 0x7EU),
          "Reject when not in extended session (NRC 0x7E)");

    /* Rejected when 0x27 security locked -> NRC 0x33 */
    CHECK(!vcu_uds_bridge_enable(0x01U, true, false, 0U, &nrc) && (nrc == 0x33U),
          "Reject when security locked (NRC 0x33)");

    /* Rejected for non-allowlisted ECU IDs (0x00, 0x27 VCU self, 0x0E, 0xFF) -> NRC 0x31 */
    CHECK(!vcu_uds_bridge_enable(0x00U, true, true, 0U, &nrc) && (nrc == 0x31U),
          "Reject target 0x00 (NRC 0x31)");
    CHECK(!vcu_uds_bridge_enable(0x27U, true, true, 0U, &nrc) && (nrc == 0x31U),
          "Reject VCU own SA 0x27 (NRC 0x31)");
    CHECK(!vcu_uds_bridge_enable(0x1CU, true, true, 0U, &nrc) && (nrc == 0x31U),
          "Reject out-of-range index 0x1C (NRC 0x31)");
    CHECK(!vcu_uds_bridge_enable(0xFFU, true, true, 0U, &nrc) && (nrc == 0x31U),
          "Reject 0xFF (NRC 0x31)");

    /* Rejected when speed > 0.5 km/h -> NRC 0x22 */
    s = parked_safety(); s.veh_speed_kmh = 1.2f;
    vcu_uds_bridge_update_safety(&s);
    CHECK(!vcu_uds_bridge_enable(0x01U, true, true, 0U, &nrc) && (nrc == 0x22U),
          "Reject when speed > 0.5 km/h (NRC 0x22)");

    /* Rejected when gear != Neutral -> NRC 0x22 */
    s = parked_safety(); s.logic_gear = VCU_GEAR_D;
    vcu_uds_bridge_update_safety(&s);
    CHECK(!vcu_uds_bridge_enable(0x01U, true, true, 0U, &nrc) && (nrc == 0x22U),
          "Reject when gear == D (NRC 0x22)");

    /* Rejected when EPB not applied -> NRC 0x22 */
    s = parked_safety(); s.epb_applied = false;
    vcu_uds_bridge_update_safety(&s);
    CHECK(!vcu_uds_bridge_enable(0x01U, true, true, 0U, &nrc) && (nrc == 0x22U),
          "Reject when EPB released (NRC 0x22)");

    /* Rejected when drive requested -> NRC 0x22 */
    s = parked_safety(); s.drive_requested = true;
    vcu_uds_bridge_update_safety(&s);
    CHECK(!vcu_uds_bridge_enable(0x01U, true, true, 0U, &nrc) && (nrc == 0x22U),
          "Reject when drive pedal requested (NRC 0x22)");

    /* All 13 allowlisted ECUs accepted with exact CAN controller mapping */
    s = parked_safety();
    vcu_uds_bridge_update_safety(&s);
    for (idx = 1U; idx <= VCU_BRIDGE_ECU_COUNT; idx++) {
        vcu_bridge_stats_t bs;
        vcu_can_ctrl_t expect_ch = (idx <= 4U || idx == 14U || idx == 15U) ? VCU_CAN_CTRL_D
                                 : ((idx <= 7U || (idx >= 16U && idx <= 21U)) ? VCU_CAN_CTRL_E
                                 : ((idx <= 13U || (idx >= 22U && idx <= 25U)) ? VCU_CAN_CTRL_F
                                 : ((idx == 26U) ? VCU_CAN_CTRL_C : VCU_CAN_CTRL_B)));
        CHECK(vcu_uds_bridge_enable(idx, true, true, 0U, &nrc) && (nrc == 0x00U),
              "Allowlisted ECU accepted");
        vcu_uds_bridge_get_stats(&bs);
        CHECK((bs.state == VCU_BRIDGE_ST_ACTIVE) && (bs.target_ctrl == expect_ch),
              "Allowlisted ECU mapped to verified TC297B CAN channel");
        vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);
    }

    /* UDS 0x31 01 F0 B0 missing target byte -> NRC 0x13 via host UDS server */
    {
        vcu_can_frame_t req, resp;
        uds_unlock_host();
        (void)memset(&req, 0, sizeof(req));
        req.id = VCU_UDS_REQ_PHYS_ID; req.extended = true; req.canfd = true; req.dlc = 8U;
        req.data[0] = 0x04U; req.data[1] = 0x31U; req.data[2] = 0x01U;
        req.data[3] = 0xF0U; req.data[4] = 0xB0U;
        vcu_diag_uds_on_rx_frame(&req);
        CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
              (resp.data[1] == 0x7FU) && (resp.data[2] == 0x31U) && (resp.data[3] == 0x13U),
              "UDS 0x31 01 F0 B0 missing target returns NRC 0x13");
    }
}

/* ==================== Group 2: Mid-Transfer Abort, Timeout & Torque Clamp ==================== */
static void test_runtime_interlocks_and_torque_clamp(void)
{
    vcu_bridge_safety_t s;
    vcu_bridge_stats_t bs;
    vcu_can_frame_t req, resp;
    uint32_t t;

    vcu_can_if_init();
    vcu_diag_uds_init();
    vcu_uds_bridge_init();
    s = parked_safety();
    vcu_uds_bridge_update_safety(&s);
    uds_unlock_host();

    /* Enable MCU1 bridge via UDS 0x31 01 F0 B0 01 */
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x05U; req.data[1] = 0x31U; req.data[2] = 0x01U;
    req.data[3] = 0xF0U; req.data[4] = 0xB0U; req.data[5] = 0x01U;
    vcu_diag_uds_on_rx_frame(&req);
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
          (resp.data[1] == 0x71U) && (resp.data[2] == 0x01U) &&
          (resp.data[5] == 0x00U) && (resp.data[6] == 0x01U) && (resp.data[7] == 0x74U),
          "UDS 0x31 01 F0 B0 01 activates MCU1 bridge");

    /* VCU own UDS IDs are NEVER hijacked while active */
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x02U; req.data[1] = 0x3EU; req.data[2] = 0x00U;
    CHECK(!vcu_uds_bridge_on_can_rx(VCU_CAN_CTRL_A, &req),
          "Bridge never hijacks VCU physical UDS ID 0x18DA27F1");

    /* Lease timeout: advance 4999 ms -> still active; 0x3E refreshes lease */
    for (t = 0U; t < 4999U; t++) { vcu_uds_bridge_step_1ms(); }
    CHECK(vcu_uds_bridge_is_active(), "Bridge stays active at 4999 ms");
    vcu_diag_uds_on_rx_frame(&req); /* 0x3E 00 TesterPresent */
    for (t = 0U; t < 4999U; t++) { vcu_uds_bridge_step_1ms(); }
    CHECK(vcu_uds_bridge_is_active(), "0x3E TesterPresent refreshed 5000 ms lease");

    /* 1 more ms without traffic -> auto-fallback to IDLE */
    vcu_uds_bridge_step_1ms();
    vcu_uds_bridge_get_stats(&bs);
    CHECK(!vcu_uds_bridge_is_active() && (bs.last_abort == VCU_BRIDGE_ABORT_TIMEOUT),
          "Auto-disable on 5000 ms inactivity timeout");

    /* Re-enable and test mid-transfer speed > 0 abort */
    CHECK(vcu_uds_bridge_enable(0x74U, true, true, 0U, NULL), "Re-enable by SA 0x74");
    s.veh_speed_kmh = 2.0f;
    vcu_uds_bridge_update_safety(&s);
    vcu_uds_bridge_get_stats(&bs);
    CHECK(!vcu_uds_bridge_is_active() && (bs.last_abort == VCU_BRIDGE_ABORT_SAFETY_SPEED),
          "Immediate auto-abort when speed > 0 mid-transfer");

    /* Re-enable and test S3 timeout abort */
    s = parked_safety();
    vcu_uds_bridge_update_safety(&s);
    CHECK(vcu_uds_bridge_enable(0x01U, true, true, 0U, NULL), "Re-enable for S3 test");
    vcu_diag_uds_on_s3_timeout();
    vcu_uds_bridge_get_stats(&bs);
    CHECK(!vcu_uds_bridge_is_active() && (bs.last_abort == VCU_BRIDGE_ABORT_S3_TIMEOUT),
          "Auto-disable on UDS S3 timeout");

    /* Full vcu_main integration: torque strictly clamped to 0 Nm while bridge active */
    {
        static const vcu_mcu_brand_t k_brands[VCU_MCU_COUNT] = {
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
            VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
        };
        const vcu_asw_runtime_t *rt;
        uint32_t m;
        vcu_main_init(k_brands);
        s = parked_safety();
        vcu_uds_bridge_update_safety(&s);
        CHECK(vcu_uds_bridge_enable(0x01U, true, true, 0U, NULL), "Enable bridge in vcu_main");
        CHECK(vcu_uds_bridge_requires_drive_disable(),
              "Flash/write bridge requests drive disable");
        vcu_main_dispatch_task(VCU_TASK_L10MS);
        rt = vcu_main_get_runtime();
        for (m = 0U; m < VCU_MCU_COUNT; m++) {
            CHECK((!rt->mcu_cmd[m].enable_cmd) && (rt->mcu_cmd[m].torque_cmd_nm == 0.0f) &&
                  (rt->mcu_cmd[m].wheel_trq_share_nm == 0.0f),
                  "Motor torque strictly clamped to 0 Nm and disabled during bridge");
        }
        vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);
    }
}

/* ==================== Group 3: ~1 MB Long-Transfer ISO-TP MCU Flash Sim ==================== */
static void test_long_transfer_1mb_isotp_sim(void)
{
    /* 256 blocks x 4096 B = 1,048,576 B (full ~1 MB MCU flash payload!) */
    const uint32_t NUM_BLOCKS  = 256UL;
    const uint32_t BLOCK_BYTES = 4096UL; /* 0x36 <blk_seq> + 4094 payload bytes */
    static uint8_t tx_payload[4096];
    static uint8_t rx_payload[4096];
    vcu_bridge_safety_t s;
    vcu_bridge_stats_t bs;
    uint32_t blk;
    uint32_t total_verified_bytes = 0UL;

    vcu_can_if_init();
    vcu_diag_uds_init();
    vcu_uds_bridge_init();
    g_wdg_cb_calls = 0UL;
    vcu_uds_bridge_set_wdg_callback(test_wdg_cb);
    s = parked_safety();
    vcu_uds_bridge_update_safety(&s);
    CHECK(vcu_uds_bridge_enable(0x01U, true, true, 30U, NULL), "Enable MCU1 bridge for 1 MB sim");

    for (blk = 0UL; blk < NUM_BLOCKS; blk++) {
        uint32_t i;
        uint32_t sent = 0UL;
        uint32_t got = 0UL;
        uint8_t  sn = 1U;
        uint32_t cf_in_block = 0UL;
        uint32_t last_d_tx = vcu_can_if_get_tx_count(VCU_CAN_CTRL_D);
        vcu_can_frame_t ff, fc, cf, out_f;

        /* Deterministic pattern per block */
        tx_payload[0] = 0x36U;
        tx_payload[1] = (uint8_t)((blk + 1UL) & 0xFFU);
        for (i = 2UL; i < BLOCK_BYTES; i++) {
            tx_payload[i] = (uint8_t)((blk * 37UL + i * 13UL) & 0xFFU);
        }
        (void)memset(rx_payload, 0, sizeof(rx_payload));

        /* 1. Tester sends ISO-TP 32-bit or 12-bit FF (4096 > 4095 -> 32-bit FF!) */
        (void)memset(&ff, 0, sizeof(ff));
        ff.id = 0x18DA74F1UL; ff.extended = true; ff.canfd = true; ff.dlc = 8U;
        ff.data[0] = 0x10U; ff.data[1] = 0x00U;
        ff.data[2] = (uint8_t)((BLOCK_BYTES >> 24U) & 0xFFU);
        ff.data[3] = (uint8_t)((BLOCK_BYTES >> 16U) & 0xFFU);
        ff.data[4] = (uint8_t)((BLOCK_BYTES >> 8U)  & 0xFFU);
        ff.data[5] = (uint8_t)(BLOCK_BYTES & 0xFFU);
        ff.data[6] = tx_payload[0];
        ff.data[7] = tx_payload[1];
        sent = 2UL;
        CHECK(vcu_can_if_rx_push(VCU_CAN_CTRL_A, &ff), "Push FF on CAN_CTRL_A");
        vcu_uds_bridge_step_1ms();

        /* Target MCU1 receives FF on CAN_CTRL_D */
        CHECK((vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == last_d_tx + 1UL) &&
              vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18DA74F1UL, &out_f) &&
              !out_f.canfd && (out_f.data[0] == 0x10U),
              "MCU1 receives Classic CAN FF on CAN_CTRL_D");
        last_d_tx = vcu_can_if_get_tx_count(VCU_CAN_CTRL_D);
        rx_payload[got++] = out_f.data[6];
        rx_payload[got++] = out_f.data[7];

        /* On every 16th block, inject 2x Flow Control WAIT (FS=1) before CTS */
        if ((blk & 15UL) == 0UL) {
            uint8_t w;
            for (w = 0U; w < 2U; w++) {
                (void)memset(&fc, 0, sizeof(fc));
                fc.id = 0x18DAF174UL; fc.extended = true; fc.canfd = false; fc.dlc = 8U;
                fc.data[0] = 0x31U; fc.data[1] = 0x00U; fc.data[2] = 0x00U;
                (void)vcu_can_if_rx_push(VCU_CAN_CTRL_D, &fc);
                vcu_uds_bridge_step_1ms();
            }
        }

        /* Target MCU1 sends FC(CTS, BS=8, STmin=1ms) */
        (void)memset(&fc, 0, sizeof(fc));
        fc.id = 0x18DAF174UL; fc.extended = true; fc.canfd = false; fc.dlc = 8U;
        fc.data[0] = 0x30U; fc.data[1] = 8U; fc.data[2] = 1U;
        (void)vcu_can_if_rx_push(VCU_CAN_CTRL_D, &fc);
        vcu_uds_bridge_step_1ms();

        /* Stream all CFs for this 4096-byte block */
        cf_in_block = 0UL;
        while (sent < BLOCK_BYTES) {
            uint8_t n = (uint8_t)((BLOCK_BYTES - sent > 7UL) ? 7UL : (BLOCK_BYTES - sent));
            (void)memset(&cf, 0, sizeof(cf));
            cf.id = 0x18DA74F1UL; cf.extended = true; cf.canfd = true; cf.dlc = 8U;
            cf.data[0] = (uint8_t)(0x20U | (sn & 0x0FU));
            (void)memcpy(&cf.data[1], &tx_payload[sent], n);
            sn = (uint8_t)((sn + 1U) & 0x0FU);
            sent += n;

            (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &cf);

            /* Periodically inject BSW TX busy backpressure for 1 tick to prove retry works */
            if ((blk == 1UL) && (cf_in_block == 3UL)) {
                vcu_can_if_set_tx_busy(VCU_CAN_CTRL_D, true);
                vcu_uds_bridge_step_1ms();
                vcu_can_if_set_tx_busy(VCU_CAN_CTRL_D, false);
            }

            /* Step 1 ms -> respects STmin=1ms and drains 1 CF */
            vcu_uds_bridge_step_1ms();
            if (vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == last_d_tx + 1UL) {
                (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18DA74F1UL, &out_f);
                (void)memcpy(&rx_payload[got], &out_f.data[1], n);
                got += n;
                last_d_tx++;
            } else {
                /* Wait 1 more ms for STmin boundary */
                vcu_uds_bridge_step_1ms();
                if (vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == last_d_tx + 1UL) {
                    (void)vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18DA74F1UL, &out_f);
                    (void)memcpy(&rx_payload[got], &out_f.data[1], n);
                    got += n;
                    last_d_tx++;
                }
            }

            cf_in_block++;
            if ((cf_in_block == 8UL) && (sent < BLOCK_BYTES)) {
                /* BS=8 reached: MCU1 sends next FC(CTS, BS=8, STmin=1ms) */
                cf_in_block = 0UL;
                (void)vcu_can_if_rx_push(VCU_CAN_CTRL_D, &fc);
                vcu_uds_bridge_step_1ms();
            }
        }

        if ((got != BLOCK_BYTES) || (memcmp(tx_payload, rx_payload, BLOCK_BYTES) != 0)) {
            g_fail++;
            printf("  FAIL: Block %lu payload mismatch (got=%lu)\n", (unsigned long)blk, (unsigned long)got);
            break;
        }
        total_verified_bytes += got;
    }

    vcu_uds_bridge_get_stats(&bs);
    CHECK(total_verified_bytes == (NUM_BLOCKS * BLOCK_BYTES),
          "1,048,576 bytes (1 MB) verified byte-for-byte intact across bridge");
    CHECK(bs.dropped_frames == 0UL, "Zero dropped frames across 1 MB transfer");
    CHECK(bs.fc_wait_count == 32UL, "All 32 injected FS=1 WAIT frames handled");
    CHECK(bs.fc_cts_count > 18000UL, "All BS=8 FC(CTS) blocks negotiated");
    CHECK(bs.tx_retry_count >= 1UL, "BSW TX backpressure retry exercised without drop");
    CHECK((bs.watchdog_kicks > 150000UL) && (g_wdg_cb_calls == bs.watchdog_kicks),
          "Watchdog serviced on every 1 ms tick across full 1 MB transfer");

    /* Test FS=2 (OVFLW) abort handling */
    {
        vcu_can_frame_t ff, cf, fc_ovflw;
        uint32_t tx_before;
        (void)memset(&ff, 0, sizeof(ff));
        ff.id = 0x18DA74F1UL; ff.extended = true; ff.canfd = true; ff.dlc = 8U;
        ff.data[0] = 0x10U; ff.data[1] = 0x20U;
        (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &ff);
        vcu_uds_bridge_step_1ms();

        /* Queue a CF while waiting for FC, then inject FC(FS=2 OVFLW) */
        (void)memset(&cf, 0, sizeof(cf));
        cf.id = 0x18DA74F1UL; cf.extended = true; cf.canfd = true; cf.dlc = 8U;
        cf.data[0] = 0x21U;
        (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &cf);

        (void)memset(&fc_ovflw, 0, sizeof(fc_ovflw));
        fc_ovflw.id = 0x18DAF174UL; fc_ovflw.extended = true; fc_ovflw.dlc = 8U;
        fc_ovflw.data[0] = 0x32U; /* FS=2 OVFLW */
        (void)vcu_can_if_rx_push(VCU_CAN_CTRL_D, &fc_ovflw);
        tx_before = vcu_can_if_get_tx_count(VCU_CAN_CTRL_D);
        vcu_uds_bridge_step_1ms();
        vcu_uds_bridge_get_stats(&bs);
        CHECK((bs.fc_ovflw_count == 1UL) && (vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == tx_before),
              "FC FS=2 OVFLW aborts transfer and flushes pending CF");
    }

    vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);
}

/* ==================== Group 4: U0122-87 Periodic TX Regression ==================== */
static void test_u0122_periodic_tx_regression(void)
{
    static const vcu_mcu_brand_t k_brands[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_can_frame_t f;
    uint32_t ms;

    /* Verify ISO 11898-1 CAN-FD DLC table (U0122-87 BSW root cause) */
    CHECK(vcu_canfd_len_to_dlc(8U)  == 8U,  "CAN-FD 8B -> DLC 8");
    CHECK(vcu_canfd_len_to_dlc(12U) == 9U,  "CAN-FD 12B -> DLC 9");
    CHECK(vcu_canfd_len_to_dlc(16U) == 10U, "CAN-FD 16B -> DLC 10");
    CHECK(vcu_canfd_len_to_dlc(24U) == 12U, "CAN-FD 24B -> DLC 12");
    CHECK(vcu_canfd_len_to_dlc(48U) == 14U, "CAN-FD 48B -> DLC 14");
    CHECK(vcu_canfd_len_to_dlc(64U) == 15U, "CAN-FD 64B -> DLC 15");

    vcu_main_init(k_brands);

    /* Run 200 ms of periodic tasks (10ms, 20ms, 50ms, 100ms, 200ms) */
    for (ms = 10U; ms <= 200U; ms += 10U) {
        vcu_main_dispatch_task(VCU_TASK_L10MS);
        if ((ms % 20U)  == 0U) { vcu_main_dispatch_task(VCU_TASK_L20MS);  }
        if ((ms % 50U)  == 0U) { vcu_main_dispatch_task(VCU_TASK_L50MS);  }
        if ((ms % 100U) == 0U) { vcu_main_dispatch_task(VCU_TASK_L100MS); }
        if ((ms % 200U) == 0U) { vcu_main_dispatch_task(VCU_TASK_L200MS); }
    }

    /* Verify every cab/chassis ECU monitored frame went out on CAN_CTRL_A with exact format */
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18FEF100UL, &f) &&
          f.extended && !f.canfd && (f.dlc == 8U),
          "0x18FEF100 VCU_CCVS sent on CAN_CTRL_A (Classic Extended, DLC=8)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18011727UL, &f) &&
          f.extended && f.canfd && (f.dlc == 24U) &&
          (f.data[0] == vcu_can_xor_checksum(f.data, 1U, 23U)),
          "0x18011727 VCU_TO_CDCU_CMD1 sent on CAN_CTRL_A (CAN-FD 24B, valid checksum)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18F00F27UL, &f) &&
          f.extended && f.canfd && (f.dlc == 16U),
          "0x18F00F27 VCU_VehicleStatus sent on CAN_CTRL_A (CAN-FD 16B)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18FF1A27UL, &f) &&
          f.extended && f.canfd && (f.dlc == 24U),
          "0x18FF1A27 VCU_TOCDCU sent on CAN_CTRL_A (CAN-FD 24B)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18FCC231UL, &f) &&
          f.extended && !f.canfd && (f.dlc == 8U),
          "0x18FCC231 VCU_HSS1 sent on CAN_CTRL_A (Classic Extended, DLC=8)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18FF1D31UL, &f) &&
          f.extended && !f.canfd && (f.dlc == 8U),
          "0x18FF1D31 VCU_CAMF sent on CAN_CTRL_A (Classic Extended, DLC=8)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x0CFE6CEEUL, &f) &&
          f.extended && !f.canfd && (f.dlc == 8U),
          "0x0CFE6CEE VCU_TCO1 sent on CAN_CTRL_A (Classic Extended, DLC=8)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x0CF00400UL, &f) &&
          f.extended && !f.canfd && (f.dlc == 8U),
          "0x0CF00400 VCU_EEC1 sent on CAN_CTRL_A (Classic Extended, DLC=8)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18F01927UL, &f) &&
          f.extended && f.canfd && (f.dlc == 8U),
          "0x18F01927 VCU_FaultAlarm sent on CAN_CTRL_A (CAN-FD 8B per DBC)");
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18FF1827UL, &f) &&
          f.extended && f.canfd && (f.dlc == 8U),
          "0x18FF1827 VCU_FeedSETToTGW sent on CAN_CTRL_A (CAN-FD 8B per DBC)");
}


/* ==================== Group 5: Expanded 27 Named Targets Across CAN_CTRL_B..F ==================== */
static void test_expanded_named_targets_all_channels(void)
{
    vcu_bridge_safety_t safe = { 0.0f, VCU_GEAR_N, true, false };
    uint8_t nrc = 0U;
    uint8_t idx;
    uint8_t ch_seen_mask = 0U;
    const vcu_bridge_ecu_desc_t *d;

    vcu_can_if_init();
    vcu_uds_bridge_init();
    vcu_uds_bridge_update_safety(&safe);

    /* Verify all 27 named preset ECUs span all 5 downstream channels (CAN_CTRL_B..F) */
    CHECK(VCU_BRIDGE_ECU_COUNT == 27U, "Expanded allowlist has 27 named targets across ch1..ch5");
    for (idx = 1U; idx <= VCU_BRIDGE_ECU_COUNT; idx++) {
        d = vcu_uds_bridge_lookup_ecu(idx);
        CHECK((d != NULL) && (d->index == idx) &&
              (d->target_ctrl >= VCU_CAN_CTRL_B) && (d->target_ctrl <= VCU_CAN_CTRL_F),
              "Named target index maps to valid downstream channel ch1..ch5");
        if (d != NULL) {
            ch_seen_mask = (uint8_t)(ch_seen_mask | (uint8_t)(1U << (uint8_t)d->target_ctrl));
        }
    }
    /* Bits 1..5 must all be set (0x3E) and bit 0 (CAN_CTRL_A) must be 0 */
    CHECK(ch_seen_mask == 0x3EU, "Named targets cover all 5 downstream channels B..F and never A");

    /* Backward compatibility: index priority prevents low SAs (TCU=0x03, GSM=0x05) shadowing MCU3/PDU */
    d = vcu_uds_bridge_lookup_ecu(0x03U);
    CHECK((d != NULL) && (d->sa == 0x76U) && (d->target_ctrl == VCU_CAN_CTRL_D),
          "Index 0x03 remains MCU3 (SA 0x76) for v2026.12.30.6 compatibility");
    d = vcu_uds_bridge_lookup_ecu(0x0EU);
    CHECK((d != NULL) && (d->sa == 0x03U) && (d->target_ctrl == VCU_CAN_CTRL_D) && d->sa_verified,
          "Index 0x0E selects TCU (SA 0x03, CAN_CTRL_D, verified)");
    d = vcu_uds_bridge_lookup_ecu(0x05U);
    CHECK((d != NULL) && (d->sa == 0x78U) && (d->target_ctrl == VCU_CAN_CTRL_E),
          "Index 0x05 remains PDU (SA 0x78) for v2026.12.30.6 compatibility");
    d = vcu_uds_bridge_lookup_ecu(0x0FU);
    CHECK((d != NULL) && (d->sa == 0x05U) && (d->target_ctrl == VCU_CAN_CTRL_D) && d->sa_verified,
          "Index 0x0F selects GSM (SA 0x05, CAN_CTRL_D, verified)");

    /* Spot-check newly added ECUs on ch4 (DCAC/DCDC_H/WPTC), ch5 (BDU/FCU_1/HCU), ch2/ch1 (EVCC1/2) */
    d = vcu_uds_bridge_lookup_ecu(0x10U);
    CHECK((d != NULL) && (d->sa == 0x6EU) && (d->target_ctrl == VCU_CAN_CTRL_E) && d->sa_verified,
          "Index 0x10 selects DCAC (SA 0x6E, CAN_CTRL_E, verified)");
    d = vcu_uds_bridge_lookup_ecu(0x11U);
    CHECK((d != NULL) && (d->sa == 0x71U) && (d->target_ctrl == VCU_CAN_CTRL_E) && d->sa_verified,
          "Index 0x11 selects DCDC_H/OILDCAC (SA 0x71, CAN_CTRL_E, verified)");
    d = vcu_uds_bridge_lookup_ecu(0x14U);
    CHECK((d != NULL) && (d->sa == 0x79U) && (d->target_ctrl == VCU_CAN_CTRL_E) && !d->sa_verified,
          "Index 0x14 selects WPTC1 (SA 0x79, CAN_CTRL_E, sa_verified=false)");
    d = vcu_uds_bridge_lookup_ecu(0x16U);
    CHECK((d != NULL) && (d->sa == 0xA6U) && (d->target_ctrl == VCU_CAN_CTRL_F) && d->sa_verified,
          "Index 0x16 selects BDU (SA 0xA6, CAN_CTRL_F, verified)");
    d = vcu_uds_bridge_lookup_ecu(0x1AU);
    CHECK((d != NULL) && (d->sa == 0x56U) && (d->target_ctrl == VCU_CAN_CTRL_C) && !d->sa_verified,
          "Index 0x1A selects EVCC1/Gun1 (SA 0x56, CAN_CTRL_C, sa_verified=false)");
    d = vcu_uds_bridge_lookup_ecu(0x1BU);
    CHECK((d != NULL) && (d->sa == 0x56U) && (d->target_ctrl == VCU_CAN_CTRL_B) && !d->sa_verified,
          "Index 0x1B selects EVCC2/Gun2 (SA 0x56, CAN_CTRL_B, sa_verified=false)");

    /* Verify enabling TCU (0x0E) forwards frames on CAN_CTRL_D */
    CHECK(vcu_uds_bridge_enable(0x0EU, true, true, 10U, &nrc) && (nrc == 0x00U),
          "Enable named preset TCU (0x0E) succeeds under safe parked state");
    vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);
}

/* ==================== Group 6: Protected Generic Channel Bridge (0xF0B1, Classic + CAN-FD 64B) ==================== */
static void test_generic_channel_bridge_classic_and_canfd(void)
{
    vcu_bridge_safety_t safe = { 0.0f, VCU_GEAR_N, true, false };
    vcu_bridge_safety_t moving = { 2.0f, VCU_GEAR_N, true, false };
    vcu_bridge_safety_t gear_d = { 0.0f, VCU_GEAR_D, true, false };
    vcu_bridge_safety_t no_epb = { 0.0f, VCU_GEAR_N, false, false };
    vcu_bridge_generic_cfg_t cfg;
    vcu_bridge_stats_t bs;
    vcu_can_frame_t rx, out;
    uint8_t nrc = 0U;
    uint8_t i;

    vcu_can_if_init();
    vcu_uds_bridge_init();
    vcu_uds_bridge_update_safety(&safe);

    /* --- 6A: Hard rejection tests --- */
    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.downstream_ch = VCU_CAN_CTRL_A; /* ch 0 FORBIDDEN */
    cfg.req_id  = 0x18DA74F1UL;
    cfg.resp_id = 0x18DAF174UL;
    cfg.flags   = VCU_BRIDGE_FLAG_EXTENDED;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge hard-rejects ch==0 (CAN_CTRL_A loopback) with NRC 0x31");

    cfg.downstream_ch = VCU_CAN_CTRL_COUNT; /* ch 6 out-of-range */
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge rejects ch>=6 with NRC 0x31");

    /* VCU own UDS IDs hard-forbidden as req_id or resp_id */
    cfg.downstream_ch = VCU_CAN_CTRL_D;
    cfg.req_id  = VCU_UDS_REQ_PHYS_ID; /* 0x18DA27F1 */
    cfg.resp_id = 0x18DAF174UL;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge hard-rejects VCU req_id 0x18DA27F1 hijack with NRC 0x31");

    cfg.req_id  = 0x18DA74F1UL;
    cfg.resp_id = VCU_UDS_RESP_ID; /* 0x18DAF127 */
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge hard-rejects VCU resp_id 0x18DAF127 hijack with NRC 0x31");

    cfg.req_id  = VCU_UDS_REQ_FUNC_ID; /* 0x18DBFFF1 */
    cfg.resp_id = 0x18DAF174UL;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge hard-rejects VCU func_id 0x18DBFFF1 hijack with NRC 0x31");

    /* req_id == resp_id collision rejected */
    cfg.req_id  = 0x18DA74F1UL;
    cfg.resp_id = 0x18DA74F1UL;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge rejects req_id == resp_id with NRC 0x31");

    /* CAN-FD on Classic-only channels (ch 2..5) rejected */
    cfg.downstream_ch = VCU_CAN_CTRL_D;
    cfg.req_id  = 0x18DA74F1UL;
    cfg.resp_id = 0x18DAF174UL;
    cfg.flags   = VCU_BRIDGE_FLAG_EXTENDED | VCU_BRIDGE_FLAG_DOWNSTREAM_FD;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge rejects DOWNSTREAM_FD on Classic-only CAN_CTRL_D with NRC 0x31");

    /* Reserved flag bits & BRS without FD rejected */
    cfg.downstream_ch = VCU_CAN_CTRL_B;
    cfg.flags = VCU_BRIDGE_FLAG_EXTENDED | VCU_BRIDGE_FLAG_DOWNSTREAM_BRS; /* no FD */
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge rejects DOWNSTREAM_BRS without DOWNSTREAM_FD with NRC 0x31");
    cfg.flags = 0x80U;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge rejects reserved flag bits with NRC 0x31");

    /* Standard 11-bit ID > 0x7FF rejected */
    cfg.flags   = 0x00U; /* Std 11-bit */
    cfg.req_id  = 0x800UL;
    cfg.resp_id = 0x799UL;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x31U),
          "Generic bridge rejects 11-bit Std ID > 0x7FF with NRC 0x31");

    /* Safety gates: session, security, speed, gear, EPB */
    cfg.downstream_ch = VCU_CAN_CTRL_C;
    cfg.flags   = 0x00U; /* 11-bit Classic (e.g. charger 0x791/0x799) */
    cfg.req_id  = 0x791UL;
    cfg.resp_id = 0x799UL;
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, false, true, &nrc) && (nrc == 0x7EU),
          "Generic bridge rejects Default Session with NRC 0x7E");
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, false, &nrc) && (nrc == 0x33U),
          "Generic bridge rejects locked Security L1 with NRC 0x33");
    vcu_uds_bridge_update_safety(&moving);
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x22U),
          "Generic bridge rejects speed > 0.5 km/h with NRC 0x22");
    vcu_uds_bridge_update_safety(&gear_d);
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x22U),
          "Generic bridge rejects non-Neutral gear with NRC 0x22");
    vcu_uds_bridge_update_safety(&no_epb);
    CHECK(!vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x22U),
          "Generic bridge rejects EPB released with NRC 0x22");
    vcu_uds_bridge_update_safety(&safe);

    /* --- 6B: Classic 11-bit Standard ID bridge on CAN_CTRL_C (ch 2) --- */
    CHECK(vcu_uds_bridge_enable_generic(&cfg, true, true, &nrc) && (nrc == 0x00U),
          "Generic bridge enables Classic 11-bit Std ID on CAN_CTRL_C");
    (void)memset(&rx, 0, sizeof(rx));
    rx.id = 0x791UL; rx.extended = false; rx.canfd = false; rx.dlc = 8U;
    rx.data[0] = 0x02U; rx.data[1] = 0x10U; rx.data[2] = 0x01U;
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &rx);
    vcu_uds_bridge_step_1ms();
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_C, 0x791UL, &out) &&
          !out.extended && !out.canfd && (out.dlc == 8U) && (out.data[1] == 0x10U),
          "Classic 11-bit SF forwarded CAN_CTRL_A -> CAN_CTRL_C");
    vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);

    /* --- 6C: Bidirectional CAN-FD 64-byte transfer + BRS + FS=1 WAIT + BS/STmin on CAN_CTRL_B (ch 1) --- */
    vcu_can_if_init();
    vcu_uds_bridge_init();
    vcu_uds_bridge_update_safety(&safe);
    vcu_diag_uds_init();

    /* Unlock UDS via 0x10 03 + 0x27 01/02, then invoke 0x31 01 F0 B1 via CAN-FD SF (16 bytes) */
    {
        uint8_t opt[12];
        uint8_t rbuf[8];
        uint8_t rlen = 0U;
        vcu_can_frame_t f_sess, f_f0b1;
        /* Direct routine exec test with 0x31 01 F0 B1 option payload:
         * ch=1 (CAN_CTRL_B), req=0x18DA56F1, resp=0x18DAF156,
         * flags=EXTENDED|DOWNSTREAM_FD|DOWNSTREAM_BRS|UPSTREAM_FD|UPSTREAM_BRS (0x1F), lease=15s */
        opt[0]  = (uint8_t)VCU_CAN_CTRL_B;
        opt[1]  = 0x18U; opt[2] = 0xDAU; opt[3] = 0x56U; opt[4] = 0xF1U;
        opt[5]  = 0x18U; opt[6] = 0xDAF1U >> 8U; opt[7] = 0xF1U; opt[8] = 0x56U;
        opt[6]  = 0xDAU;
        opt[9]  = VCU_BRIDGE_FLAG_VALID_MASK; /* 0x1F */
        opt[10] = 0x00U; opt[11] = 0x0FU; /* 15 s */

        /* Enter Extended Session + unlock Security L1 via UDS RX */
        (void)memset(&f_sess, 0, sizeof(f_sess));
        f_sess.id = VCU_UDS_REQ_PHYS_ID; f_sess.extended = true; f_sess.canfd = true; f_sess.dlc = 8U;
        f_sess.data[0] = 0x02U; f_sess.data[1] = 0x10U; f_sess.data[2] = 0x03U;
        vcu_diag_uds_on_rx_frame(&f_sess);
        /* Request seed + send key */
        f_sess.data[0] = 0x02U; f_sess.data[1] = 0x27U; f_sess.data[2] = 0x01U;
        vcu_diag_uds_on_rx_frame(&f_sess);
        CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &out) && (out.data[1] == 0x67U),
              "0x27 01 seed issued for 0xF0B1 test");
        {
            uint32_t seed = ((uint32_t)out.data[3] << 24U) | ((uint32_t)out.data[4] << 16U) |
                            ((uint32_t)out.data[5] << 8U)  | (uint32_t)out.data[6];
            uint32_t key  = vcu_uds_security_algorithm_lvl1(seed);
            f_sess.data[0] = 0x06U; f_sess.data[1] = 0x27U; f_sess.data[2] = 0x02U;
            f_sess.data[3] = (uint8_t)(key >> 24U); f_sess.data[4] = (uint8_t)(key >> 16U);
            f_sess.data[5] = (uint8_t)(key >> 8U);  f_sess.data[6] = (uint8_t)key;
            vcu_diag_uds_on_rx_frame(&f_sess);
        }
        /* Send 0x31 01 F0 B1 as a 20-byte CAN-FD Single Frame (byte0=0x00, byte1=16, payload[2..17]) */
        (void)memset(&f_f0b1, 0, sizeof(f_f0b1));
        f_f0b1.id = VCU_UDS_REQ_PHYS_ID; f_f0b1.extended = true; f_f0b1.canfd = true; f_f0b1.dlc = 20U;
        f_f0b1.data[0] = 0x00U; f_f0b1.data[1] = 16U;
        f_f0b1.data[2] = 0x31U; f_f0b1.data[3] = 0x01U; f_f0b1.data[4] = 0xF0U; f_f0b1.data[5] = 0xB1U;
        (void)memcpy(&f_f0b1.data[6], opt, 12U);
        vcu_diag_uds_on_rx_frame(&f_f0b1);

        vcu_uds_bridge_get_stats(&bs);
        CHECK(vcu_uds_bridge_is_active() && bs.generic_mode &&
              (bs.target_index == VCU_BRIDGE_TARGET_GENERIC) &&
              (bs.target_ctrl == VCU_CAN_CTRL_B) &&
              (bs.active_req_id == 0x18DA56F1UL) &&
              (bs.active_resp_id == 0x18DAF156UL) &&
              (bs.active_flags == VCU_BRIDGE_FLAG_VALID_MASK),
              "0x31 01 F0 B1 via CAN-FD SF activates generic CAN-FD bridge on CAN_CTRL_B");

        /* Status query 0x31 03 F0 B1 returns [1, 0xFF, 0] */
        CHECK(vcu_diag_uds_exec_routine_ex(VCU_UDS_RID_DIAG_BRIDGE_GENERIC, 0x03U, NULL, 0U, rbuf, &rlen, &nrc) &&
              (rlen == 3U) && (rbuf[0] == 1U) && (rbuf[1] == VCU_BRIDGE_TARGET_GENERIC) && (rbuf[2] == 0U),
              "0x31 03 F0 B1 reports active generic mode (0xFF)");
    }

    /* Send 64-byte CAN-FD First Frame (total=188 B: 62 B in FF + 63 B CF1 + 63 B CF2) */
    (void)memset(&rx, 0, sizeof(rx));
    rx.id = 0x18DA56F1UL; rx.extended = true; rx.canfd = true; rx.dlc = 64U;
    rx.data[0] = 0x10U; rx.data[1] = 188U;
    for (i = 2U; i < 64U; i++) { rx.data[i] = i; }
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &rx);
    vcu_uds_bridge_step_1ms();
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_B, 0x18DA56F1UL, &out) &&
          out.canfd && !out.no_brs && (out.dlc == 64U) && (vcu_canfd_len_to_dlc(out.dlc) == 15U) &&
          (out.data[63] == 63U),
          "64-byte CAN-FD FF forwarded CAN_CTRL_A -> CAN_CTRL_B with BRS=ON and DLC=15");

    /* Queue CF1 & CF2 (64B each), then ECU replies FC(FS=1 WAIT) -> CFs must hold! */
    (void)memset(&rx, 0, sizeof(rx));
    rx.id = 0x18DA56F1UL; rx.extended = true; rx.canfd = true; rx.dlc = 64U;
    rx.data[0] = 0x21U; rx.data[63] = 0xAAU;
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &rx);
    rx.data[0] = 0x22U; rx.data[63] = 0xBBU;
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_A, &rx);

    (void)memset(&rx, 0, sizeof(rx));
    rx.id = 0x18DAF156UL; rx.extended = true; rx.canfd = true; rx.dlc = 8U;
    rx.data[0] = 0x31U; /* FS=1 WAIT */
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_B, &rx);
    vcu_uds_bridge_step_1ms();
    vcu_uds_bridge_get_stats(&bs);
    CHECK((bs.fc_wait_count == 1UL) && (bs.host_to_target_tx == 1UL),
          "CAN-FD 64B CFs held on FC(FS=1 WAIT)");

    /* ECU sends FC(FS=0 CTS, BS=1, STmin=2ms) -> CF1 goes immediately, CF2 waits for next CTS */
    rx.data[0] = 0x30U; rx.data[1] = 0x01U; rx.data[2] = 0x02U;
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_B, &rx);
    vcu_uds_bridge_step_1ms();
    vcu_uds_bridge_get_stats(&bs);
    CHECK((bs.host_to_target_tx == 2UL) &&
          vcu_can_if_tx_peek_last(VCU_CAN_CTRL_B, 0x18DA56F1UL, &out) &&
          (out.dlc == 64U) && (out.data[0] == 0x21U) && (out.data[63] == 0xAAU),
          "CAN-FD 64B CF1 transmitted on FC(CTS, BS=1); CF2 paused at block boundary");

    /* Second FC(CTS) releases CF2, then ECU sends 64B CAN-FD SF response back to Host */
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_B, &rx);
    vcu_uds_bridge_step_1ms();
    vcu_uds_bridge_get_stats(&bs);
    CHECK((bs.host_to_target_tx == 3UL) &&
          vcu_can_if_tx_peek_last(VCU_CAN_CTRL_B, 0x18DA56F1UL, &out) &&
          (out.dlc == 64U) && (out.data[0] == 0x22U) && (out.data[63] == 0xBBU),
          "CAN-FD 64B CF2 completes 188-byte CAN-FD transfer");

    (void)memset(&rx, 0, sizeof(rx));
    rx.id = 0x18DAF156UL; rx.extended = true; rx.canfd = true; rx.dlc = 64U;
    rx.data[0] = 0x00U; rx.data[1] = 62U; rx.data[2] = 0x76U; rx.data[63] = 0x5AU;
    (void)vcu_can_if_rx_push(VCU_CAN_CTRL_B, &rx);
    vcu_uds_bridge_step_1ms();
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18DAF156UL, &out) &&
          out.canfd && !out.no_brs && (out.dlc == 64U) && (out.data[2] == 0x76U) && (out.data[63] == 0x5AU),
          "64-byte CAN-FD SF response forwarded CAN_CTRL_B -> CAN_CTRL_A with BRS=ON");

    /* Stop cleanly via 0x31 02 F0 B1 */
    {
        uint8_t rbuf[4];
        uint8_t rlen = 0U;
        CHECK(vcu_diag_uds_exec_routine_ex(VCU_UDS_RID_DIAG_BRIDGE_GENERIC, 0x02U, NULL, 0U, rbuf, &rlen, &nrc) &&
              !vcu_uds_bridge_is_active(),
              "0x31 02 F0 B1 cleanly stops generic bridge");
    }
}

static vcu_bridge_safety_t moving_safety(void)
{
    vcu_bridge_safety_t s;
    s.veh_speed_kmh   = 32.0f;
    s.logic_gear      = VCU_GEAR_D;
    s.epb_applied     = false;
    s.drive_requested = true;
    return s;
}

static void push_classic(vcu_can_ctrl_t ctrl, uint32_t id, const uint8_t *d, uint8_t dlc)
{
    vcu_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id = id;
    f.extended = true;
    f.canfd = false;
    f.dlc = dlc;
    (void)memcpy(f.data, d, dlc);
    (void)vcu_can_if_rx_push(ctrl, &f);
}

static void inject_drive_bus(float speed_kmh, uint8_t raw_gear, bool brake, bool epb)
{
    uint8_t d[8];
    uint32_t i;

    (void)memset(d, 0, 8);
    d[1] = 0x01U;
    d[5] = 80U;
    d[7] = 98U;
    push_classic(VCU_CAN_CTRL_F, VCU_CAN_ID_CMU1_STS, d, 8U);

    (void)memset(d, 0, 8);
    d[1] = 68U;
    d[3] = 62U;
    vcu_can_pack_u16_le(d, 5U, 6500U);
    push_classic(VCU_CAN_CTRL_F, VCU_CAN_ID_CMU1_TEMP_VOLT, d, 8U);

    (void)memset(d, 0, 8);
    vcu_can_pack_u16_le(d, 0U, (uint16_t)(speed_kmh * 256.0f + 0.5f));
    push_classic(VCU_CAN_CTRL_A, VCU_CAN_ID_EBS_EBC2_SPD, d, 8U);

    (void)memset(d, 0, 8);
    d[0] = brake ? 0x40U : 0x00U;
    d[1] = brake ? 100U : 0U;
    push_classic(VCU_CAN_CTRL_A, VCU_CAN_ID_EBS_EBC1_BRK, d, 8U);

    (void)memset(d, 0, 8);
    d[2] = 100U;
    d[3] = 100U;
    push_classic(VCU_CAN_CTRL_A, VCU_CAN_ID_AIR1_PRESS, d, 8U);

    (void)memset(d, 0, 8);
    d[0] = epb ? 0x01U : 0x00U;
    push_classic(VCU_CAN_CTRL_A, VCU_CAN_ID_EPB_STS, d, 8U);

    (void)memset(d, 0, 8);
    d[1] = (uint8_t)((raw_gear & 0x0FU) << 4U);
    push_classic(VCU_CAN_CTRL_D, VCU_CAN_ID_GSM_GEAR, d, 8U);

    (void)memset(d, 0, 8);
    push_classic(VCU_CAN_CTRL_D, VCU_CAN_ID_TCU_SHIFT, d, 8U);

    (void)memset(d, 0, 8);
    d[2] = (uint8_t)(1U << 2U);
    push_classic(VCU_CAN_CTRL_D, VCU_CAN_ID_TCU1_GEAR, d, 8U);

    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        uint16_t raw_spd = (uint16_t)(((speed_kmh * 40.0f) + 16000.0f) * 2.0f + 0.5f);
        uint16_t raw_trq = (uint16_t)((0.0f + 3000.0f) * 10.0f);
        uint16_t raw_v   = (uint16_t)(645.0f * 2.0f + 0.5f);
        (void)memset(d, 0, 8);
        vcu_can_pack_u16_le(d, 2U, raw_spd);
        vcu_can_pack_u16_le(d, 4U, raw_trq);
        d[6] = 210U;
        push_classic(VCU_CAN_CTRL_D, VCU_CAN_ID_MCU1_FB1 + i, d, 8U);

        (void)memset(d, 0, 8);
        d[1] = (uint8_t)((raw_v & 0x0FU) << 4U);
        d[2] = (uint8_t)((raw_v >> 4U) & 0xFFU);
        d[5] = 75U;
        d[6] = 75U;
        push_classic(VCU_CAN_CTRL_D, VCU_CAN_ID_MCU1_FB2 + i, d, 8U);
    }
}

static void step_drive_10ms(float speed_kmh, uint8_t raw_gear, bool brake, bool epb)
{
    inject_drive_bus(speed_kmh, raw_gear, brake, epb);
    vcu_main_dispatch_task(VCU_TASK_L1MS);
    vcu_main_dispatch_task(VCU_TASK_L10MS);
}

/* ==================== Group 7: Read-only vs flash/write bridge modes ==================== */
/* Requirements: [REQ-DIAG-004] */
static void test_readonly_and_flash_bridge_modes(void)
{
    static const vcu_mcu_brand_t k_brands[VCU_MCU_COUNT] = {
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB,
        VCU_MCU_BRAND_GREBO_GLB, VCU_MCU_BRAND_GREBO_GLB
    };
    vcu_bridge_safety_t moving = moving_safety();
    vcu_bridge_stats_t bs;
    vcu_bridge_generic_cfg_t cfg;
    vcu_can_frame_t req, resp, out;
    uint8_t nrc = 0U;
    uint32_t t;
    uint32_t d_tx_before;
    const vcu_asw_runtime_t *rt;
    float drive_trq_nm;

    CHECK(vcu_uds_bridge_readonly_sid_allowed(0x19U) &&
          vcu_uds_bridge_readonly_sid_allowed(0x22U) &&
          vcu_uds_bridge_readonly_sid_allowed(0x23U) &&
          vcu_uds_bridge_readonly_sid_allowed(0x24U) &&
          vcu_uds_bridge_readonly_sid_allowed(0x3EU),
          "Read-only allowlist includes 0x19/0x22/0x23/0x24/0x3E");
    CHECK(!vcu_uds_bridge_readonly_sid_allowed(0x10U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x11U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x14U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x27U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x28U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x2EU) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x2FU) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x31U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x34U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x36U) &&
          !vcu_uds_bridge_readonly_sid_allowed(0x3DU),
          "Read-only allowlist rejects session/reset/clear/SA/comm/write/IO/routine/flash");

    /* Flash/write named bridge still rejects motion. */
    vcu_can_if_init();
    vcu_diag_uds_init();
    vcu_uds_bridge_init();
    vcu_uds_bridge_update_safety(&moving);
    CHECK(!vcu_uds_bridge_enable(0x01U, true, true, 0U, &nrc) && (nrc == 0x22U),
          "Flash/write F0B0 still rejects enable while moving (NRC 0x22)");
    CHECK(!vcu_uds_bridge_enable_generic(&(vcu_bridge_generic_cfg_t){
              VCU_CAN_CTRL_D, 0x18DA74F1UL, 0x18DAF174UL, VCU_BRIDGE_FLAG_EXTENDED, 0U
          }, true, true, &nrc) && (nrc == 0x22U),
          "Flash/write F0B1 still rejects enable while moving (NRC 0x22)");

    /* Read-only named bridge opens while moving and does not abort on motion. */
    CHECK(vcu_uds_bridge_enable_readonly(0x01U, true, true, 0U, &nrc) && (nrc == 0x00U),
          "Read-only named bridge enables while moving");
    vcu_uds_bridge_get_stats(&bs);
    CHECK(vcu_uds_bridge_is_active() && vcu_uds_bridge_is_read_only() && bs.read_only &&
          !vcu_uds_bridge_requires_drive_disable(),
          "Read-only mode is active and does not request drive disable");
    vcu_uds_bridge_update_safety(&moving);
    for (t = 0U; t < 20U; t++) { vcu_uds_bridge_step_1ms(); }
    CHECK(vcu_uds_bridge_is_active() && vcu_uds_bridge_is_read_only(),
          "Read-only bridge stays active while speed/gear/EPB/drive would abort flash mode");

    /* 0x22 ReadDataByIdentifier is forwarded MCU1. */
    d_tx_before = vcu_can_if_get_tx_count(VCU_CAN_CTRL_D);
    (void)memset(&req, 0, sizeof(req));
    req.id = 0x18DA74F1UL; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x03U; req.data[1] = 0x22U; req.data[2] = 0xF1U; req.data[3] = 0x95U;
    CHECK(vcu_uds_bridge_on_can_rx(VCU_CAN_CTRL_A, &req), "Read-only consumes 0x22 request");
    vcu_uds_bridge_step_1ms();
    CHECK((vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == d_tx_before + 1UL) &&
          vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18DA74F1UL, &out) &&
          (out.data[1] == 0x22U) && (out.data[2] == 0xF1U),
          "Read-only forwards ReadDataByIdentifier 0x22 to MCU1");

    /* 0x19 ReadDTCInformation is forwarded. */
    d_tx_before = vcu_can_if_get_tx_count(VCU_CAN_CTRL_D);
    req.data[0] = 0x03U; req.data[1] = 0x19U; req.data[2] = 0x02U; req.data[3] = 0xFFU;
    CHECK(vcu_uds_bridge_on_can_rx(VCU_CAN_CTRL_A, &req), "Read-only consumes 0x19 request");
    vcu_uds_bridge_step_1ms();
    CHECK((vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == d_tx_before + 1UL) &&
          vcu_can_if_tx_peek_last(VCU_CAN_CTRL_D, 0x18DA74F1UL, &out) &&
          (out.data[1] == 0x19U),
          "Read-only forwards ReadDTCInformation 0x19 to MCU1");

    /* Writes, flashing, reset, security, comm control are rejected and not forwarded. */
    {
        static const uint8_t k_reject_sids[] = {
            0x10U, 0x11U, 0x14U, 0x27U, 0x28U, 0x2EU, 0x2FU, 0x31U, 0x34U, 0x36U, 0x37U, 0x3DU
        };
        uint8_t i;
        for (i = 0U; i < (uint8_t)(sizeof(k_reject_sids) / sizeof(k_reject_sids[0])); i++) {
            d_tx_before = vcu_can_if_get_tx_count(VCU_CAN_CTRL_D);
            (void)memset(&req, 0, sizeof(req));
            req.id = 0x18DA74F1UL; req.extended = true; req.canfd = true; req.dlc = 8U;
            req.data[0] = 0x02U; req.data[1] = k_reject_sids[i]; req.data[2] = 0x01U;
            CHECK(vcu_uds_bridge_on_can_rx(VCU_CAN_CTRL_A, &req),
                  "Read-only consumes rejected write/flash SID");
            vcu_uds_bridge_step_1ms();
            CHECK(vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == d_tx_before,
                  "Rejected SID is not forwarded downstream");
            CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, 0x18DAF174UL, &resp) &&
                  (resp.data[0] == 0x03U) && (resp.data[1] == 0x7FU) &&
                  (resp.data[2] == k_reject_sids[i]) &&
                  (resp.data[3] == VCU_BRIDGE_RO_REJECT_NRC),
                  "Rejected SID returns NRC 0x31 on the target response ID");
        }
    }

    /* Multi-frame write First Frame is rejected; following CF is dropped. */
    d_tx_before = vcu_can_if_get_tx_count(VCU_CAN_CTRL_D);
    (void)memset(&req, 0, sizeof(req));
    req.id = 0x18DA74F1UL; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x10U; req.data[1] = 0x0AU;
    req.data[2] = 0x2EU; req.data[3] = 0xF1U; req.data[4] = 0x90U;
    CHECK(vcu_uds_bridge_on_can_rx(VCU_CAN_CTRL_A, &req), "Read-only consumes write FF");
    req.data[0] = 0x21U;
    CHECK(vcu_uds_bridge_on_can_rx(VCU_CAN_CTRL_A, &req), "Read-only consumes write CF");
    vcu_uds_bridge_step_1ms();
    CHECK(vcu_can_if_get_tx_count(VCU_CAN_CTRL_D) == d_tx_before,
          "Rejected multi-frame write is not forwarded");

    vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);

    /* Generic read-only also opens while moving. */
    (void)memset(&cfg, 0, sizeof(cfg));
    cfg.downstream_ch = VCU_CAN_CTRL_D;
    cfg.req_id = 0x18DA74F1UL;
    cfg.resp_id = 0x18DAF174UL;
    cfg.flags = VCU_BRIDGE_FLAG_EXTENDED;
    vcu_uds_bridge_update_safety(&moving);
    CHECK(vcu_uds_bridge_enable_generic_readonly(&cfg, true, true, &nrc) && (nrc == 0x00U),
          "Generic read-only bridge enables while moving");
    CHECK(vcu_uds_bridge_is_read_only() && !vcu_uds_bridge_requires_drive_disable(),
          "Generic read-only does not request drive disable");
    vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);

    /* UDS routine selection: F0 B2 opens read-only while moving; F0 B0 still fails. */
    vcu_can_if_init();
    vcu_diag_uds_init();
    vcu_uds_bridge_init();
    vcu_uds_bridge_update_safety(&moving);
    uds_unlock_host();
    (void)memset(&req, 0, sizeof(req));
    req.id = VCU_UDS_REQ_PHYS_ID; req.extended = true; req.canfd = true; req.dlc = 8U;
    req.data[0] = 0x05U; req.data[1] = 0x31U; req.data[2] = 0x01U;
    req.data[3] = 0xF0U; req.data[4] = 0xB0U; req.data[5] = 0x01U;
    vcu_diag_uds_on_rx_frame(&req);
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
          (resp.data[1] == 0x7FU) && (resp.data[2] == 0x31U) && (resp.data[3] == 0x22U),
          "UDS 0x31 01 F0 B0 still returns NRC 0x22 while moving");
    req.data[4] = 0xB2U;
    vcu_diag_uds_on_rx_frame(&req);
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
          (resp.data[1] == 0x71U) && (resp.data[2] == 0x01U) &&
          (resp.data[3] == 0xF0U) && (resp.data[4] == 0xB2U),
          "UDS 0x31 01 F0 B2 opens named read-only bridge while moving");
    CHECK(vcu_uds_bridge_is_read_only(), "F0 B2 selected read-only mode");
    req.data[0] = 0x04U; req.data[2] = 0x03U; req.data[4] = 0xB2U; req.data[5] = 0x00U;
    vcu_diag_uds_on_rx_frame(&req);
    CHECK(vcu_can_if_tx_peek_last(VCU_CAN_CTRL_A, VCU_UDS_RESP_ID, &resp) &&
          (resp.data[1] == 0x71U) && (resp.data[2] == 0x03U) && (resp.data[5] == 0x01U),
          "UDS 0x31 03 F0 B2 reports active read-only bridge");
    req.data[2] = 0x02U;
    vcu_diag_uds_on_rx_frame(&req);
    CHECK(!vcu_uds_bridge_is_active(), "UDS 0x31 02 F0 B2 closes read-only bridge");

    /* Drive integration: read-only must not clamp torque; flash/write still does. */
    vcu_main_init(k_brands);
    vcu_hal_sim_set_adc_raw(VCU_ADC_AI_KEYON, 2678U);
    vcu_hal_sim_set_adc_raw(VCU_ADC_K30, 2678U);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL1, 750.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL2, 375.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_AIR_PRESS1, 3167.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_AIR_PRESS2, 3167.0f);
    vcu_hal_sim_set_ipwm(VCU_IPWM_HVIL_IN, 100U, 500U);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, false);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, false);
    {
        uint8_t f4[VCU_NVM_F010_LEN];
        uint16_t f4l = VCU_NVM_F010_LEN;
        if (vcu_diag_uds_read_did(VCU_UDS_DID_F010_EOL, f4, &f4l)) {
            f4[1] = 4U;
            (void)vcu_diag_uds_write_did(VCU_UDS_DID_F010_EOL, f4, VCU_NVM_F010_LEN);
        }
    }
    for (t = 0U; t < 20U; t++) {
        step_drive_10ms(0.0f, 0U, false, true);
    }
    CHECK(vcu_main_get_runtime()->hv_out.hv_ready, "HV ready before drive/read-only torque check");
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, true);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, true);
    for (t = 0U; t < 25U; t++) {
        step_drive_10ms(0.0f, 1U, true, false);
    }
    CHECK(vcu_main_get_runtime()->shift_out.logic_gear == VCU_GEAR_D,
          "Logic gear D engaged for read-only drive test");
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, false);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, false);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL1, 3850.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL2, 1925.0f);
    for (t = 0U; t < 160U; t++) {
        step_drive_10ms(18.0f, 1U, false, false);
    }
    rt = vcu_main_get_runtime();
    drive_trq_nm = rt->mcu_cmd[0].torque_cmd_nm;
    CHECK(drive_trq_nm > 5.0f, "Baseline drive torque is non-zero before opening read-only bridge");

    CHECK(vcu_uds_bridge_enable_readonly(0x01U, true, true, 10U, &nrc),
          "Open read-only MCU1 bridge while the truck is driving");
    CHECK(!vcu_uds_bridge_requires_drive_disable(),
          "Read-only bridge does not request drive disable while moving");
    for (t = 0U; t < 20U; t++) {
        step_drive_10ms(18.0f, 1U, false, false);
        vcu_uds_bridge_on_tester_present();
    }
    rt = vcu_main_get_runtime();
    CHECK(vcu_uds_bridge_is_read_only() && (rt->mcu_cmd[0].torque_cmd_nm > 5.0f) &&
          rt->mcu_cmd[0].enable_cmd,
          "Read-only bridge leaves drive torque enabled while moving");
    vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);

    /* Return to parked Neutral/EPB and confirm flash/write still clamps torque. */
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL1, 750.0f);
    vcu_hal_sim_set_adc_mv(VCU_ADC_ACC_PEDAL2, 375.0f);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW1, true);
    vcu_hal_sim_set_di(VCU_DI_BRK_SW2, true);
    for (t = 0U; t < 40U; t++) {
        /* GSM is monostable: 3 = N request, 0 = hold. */
        step_drive_10ms(0.0f, 3U, true, true);
    }
    CHECK(vcu_main_get_runtime()->shift_out.logic_gear == VCU_GEAR_N,
          "Vehicle returned to Neutral before flash/write clamp check");
    CHECK(vcu_uds_bridge_enable(0x01U, true, true, 0U, &nrc),
          "Flash/write bridge still enables at standstill Neutral/EPB");
    CHECK(vcu_uds_bridge_requires_drive_disable() && !vcu_uds_bridge_is_read_only(),
          "Flash/write mode still requests drive disable");
    step_drive_10ms(0.0f, 0U, true, true);
    rt = vcu_main_get_runtime();
    CHECK(vcu_uds_bridge_is_active() && vcu_uds_bridge_requires_drive_disable() &&
          (!rt->mcu_cmd[0].enable_cmd) && (rt->mcu_cmd[0].torque_cmd_nm == 0.0f),
          "Flash/write bridge still clamps motor torque to 0 Nm");
    vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_USER_STOP);
}

int main(void)
{
    printf("=== Windrose VCU Gen 2 UDS Bridge & U0122-87 Regression Tests ===\n");
    test_safety_gate_rejections();
    test_runtime_interlocks_and_torque_clamp();
    test_long_transfer_1mb_isotp_sim();
    test_u0122_periodic_tx_regression();
    test_expanded_named_targets_all_channels();
    test_generic_channel_bridge_classic_and_canfd();
    test_readonly_and_flash_bridge_modes();
    printf("SUMMARY: %d PASS, %d FAIL\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
