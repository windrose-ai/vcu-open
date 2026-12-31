/**
 * @file    test_vdc_c7_passthrough.c
 * @brief   Host Verification Suite for Part A (Raw Passthrough) & Part B (C7 Summary Frames)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "vdc_main.h"
#include "vdc_can_if.h"
#include "vdc_can_codec.h"
#include "vdc_can_passthrough.h"
#include "vdc_can_c7_diag.h"
#include "vdc_diag_uds.h"

static uint32_t g_pass = 0U;
static uint32_t g_fail = 0U;

#define CHECK(cond, msg) do {     if (cond) { g_pass++; }     else { g_fail++; printf("  FAIL [L%d]: %s\n", __LINE__, (msg)); } } while (0)

static uint32_t unpack_le_bits(const uint8_t *buf, uint16_t start_bit, uint8_t bit_len)
{
    uint32_t val = 0UL;
    uint8_t b;
    for (b = 0U; b < bit_len; b++) {
        uint16_t pos = (uint16_t)(start_bit + b);
        if (((buf[pos >> 3U] >> (pos & 7U)) & 1U) != 0U) {
            val |= (1UL << b);
        }
    }
    return val;
}

static vdc_can_frame_t make_frame(uint32_t id, uint8_t dlc, const uint8_t *payload)
{
    vdc_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id       = id;
    f.extended = true;
    f.canfd    = false;
    f.dlc      = dlc;
    if (payload != NULL) {
        (void)memcpy(f.data, payload, dlc);
    }
    return f;
}

static void test_part_a_passthrough(void)
{
    vdc_can_pt_cfg_t cfg;
    vdc_can_pt_stats_t st;
    vdc_can_frame_t f, out;
    uint8_t pat[8] = { 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0x88U };
    uint32_t i;

    vdc_main_init(NULL);

    /* 1. Default config check */
    vdc_can_pt_get_cfg(&cfg);
    CHECK((cfg.flags & VDC_PT_CFG_THERMAL_EN) != 0U, "default: thermal 6 ECUs ON");
    CHECK((cfg.flags & VDC_PT_CFG_CHARGING_EN) != 0U, "default: charging mirror ON (gated by charging_active)");
    CHECK((cfg.flags & VDC_PT_CFG_DCDC_H_EN) != 0U, "default: DCDC_H ON (v2026.12.30.1)");
    CHECK((cfg.flags & VDC_PT_CFG_TCU_A_EN) != 0U, "default: TCU_A ON @ 100ms (v2026.12.30.1)");
    CHECK((cfg.flags & VDC_PT_CFG_MCU_EN) != 0U, "default: MCU1-4 raw ON");
    CHECK((cfg.flags & VDC_PT_CFG_AUX_HV_EN) != 0U, "default: PDU/DCDC1-2/DCAC/OIL1 raw ON");
    CHECK((cfg.flags & VDC_PT_CFG_EVCC_SIF_EN) != 0U, "default: EVCC SIF raw ON");
    CHECK(cfg.flags == 0x7FU, "default: all 7 passthrough groups ON (0x7F)");
    CHECK(cfg.tcu_mode == (uint8_t)VDC_PT_TCU_MODE_THROTTLE_100MS, "default: TCU mode = 100ms throttle");

    /* 2. Default-ON 6 thermal ECUs on CTRL_E -> forwarded to CTRL_A with original ID/DLC/payload */
    {
        static const uint32_t thermal_ids[8] = {
            0x1802277AUL, 0x1802287AUL, /* BLR1 */
            0x1802277BUL, 0x1802287BUL, /* BLR2 */
            0x18032779UL,               /* WPTC1 */
            0x18032760UL,               /* WPTC2 */
            0x18FF7F81UL,               /* TWV_L */
            0x18FF7F82UL                /* TWV_R */
        };
        for (i = 0U; i < 8U; i++) {
            pat[0] = (uint8_t)(0xA0U + i);
            f = make_frame(thermal_ids[i], 8U, pat);
            (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
        }
        vdc_main_dispatch_task(VDC_TASK_L1MS);
        for (i = 0U; i < 8U; i++) {
            bool ok = vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, thermal_ids[i], &out);
            CHECK(ok, "thermal default-ON forwarded to CANFD7");
            CHECK(out.id == thermal_ids[i] && out.extended && !out.canfd && out.dlc == 8U, "thermal original ID/classic/DLC8");
            CHECK(out.data[0] == (uint8_t)(0xA0U + i) && out.data[7] == 0x88U, "thermal payload preserved");
        }
    }

    /* 3. v2026.12.30.1: DCDC_H & TCU_A are default-ON; DID 0xF026 can still switch them OFF */
    f = make_frame(0x18012771UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    f = make_frame(0x18022771UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    f = make_frame(0x18012703UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
    f = make_frame(0x18022703UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18012771UL, &out), "DCDC_H 0x18012771 forwarded by default");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18022771UL, &out), "DCDC_H 0x18022771 forwarded by default");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18012703UL, &out), "TCU_A 0x18012703 forwarded by default");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18022703UL, &out), "TCU_A 0x18022703 forwarded by default");
    {
        uint8_t off_wr[4] = { (uint8_t)(VDC_PT_CFG_DEFAULT_FLAGS & (uint8_t)~(VDC_PT_CFG_DCDC_H_EN | VDC_PT_CFG_TCU_A_EN)),
                              (uint8_t)VDC_PT_TCU_MODE_THROTTLE_100MS, 0U, 0U };
        uint8_t on_wr[4]  = { (uint8_t)VDC_PT_CFG_DEFAULT_FLAGS, (uint8_t)VDC_PT_TCU_MODE_THROTTLE_100MS, 0U, 0U };
        CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, off_wr, 4U), "DID 0xF026 disables DCDC_H & TCU_A");
        vdc_can_if_init();
        f = make_frame(0x18012771UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
        f = make_frame(0x18022771UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
        f = make_frame(0x18032703UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
        vdc_main_dispatch_task(VDC_TASK_L1MS);
        CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18012771UL, &out), "DCDC_H 0x18012771 blocked when disabled via DID");
        CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18022771UL, &out), "DCDC_H 0x18022771 blocked when disabled via DID");
        CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18032703UL, &out), "TCU_A 0x18032703 blocked when disabled via DID");
        CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, on_wr, 4U), "DID 0xF026 restores default flags");
    }

    /* 4. Charging-only mirror: blocked when charging_active == false */
    vdc_can_pt_set_charging_active(false);
    f = make_frame(0x1812F456UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_C, &f);
    f = make_frame(0x181056F4UL, 5U, pat); (void)vdc_can_if_tx(VDC_CAN_CTRL_C, &f);
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x1812F456UL, &out), "Charger CCS blocked when not charging");
    CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x181056F4UL, &out), "BMS BCL self-TX blocked when not charging");

    /* 5. Charging-only mirror: forwarded when charging_active == true */
    vdc_can_pt_set_charging_active(true);
    f = make_frame(0x1812F456UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_C, &f);
    f = make_frame(0x181056F4UL, 5U, pat); (void)vdc_can_if_tx(VDC_CAN_CTRL_C, &f);
    f = make_frame(0x1CEC56F4UL, 8U, pat); (void)vdc_can_if_tx(VDC_CAN_CTRL_B, &f);
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x1812F456UL, &out), "Charger CCS mirrored while charging");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x181056F4UL, &out) && out.dlc == 5U, "BMS BCL self-TX mirrored while charging");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x1CEC56F4UL, &out), "BMS TP.CM self-TX mirrored while charging");

    /* 6. Enable DCDC_H & TCU_A via UDS DID 0xF026 and test TCU_A decimation modes */
    {
        uint8_t did_wr[4] = { (uint8_t)(VDC_PT_CFG_DEFAULT_FLAGS | VDC_PT_CFG_DCDC_H_EN | VDC_PT_CFG_TCU_A_EN),
                              (uint8_t)VDC_PT_TCU_MODE_THROTTLE_50MS, 0U, 0U };
        uint8_t did_rd[4] = { 0U, 0U, 0U, 0U };
        uint16_t did_len = 4U;
        CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, did_wr, 4U), "UDS write DID 0xF026");
        CHECK(vdc_diag_uds_read_did(VDC_UDS_DID_PT_CONFIG, did_rd, &did_len) && did_len == 4U, "UDS read DID 0xF026");
        CHECK(did_rd[0] == did_wr[0] && did_rd[1] == did_wr[1], "DID 0xF026 round-trip matches");

        /* DCDC_H now forwards */
        f = make_frame(0x18012771UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
        vdc_main_dispatch_task(VDC_TASK_L1MS);
        CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18012771UL, &out), "DCDC_H forwarded after config enable");

        /* TCU_A 50ms throttle: 10 frames @ 10ms = 100ms -> should forward 2 (t=0, t=50), decimate 8 */
        vdc_can_pt_init(); /* reset per-ID TCU throttle history (0x18012703 already seen at default-ON) */
        CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, did_wr, 4U), "re-apply 50ms TCU mode after history reset");
        vdc_can_pt_get_stats(&st);
        {
            uint32_t tcu_before = st.tcu_a_cnt;
            uint32_t dec_before = st.decimated_cnt;
            uint32_t tick;
            for (tick = 0U; tick < 100U; tick++) {
                if ((tick % 10U) == 0U) {
                    f = make_frame(0x18012703UL, 8U, pat);
                    (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
                }
                vdc_can_pt_drain_1ms();
            }
            vdc_can_pt_get_stats(&st);
            CHECK((st.tcu_a_cnt - tcu_before) == 2U, "TCU_A 50ms throttle: 2 forwarded in 100ms");
            CHECK((st.decimated_cnt - dec_before) == 8U, "TCU_A 50ms throttle: 8 decimated in 100ms");
        }

        /* TCU_A KEY_ONLY_100MS: 0x18042703 dropped, 0x18022703 (from CTRL_E) forwarded */
        did_wr[1] = (uint8_t)VDC_PT_TCU_MODE_KEY_ONLY_100MS;
        vdc_can_pt_init(); /* reset TCU throttle history so the key frame is not decimated */
        CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, did_wr, 4U), "switch TCU mode to KEY_ONLY_100MS");
        vdc_can_if_init();
        f = make_frame(0x18042703UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
        f = make_frame(0x18022703UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
        vdc_can_pt_drain_1ms();
        CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18042703UL, &out), "TCU_A KEY_ONLY drops 0x18042703");
        CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18022703UL, &out), "TCU_A KEY_ONLY forwards 0x18022703 from CTRL_E");
    }

    /* 7. ADAS CMMWRL/R never forwarded */
    f = make_frame(0x18FF3A62UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    f = make_frame(0x18FF7064UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
    vdc_can_pt_drain_1ms();
    CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18FF3A62UL, &out), "CMMWRL never forwarded");
    CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18FF7064UL, &out), "CMMWRR never forwarded");
}

static void test_part_b_c7_summary_frames(void)
{
    vdc_can_frame_t f, out;
    uint8_t d[8];
    uint32_t i;

    vdc_main_init(NULL);

    /* Inject DCDC1 (0x1801276F): 27.6V (raw 138 @ B6), 45.0A (raw 450 @ B4..5), 52C (raw 92 @ B7), DTC lvl=1 code=0x12 */
    (void)memset(d, 0, sizeof(d));
    d[1] = 0x10U; d[2] = 0x12U; d[3] = 0x01U;
    vdc_can_pack_u16_le(d, 4U, 450U);
    d[6] = 138U; /* 27.6 V */
    d[7] = 92U;  /* 52 degC */
    f = make_frame(0x1801276FUL, 8U, d);
    (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);

    /* Inject DCDC2 (0x180127D6): 27.4V (raw 137 @ B6), 38.5A (raw 385 @ B4..5), 48C (raw 88 @ B7) */
    (void)memset(d, 0, sizeof(d));
    d[1] = 0x20U; d[2] = 0x34U; d[3] = 0x02U;
    vdc_can_pack_u16_le(d, 4U, 385U);
    d[6] = 137U; /* 27.4 V */
    d[7] = 88U;  /* 48 degC */
    f = make_frame(0x180127D6UL, 8U, d);
    (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);

    /* Inject PDU Msg1 (0x18012778) & Msg2 (0x18022778) */
    (void)memset(d, 0, sizeof(d));
    d[1] = (uint8_t)((2U << 4U) | (1U << 6U)); /* work=2, aux_rly=1 */
    d[2] = (uint8_t)(1U | (2U << 2U) | (1U << 4U) | (3U << 6U)); /* main=1, wptc=2, ptc=1, dcA+=3 */
    d[3] = (uint8_t)(1U | (2U << 2U) | (1U << 4U)); /* dcA-=1, dcB+=2, dcB-=1 */
    vdc_can_pack_u16_le(d, 6U, 1200U); /* 1200 kOhm insulation */
    f = make_frame(0x18012778UL, 8U, d);
    (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);

    (void)memset(d, 0, sizeof(d));
    d[1] = 0x30U; /* dtc_level=3 */
    d[2] = 0x5AU; /* dtc_fault=0x5A */
    vdc_can_pack_u16_le(d, 3U, 6405U); /* 640.5 V */
    d[5] = 0x02U; /* LV_Bat_Low=1 */
    f = make_frame(0x18022778UL, 8U, d);
    (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);

    /* Inject TWV_L (0x18FF7F81) & TWV_R (0x18FF7F82) */
    (void)memset(d, 0, sizeof(d));
    d[0] = 0x15U; d[1] = 0x00U; d[2] = 65U; /* fault=0x015, pos=65% */
    f = make_frame(0x18FF7F81UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    d[0] = 0x02U; d[1] = 0x01U; d[2] = 30U; /* fault=0x102, pos=30% */
    f = make_frame(0x18FF7F82UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);

    /* Inject MCU1 FB1/FB2/VER (0x18012774/0x18022774/0x18042774) */
    (void)memset(d, 0, sizeof(d));
    d[1] = 0x10U; /* rot_dir=1 */
    vdc_can_pack_u16_le(d, 2U, 35000U); /* 1500 rpm */
    vdc_can_pack_u16_le(d, 4U, 34200U); /* 420 Nm */
    d[6] = 170U; /* 170*5-600 = 250 Nm avail */
    d[7] = 0x03U; /* state=3 */
    f = make_frame(0x18012774UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);

    (void)memset(d, 0, sizeof(d));
    /* raw_v = 1280 (640V), raw_i = 2288 (120A) */
    d[1] = (uint8_t)((1280U & 0x0FU) << 4U);
    d[2] = (uint8_t)((1280U >> 4U) & 0xFFU);
    d[3] = (uint8_t)(2288U & 0xFFU);
    d[4] = (uint8_t)((2288U >> 8U) & 0x0FU);
    d[5] = 108U; /* 68C motor temp */
    d[6] = 94U;  /* 54C ecu temp */
    d[7] = 0x04U; /* fault_list=0x04 */
    f = make_frame(0x18022774UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);

    (void)memset(d, 0, sizeof(d));
    d[0] = 0x23U; d[1] = 0x11U; d[2] = 75U; /* sw_ver=0x23, coolant_raw=75 */
    f = make_frame(0x18042774UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);

    /* Inject GSM (0x0C010305) */
    (void)memset(d, 0, sizeof(d));
    d[1] = 0x10U; d[7] = 0x05U; /* raw_gear=1 (D), fault=0x05 */
    f = make_frame(0x0C010305UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);

    /* Inject CMU1 frames on CTRL_F */
    (void)memset(d, 0, sizeof(d));
    d[1] = 0x10U; d[4] = 0x2AU; d[5] = 82U; d[7] = 97U; /* flt_lvl=1, flt=0x2A, SOC=82, SOH=97 */
    f = make_frame(0x18082768UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_F, &f);

    (void)memset(d, 0, sizeof(d));
    /* peak_dis=300.0kW (3000), cont_dis=200.0kW (2000), peak_reg=180.0kW (1800), cont_reg=120.0kW (1200) */
    vdc_can_pack_le_bits(d, 8U, 0U,  12U, 3000U);
    vdc_can_pack_le_bits(d, 8U, 12U, 12U, 2000U);
    vdc_can_pack_le_bits(d, 8U, 24U, 12U, 1800U);
    vdc_can_pack_le_bits(d, 8U, 36U, 12U, 1200U);
    d[6] = 65U; d[7] = 70U; /* inlet=25C, outlet=30C */
    f = make_frame(0x18092768UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_F, &f);

    (void)memset(d, 0, sizeof(d));
    d[0] = 12U; vdc_can_pack_u16_le(d, 1U, 3350U); /* max cell #12 = 3.350V */
    d[3] = 44U; vdc_can_pack_u16_le(d, 4U, 3310U); /* min cell #44 = 3.310V */
    vdc_can_pack_u16_le(d, 6U, 33500U); /* current = 150.0 A */
    f = make_frame(0x18FF3868UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_F, &f);

    (void)memset(d, 0, sizeof(d));
    d[0] = 3U; d[1] = 74U; /* max temp probe 3 = 34C */
    d[2] = 9U; d[3] = 66U; /* min temp probe 9 = 26C */
    vdc_can_pack_u16_le(d, 5U, 6452U); /* pack V = 645.2 V */
    f = make_frame(0x18FF3968UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_F, &f);

    /* Drive-loop coolant 0x18FF3021 on CTRL_A: inlet raw 70 = 30C, outlet raw 78 = 38C */
    (void)memset(d, 0, sizeof(d));
    d[0] = 70U; d[1] = 78U;
    f = make_frame(0x18FF3021UL, 8U, d); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_A, &f);

    /* CMU1 raw cell vol, cell temp, trace */
    {
        uint8_t cv[8] = { 1U, 0U, 0x16U, 0x0DU, 0x17U, 0x0DU, 0x18U, 0x0DU };
        uint8_t ct[8] = { 2U, 68U, 69U, 70U, 71U, 72U, 73U, 0U };
        uint8_t tr[8] = { 1U, 24U, 'W', 'R', '0', '1', 'A', 'B' };
        f = make_frame(0x18062768UL, 8U, cv); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_F, &f);
        f = make_frame(0x18072768UL, 7U, ct); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_F, &f);
        f = make_frame(0x18FF3268UL, 8U, tr); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_F, &f);
    }

    /* Poll RX and fire all periodic tasks */
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    vdc_main_dispatch_task(VDC_TASK_L10MS);
    vdc_main_dispatch_task(VDC_TASK_L20MS);
    /* Fire L50MS 4 times: EEC3 (250ms) must NOT be sent yet; 5th time -> sent! */
    for (i = 0U; i < 4U; i++) {
        vdc_main_dispatch_task(VDC_TASK_L50MS);
    }
    CHECK(!vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_EEC3, &out), "VDC_EEC3 (250ms) not sent before 5x50ms");
    vdc_main_dispatch_task(VDC_TASK_L50MS);
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_EEC3, &out) && out.dlc == 8U, "VDC_EEC3 sent at exact 250ms");

    vdc_main_dispatch_task(VDC_TASK_L100MS);
    vdc_main_dispatch_task(VDC_TASK_L200MS);
    vdc_main_dispatch_task(VDC_TASK_L1000MS);

    /* Verify VDC_TGW3 (0x18FF5827) DCDC1/2 output voltage @ bit 128/136 + MCU temps + CMU fault */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TGW3, &out) && out.dlc == 64U && out.canfd, "VDC_TGW3 64B CAN-FD sent");
    CHECK(unpack_le_bits(out.data, 128U, 8U) == 138U, "VDC_TGW3 bit128 DCDC1 output V = 27.6V (raw 138)");
    CHECK(unpack_le_bits(out.data, 136U, 8U) == 137U, "VDC_TGW3 bit136 DCDC2 output V = 27.4V (raw 137)");
    CHECK(unpack_le_bits(out.data, 64U,  8U) == 108U, "VDC_TGW3 bit64 MCU1 motor temp = 68C (raw 108)");
    CHECK(unpack_le_bits(out.data, 72U,  8U) == 94U,  "VDC_TGW3 bit72 MCU1 ECU temp = 54C (raw 94)");
    CHECK(unpack_le_bits(out.data, 176U, 4U) == 1U,   "VDC_TGW3 bit176 CMU1 fault level = 1");
    CHECK(unpack_le_bits(out.data, 180U, 8U) == 0x2AU,"VDC_TGW3 bit180 CMU1 fault code = 0x2A");
    CHECK(unpack_le_bits(out.data, 284U, 4U) == 1U && unpack_le_bits(out.data, 288U, 8U) == 0x12U, "VDC_TGW3 DCDC1 DTC");

    /* Verify VDC_MCU (0x18F01127, 10ms, 64B FD) */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_MCU, &out) && out.dlc == 64U && out.canfd, "VDC_MCU 64B CAN-FD sent");
    CHECK(unpack_le_bits(out.data, 0U,  8U)  == 1U,     "VDC_MCU MCU1 serial = 1");
    CHECK(unpack_le_bits(out.data, 32U, 16U) == 21500U, "VDC_MCU MCU1 speed = 1500 rpm (raw 21500)");
    CHECK(unpack_le_bits(out.data, 48U, 16U) == 20420U, "VDC_MCU MCU1 torque = 420 Nm (raw 20420)");
    CHECK(unpack_le_bits(out.data, 64U, 16U) == 6400U,  "VDC_MCU MCU1 voltage = 640.0 V (raw 6400)");

    /* Verify VDC_CMU_Vol, VDC_CMU_Temp, VDC_CMU_Status, VDC_CMU_FrameNum */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_CMU_VOL, &out) && out.dlc == 64U, "VDC_CMU_Vol sent");
    CHECK(out.data[2] == 0x16U && out.data[3] == 0x0DU, "VDC_CMU_Vol CMU1 cell vol preserved");
    CHECK(unpack_le_bits(out.data, 400U, 16U) == 6452U, "VDC_CMU_Vol CMU1 pack V = 645.2V");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_CMU_TEMP, &out) && out.dlc == 64U, "VDC_CMU_Temp sent");
    CHECK(out.data[0] == 2U && out.data[1] == 68U, "VDC_CMU_Temp CMU1 cell temp preserved");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_CMU_STATUS, &out) && out.dlc == 48U, "VDC_CMU_Status sent");
    CHECK(unpack_le_bits(out.data, 112U, 16U) == 6452U, "VDC_CMU_Status TotalVoltage = 645.2V");
    CHECK(unpack_le_bits(out.data, 144U, 8U)  == 82U,   "VDC_CMU_Status SOC = 82%");
    CHECK(unpack_le_bits(out.data, 152U, 16U) == 1200U, "VDC_CMU_Status Insulation = 1200 kOhm");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_CMU_FRAME_NUM, &out) && out.dlc == 48U, "VDC_CMU_FrameNum sent");
    CHECK(out.data[2] == 'W' && out.data[3] == 'R', "VDC_CMU_FrameNum CMU1 trace preserved");

    /* Verify VDC_TGW1, VDC_TGW2, VDC_TGW4 */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TGW1, &out) && out.dlc == 64U, "VDC_TGW1 sent");
    CHECK(unpack_le_bits(out.data, 40U, 4U) == 3U && unpack_le_bits(out.data, 48U, 8U) == 0x04U, "VDC_TGW1 MCU1 state/fault");
    CHECK(unpack_le_bits(out.data, 232U, 8U) == 92U, "VDC_TGW1 DCDC1 temp = 52C");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TGW2, &out) && out.dlc == 64U, "VDC_TGW2 sent");
    CHECK(unpack_le_bits(out.data, 8U, 16U) == 450U, "VDC_TGW2 DCDC1 curr = 45.0A");
    CHECK(unpack_le_bits(out.data, 24U, 16U) == 385U, "VDC_TGW2 DCDC2 curr = 38.5A");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TGW4, &out) && out.dlc == 64U, "VDC_TGW4 sent");
    CHECK(unpack_le_bits(out.data, 114U, 4U) == 1U && unpack_le_bits(out.data, 118U, 8U) == 0x05U, "VDC_TGW4 GSM gear/fault");
    CHECK(unpack_le_bits(out.data, 126U, 16U) == 3350U, "VDC_TGW4 CMU1 max cell V = 3.350V");

    /* Verify VDC_VehicleStatus, VDC_TO_CDCU_CMD1, VDC_TOCDCU, VDC_HSS1 */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_VEHICLE_STATUS, &out) && out.dlc == 16U, "VDC_VehicleStatus sent");
    CHECK(unpack_le_bits(out.data, 32U, 8U) == 1U, "VDC_VehicleStatus DCDCStatus = 1 (active)");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TO_CDCU_CMD1, &out) && out.dlc == 24U, "VDC_TO_CDCU_CMD1 sent");
    CHECK(out.data[0] == vdc_can_xor_checksum(out.data, 1U, 23U), "VDC_TO_CDCU_CMD1 XOR checksum valid");
    CHECK(unpack_le_bits(out.data, 80U, 8U) == 82U, "VDC_TO_CDCU_CMD1 SOC = 82%");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TOCDCU, &out) && out.dlc == 24U, "VDC_TOCDCU sent");
    CHECK(unpack_le_bits(out.data, 128U, 8U) == 97U, "VDC_TOCDCU BMS_SOH = 97%");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_HSS1, &out) && out.dlc == 8U, "VDC_HSS1 sent");
    CHECK(unpack_le_bits(out.data, 56U, 2U) == 1U, "VDC_HSS1 PTC_Relay_Status = 1");

    /* Verify 200ms frames: VDC_FaultAlarm, VDC_ExtremeValue1, VDC_FeedSETToTGW */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_FAULT_ALARM, &out) && out.dlc == 8U, "VDC_FaultAlarm sent");
    CHECK(unpack_le_bits(out.data, 0U, 8U) == 1U, "VDC_FaultAlarm MaxAlarmLevel = 1");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_EXTREME_VALUE1, &out) && out.dlc == 16U, "VDC_ExtremeValue1 sent");
    CHECK(unpack_le_bits(out.data, 16U, 16U) == 3350U, "VDC_ExtremeValue1 MaxCellV = 3.350V");
    CHECK(unpack_le_bits(out.data, 48U, 16U) == 3310U, "VDC_ExtremeValue1 MinCellV = 3.310V");
    CHECK(unpack_le_bits(out.data, 80U, 8U)  == 74U,   "VDC_ExtremeValue1 MaxTemp = 34C");

    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_FEED_SET_TO_TGW, &out) && out.dlc == 8U, "VDC_FeedSETToTGW sent");

    /* Verify remaining Gen 1 C7 frames */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_ETC1, &out) && out.dlc == 8U, "VDC_ETC1 sent");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_EEC1, &out) && out.dlc == 8U, "VDC_EEC1 sent");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TCO1, &out) && out.dlc == 8U, "VDC_TCO1 sent");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_ETC7, &out) && out.dlc == 8U, "VDC_ETC7 sent");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_CAMF, &out) && out.dlc == 8U, "VDC_CAMF sent");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_EMRC1_EM1, &out) && out.dlc == 8U, "VDC_EMRC1_EM1 sent");

    /* Verify brand-new Gen 2 summary frame 0x18FF5A27 VDC_TGW5_Gen2_Diag */
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_TGW5_GEN2_DIAG, &out) && out.dlc == 64U && out.canfd, "VDC_TGW5_Gen2_Diag 64B CAN-FD sent");
    CHECK(unpack_le_bits(out.data, 0U,   8U) == 75U,   "TGW5 MCU1 coolant raw = 75");
    CHECK(unpack_le_bits(out.data, 32U,  1U) == 1U,    "TGW5 MCU1 rot dir = 1");
    CHECK(unpack_le_bits(out.data, 36U,  1U) == 1U,    "TGW5 MCU1 online = 1");
    CHECK(unpack_le_bits(out.data, 40U,  8U) == 170U,  "TGW5 MCU1 avail torque lim = 250 Nm (raw 170)");
    CHECK(unpack_le_bits(out.data, 72U,  8U) == 0x23U, "TGW5 MCU1 SW version = 0x23");
    CHECK(unpack_le_bits(out.data, 104U, 2U) == 1U,    "TGW5 PDU MainDriveRelay = 1");
    CHECK(unpack_le_bits(out.data, 120U, 1U) == 1U,    "TGW5 PDU LV_Bat_Low = 1");
    CHECK(unpack_le_bits(out.data, 128U, 16U) == 6405U,"TGW5 PDU Input_Voltage = 640.5V");
    CHECK(unpack_le_bits(out.data, 144U, 4U) == 1U && unpack_le_bits(out.data, 152U, 8U) == 0x05U, "TGW5 GSM gear/fault");
    CHECK(unpack_le_bits(out.data, 160U, 8U) == 65U && unpack_le_bits(out.data, 168U, 12U) == 0x015U, "TGW5 TWV_L pos/fault");
    CHECK(unpack_le_bits(out.data, 184U, 8U) == 30U && unpack_le_bits(out.data, 192U, 12U) == 0x102U, "TGW5 TWV_R pos/fault");
    CHECK(unpack_le_bits(out.data, 208U, 16U) == 3000U && unpack_le_bits(out.data, 224U, 16U) == 2000U, "TGW5 CMU dischg peak/cont");
    CHECK(unpack_le_bits(out.data, 240U, 16U) == 1800U && unpack_le_bits(out.data, 256U, 16U) == 1200U, "TGW5 CMU chg peak/cont");
    CHECK(unpack_le_bits(out.data, 368U, 8U) == VDC_PT_CFG_DEFAULT_FLAGS, "TGW5 PT config flags visible");

    /* Critical thermal fast frame 0x18FF5B27, default 20 ms */
    CHECK(VDC_CRIT_THERM_CYCLE_MS == 20U, "critical thermal cycle default is 20 ms");
    CHECK(VDC_STATUS_CYCLE_MS == 1000U, "important status cycle default is 1000 ms");
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_C7_ID_CRIT_THERM_G2, &out) && out.dlc == 16U && out.canfd,
          "VDC_CritTherm_G2 16B CAN-FD sent");
    CHECK(unpack_le_bits(out.data, 0U, 8U) == 75U, "fast MCU1 coolant raw = 75");
    CHECK(unpack_le_bits(out.data, 32U, 8U) == 108U, "fast MCU1 motor winding temp = 68C (raw 108)");
    CHECK(unpack_le_bits(out.data, 64U, 8U) == 70U, "fast drive-loop inlet = 30C (raw 70)");
    CHECK(unpack_le_bits(out.data, 72U, 8U) == 78U, "fast drive-loop outlet = 38C (raw 78)");
    CHECK(unpack_le_bits(out.data, 80U, 8U) == 74U, "fast battery max cell temp = 34C (raw 74)");
    CHECK(unpack_le_bits(out.data, 88U, 8U) == 66U, "fast battery min cell temp = 26C (raw 66)");
    CHECK(unpack_le_bits(out.data, 96U, 8U) == 170U, "fast MCU1 avail torque lim raw = 170");
}

static void test_tiered_cycles(void)
{
    uint32_t i;
    uint32_t c0, s0;
    vdc_main_init(NULL);
    c0 = vdc_can_c7_diag_crit_therm_tx_count();
    s0 = vdc_can_c7_diag_status_tx_count();
    /* 10 x 10 ms = 100 ms. Default 20 ms => 5 critical-thermal transmissions. */
    for (i = 0U; i < 10U; i++) {
        vdc_main_dispatch_task(VDC_TASK_L10MS);
    }
    CHECK((vdc_can_c7_diag_crit_therm_tx_count() - c0) == 5U, "critical thermal frame sent 5 times in 100 ms (20 ms)");

    /* 20 x 100 ms calls: first is startup snapshot, then one more after 1000 ms. */
    for (i = 0U; i < 20U; i++) {
        vdc_main_dispatch_task(VDC_TASK_L100MS);
    }
    CHECK((vdc_can_c7_diag_status_tx_count() - s0) == 2U, "important status TGW5 sent twice across 2 s (startup + 1 Hz)");
}


/* ---------- v2026.12.30.1: 26 downstream raw IDs ---------- */
typedef struct {
    uint32_t       id;
    vdc_can_ctrl_t bus;
    uint8_t        flag;
} raw26_t;

static const raw26_t k_raw26[26] = {
    { 0x18012774UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18022774UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18032774UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18042774UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18012775UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18022775UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18032775UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18042775UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18012776UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18022776UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18032776UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18042776UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18012777UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18022777UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18032777UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18042777UL, VDC_CAN_CTRL_D, VDC_PT_CFG_MCU_EN },
    { 0x18012778UL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x18022778UL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x1801276FUL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x180127D6UL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x1808D0D6UL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x1804276EUL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x1805276EUL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x18042771UL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x18052771UL, VDC_CAN_CTRL_E, VDC_PT_CFG_AUX_HV_EN },
    { 0x1C3FF456UL, VDC_CAN_CTRL_C, VDC_PT_CFG_EVCC_SIF_EN }
};

static const uint32_t k_tcu7[7] = {
    0x18012703UL, 0x18022703UL, 0x18032703UL, 0x18042703UL, 0x18052703UL, 0x18062703UL, 0x18072703UL
};
static const uint32_t k_therm8[8] = {
    0x1802277AUL, 0x1802287AUL, 0x1802277BUL, 0x1802287BUL,
    0x18032779UL, 0x18032760UL, 0x18FF7F81UL, 0x18FF7F82UL
};

static void drain_n(uint32_t n)
{
    uint32_t i;
    for (i = 0U; i < n; i++) {
        vdc_can_pt_drain_1ms();
    }
}

static void test_raw26_passthrough(void)
{
    vdc_can_pt_stats_t st;
    vdc_can_pt_cfg_t cfg;
    vdc_can_frame_t f, out;
    uint8_t pat[8] = { 0x91U, 0x22U, 0x33U, 0x44U, 0x55U, 0x66U, 0x77U, 0xE8U };
    uint32_t i;

    /* A. First arrival of each of the 26 IDs is forwarded as classic extended frame, payload preserved.
     *    One ID per fresh init so the 8-per-ms drain limit does not matter. */
    for (i = 0U; i < 26U; i++) {
        vdc_main_init(NULL);
        pat[1] = (uint8_t)i;
        f = make_frame(k_raw26[i].id, 8U, pat);
        if (i == 0U) { f.canfd = true; f.dlc = 8U; } /* CAN-FD input still leaves as classic */
        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
        drain_n(1U);
        CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, k_raw26[i].id, &out), "raw26 first arrival forwarded to CANFD7");
        CHECK(out.id == k_raw26[i].id && out.extended && !out.canfd && out.dlc <= 8U, "raw26 classic extended DLC<=8");
        CHECK(out.data[0] == 0x91U && out.data[1] == (uint8_t)i && out.data[7] == 0xE8U, "raw26 payload preserved");
    }
    /* EVCC SIF also accepted on the other charge-port controller CTRL_B, and DLC>8 is truncated to 8 */
    vdc_main_init(NULL);
    f = make_frame(0x1C3FF456UL, 8U, pat);
    (void)vdc_can_if_rx_push(VDC_CAN_CTRL_B, &f);
    drain_n(1U);
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x1C3FF456UL, &out), "EVCC SIF from CTRL_B forwarded");

    vdc_main_init(NULL);
    f = make_frame(0x18012774UL, 8U, pat);
    f.dlc = 12U; f.canfd = true;
    (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
    drain_n(1U);
    CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, 0x18012774UL, &out) && out.dlc == 8U && !out.canfd,
          "raw26 CAN-FD DLC12 normalized to classic DLC8");

    /* B. 100 ms per-ID throttle */
    for (i = 0U; i < 26U; i++) {
        uint32_t fwd0, dec0;
        vdc_main_init(NULL);
        f = make_frame(k_raw26[i].id, 8U, pat);
        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);   /* t = 0: first arrival */
        drain_n(1U);                                   /* clock = 1 */
        vdc_can_pt_get_stats(&st);
        CHECK(st.enqueued_cnt == 1U, "raw26 throttle: first arrival enqueued");

        drain_n(9U);                                   /* clock = 10 -> elapsed 10 ms */
        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
        drain_n(40U);                                  /* clock = 50 -> elapsed 50 ms */
        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
        drain_n(49U);                                  /* clock = 99 -> elapsed 99 ms */
        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
        vdc_can_pt_get_stats(&st);
        CHECK(st.enqueued_cnt == 1U, "raw26 throttle: repeats at 10/50/99 ms decimated");
        CHECK(st.decimated_cnt == 3U, "raw26 throttle: 3 repeats counted as decimated");

        drain_n(1U);                                   /* clock = 100 -> elapsed 100 ms */
        vdc_can_pt_get_stats(&st);
        fwd0 = st.enqueued_cnt;
        dec0 = st.decimated_cnt;
        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
        vdc_can_pt_get_stats(&st);
        CHECK(st.enqueued_cnt == fwd0 + 1U && st.decimated_cnt == dec0, "raw26 throttle: frame at 100 ms forwarded");
    }

    /* C. No loopback: same IDs arriving (or transmitted) on CAN_CTRL_A are never re-forwarded */
    vdc_main_init(NULL);
    for (i = 0U; i < 26U; i++) {
        f = make_frame(k_raw26[i].id, 8U, pat);
        (void)vdc_can_if_rx_push(VDC_CAN_CTRL_A, &f);
        (void)vdc_can_if_tx(VDC_CAN_CTRL_A, &f);
    }
    vdc_can_pt_get_stats(&st);
    CHECK(st.enqueued_cnt == 0U, "raw26 no loopback from CAN_CTRL_A");

    /* C2. Wrong source bus is not forwarded (MCU only on D, aux HV only on E, EVCC SIF only on B/C) */
    vdc_main_init(NULL);
    f = make_frame(0x18012774UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    f = make_frame(0x18012778UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
    f = make_frame(0x1C3FF456UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
    f = make_frame(0x1C3FF456UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    vdc_can_pt_get_stats(&st);
    CHECK(st.enqueued_cnt == 0U, "raw26 wrong source bus not forwarded");

    /* D. DID 0xF026 toggles each new group independently */
    {
        static const uint8_t groups[3] = { VDC_PT_CFG_MCU_EN, VDC_PT_CFG_AUX_HV_EN, VDC_PT_CFG_EVCC_SIF_EN };
        uint32_t g;
        for (g = 0U; g < 3U; g++) {
            uint8_t wr[4] = { (uint8_t)(VDC_PT_CFG_DEFAULT_FLAGS & (uint8_t)~groups[g]),
                              (uint8_t)VDC_PT_TCU_MODE_THROTTLE_100MS, 0U, 0U };
            uint8_t rd[4] = { 0U, 0U, 0U, 0U };
            uint16_t rd_len = 4U;
            uint32_t in_group = 0U, other = 0U;
            vdc_main_init(NULL);
            CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, wr, 4U), "DID 0xF026 write disables one new group");
            CHECK(vdc_diag_uds_read_did(VDC_UDS_DID_PT_CONFIG, rd, &rd_len) && rd[0] == wr[0], "DID 0xF026 reads back new flag bits");
            vdc_can_pt_get_cfg(&cfg);
            CHECK((cfg.flags & groups[g]) == 0U, "disabled group bit cleared");
            for (i = 0U; i < 26U; i++) {
                uint32_t before;
                vdc_can_pt_get_stats(&st);
                before = st.enqueued_cnt;
                f = make_frame(k_raw26[i].id, 8U, pat);
                (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
                vdc_can_pt_get_stats(&st);
                if (k_raw26[i].flag == groups[g]) {
                    if (st.enqueued_cnt == before) { in_group++; }
                } else {
                    if (st.enqueued_cnt == before + 1U) { other++; }
                }
            }
            CHECK(in_group == ((groups[g] == VDC_PT_CFG_MCU_EN) ? 16U : (groups[g] == VDC_PT_CFG_AUX_HV_EN) ? 9U : 1U),
                  "DID 0xF026: disabled group forwards none of its IDs");
            CHECK(other == (26U - ((groups[g] == VDC_PT_CFG_MCU_EN) ? 16U : (groups[g] == VDC_PT_CFG_AUX_HV_EN) ? 9U : 1U)),
                  "DID 0xF026: other new groups unaffected");

            /* re-enable */
            wr[0] = (uint8_t)VDC_PT_CFG_DEFAULT_FLAGS;
            CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, wr, 4U), "DID 0xF026 re-enables group");
            vdc_can_pt_get_stats(&st);
            {
                uint32_t before = st.enqueued_cnt, got = 0U;
                for (i = 0U; i < 26U; i++) {
                    if (k_raw26[i].flag == groups[g]) {
                        f = make_frame(k_raw26[i].id, 8U, pat);
                        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
                        got++;
                    }
                }
                vdc_can_pt_get_stats(&st);
                CHECK(st.enqueued_cnt == before + got, "DID 0xF026: re-enabled group forwards again");
            }
        }
        /* Unknown bits above 0x7F are masked off */
        {
            uint8_t wr[4] = { 0xFFU, (uint8_t)VDC_PT_TCU_MODE_THROTTLE_100MS, 0U, 0U };
            CHECK(vdc_diag_uds_write_did(VDC_UDS_DID_PT_CONFIG, wr, 4U), "DID 0xF026 write 0xFF");
            vdc_can_pt_get_cfg(&cfg);
            CHECK(cfg.flags == 0x7FU, "DID 0xF026 masks undefined flag bits");
        }
    }

    /* E. Burst: 26 raw + 7 TCU_A + 8 thermal + 2 DCDC_H arrive together -> zero FIFO drops */
    vdc_main_init(NULL);
    for (i = 0U; i < 26U; i++) {
        f = make_frame(k_raw26[i].id, 8U, pat);
        (void)vdc_can_if_rx_push(k_raw26[i].bus, &f);
    }
    for (i = 0U; i < 7U; i++) {
        f = make_frame(k_tcu7[i], 8U, pat);
        (void)vdc_can_if_rx_push(VDC_CAN_CTRL_D, &f);
    }
    for (i = 0U; i < 8U; i++) {
        f = make_frame(k_therm8[i], 8U, pat);
        (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    }
    f = make_frame(0x18012771UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    f = make_frame(0x18022771UL, 8U, pat); (void)vdc_can_if_rx_push(VDC_CAN_CTRL_E, &f);
    vdc_can_pt_get_stats(&st);
    CHECK(st.enqueued_cnt == 43U, "burst: all 43 frames enqueued (26 raw + 7 TCU_A + 8 thermal + 2 DCDC_H)");
    CHECK(st.dropped_fifo_cnt == 0U, "burst: 0 FIFO drops");
    CHECK(st.mcu_cnt == 16U && st.aux_hv_cnt == 9U && st.evcc_sif_cnt == 1U, "burst: raw group counters 16/9/1");
    CHECK(st.tcu_a_cnt == 7U && st.thermal_cnt == 8U && st.dcdc_h_cnt == 2U, "burst: TCU/thermal/DCDC_H counters");
    drain_n(6U); /* 8 frames per ms -> 43 frames need 6 ms */
    vdc_can_pt_get_stats(&st);
    CHECK(st.forwarded_cnt == 43U, "burst: all 43 frames forwarded to CANFD7 within 6 ms");
    for (i = 0U; i < 26U; i++) {
        CHECK(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, k_raw26[i].id, &out) && !out.canfd && out.extended && out.dlc <= 8U,
              "burst: raw26 ID present on CANFD7 as classic extended");
    }
    CHECK(VDC_PT_FIFO_DEPTH >= 64U, "FIFO depth sized for burst");
}

int main(void)
{
    printf("=== Windrose VDC Gen 2: C7 Summary Frames & Raw Passthrough Host Test ===\n");
    test_part_a_passthrough();
    test_raw26_passthrough();
    test_part_b_c7_summary_frames();
    test_tiered_cycles();
    printf("C7+PASSTHROUGH PASSED: %u  FAILED: %u  TOTAL: %u\n", g_pass, g_fail, g_pass + g_fail);
    return (g_fail == 0U) ? 0 : 1;
}
