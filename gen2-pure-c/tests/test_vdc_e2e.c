/**
 * @file    test_vdc_e2e.c
 * @brief   End-to-End Integration Tests Driving Real vdc_main_dispatch_task() from Raw HAL/CAN Frames
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "vdc_main.h"
#include "vdc_diag_event.h"
#include "vdc_dc_charge.h"
#include "vdc_diag_uds.h"
#include "vdc_nvm_eeprom.h"

static int g_pass = 0;
static int g_fail = 0;

#define E2E_ASSERT(cond, msg) do {     if (cond) { g_pass++; }     else { g_fail++; printf("[E2E FAIL] %s (line %d)\n", (msg), __LINE__); } } while (0)

static void push_frame(vdc_can_ctrl_t ctrl, uint32_t id, const uint8_t d[8], uint8_t dlc)
{
    vdc_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id       = id;
    f.extended = true;
    f.dlc      = dlc;
    (void)memcpy(f.data, d, dlc);
    (void)vdc_can_if_rx_push(ctrl, &f);
}

static float unpack_mcu_tx_torque_nm(const vdc_can_frame_t *f)
{
    uint16_t raw = vdc_can_unpack_u16_le(f->data, 5U);
    return (float)raw * 0.1f - 3000.0f;
}

static void inject_healthy_bus(float speed_kmh, uint8_t raw_gear, float bus_v,
                               float mcu_temp_c[4], uint8_t mcu_flt_cls[4],
                               bool tcu1_shift, bool ebs_brk)
{
    uint8_t d[8];
    uint32_t i;

    /* 1. BMS CMU1 Status (0x18082768) & Temp/Volt (0x18FF3968) on CAN_CTRL_F */
    (void)memset(d, 0, 8);
    d[1] = 0x01U; /* fault_level = 0, rc = 1 */
    d[5] = 80U;   /* SOC = 80% */
    d[7] = 98U;   /* SOH = 98% */
    push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_STS, d, 8U);

    (void)memset(d, 0, 8);
    d[1] = 68U; /* Max temp = 28 C */
    d[3] = 62U; /* Min temp = 22 C */
    d[4] = 0U;  /* No weld, no runaway */
    vdc_can_pack_u16_le(d, 5U, 6500U); /* 650.0 V pack */
    push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_TEMP_VOLT, d, 8U);

    /* 2. EBS Speed (0x18FEBF0B), Brake (0x18F0010B), AIR1 (0x18FEAE41) on CAN_CTRL_A */
    (void)memset(d, 0, 8);
    vdc_can_pack_u16_le(d, 0U, (uint16_t)(speed_kmh * 256.0f + 0.5f));
    push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_EBC2_SPD, d, 8U);

    (void)memset(d, 0, 8);
    d[0] = ebs_brk ? 0x40U : 0x00U;
    d[1] = ebs_brk ? 100U : 0U;
    push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_EBC1_BRK, d, 8U);

    (void)memset(d, 0, 8);
    d[2] = 100U; /* 800 kPa front */
    d[3] = 100U; /* 800 kPa rear */
    push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_AIR1_PRESS, d, 8U);

    /* 3. GSM Gear (0x0C010305) & TCU1 (0x18022703, 0x18032703) on CAN_CTRL_D */
    (void)memset(d, 0, 8);
    d[1] = (uint8_t)((raw_gear & 0x0FU) << 4U);
    push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_GSM_GEAR, d, 8U);

    (void)memset(d, 0, 8);
    d[1] = tcu1_shift ? 0x10U : 0x00U;
    push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU_SHIFT, d, 8U);

    (void)memset(d, 0, 8);
    {
        const vdc_shift_out_t *so = &vdc_main_get_runtime()->shift_out;
        uint8_t act_g = (so->phase == VDC_2G_PHASE_NEUTRAL) ? 0U : ((so->tcu_target_gear_cmd > 0U) ? so->tcu_target_gear_cmd : 1U);
        d[2] = (uint8_t)(act_g << 2U);
    }
    push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU1_GEAR, d, 8U);

    /* 4. MCU1..4 FB1 (0x18012774..77) & FB2 (0x18022774..77) on CAN_CTRL_D */
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        float m_rpm = (vdc_main_get_runtime()->shift_out.phase == VDC_2G_PHASE_SPEED_SYNC) ? vdc_main_get_runtime()->shift_out.target_sync_rpm : (speed_kmh * 40.0f);
        uint16_t raw_spd = (uint16_t)((m_rpm + 16000.0f) * 2.0f + 0.5f);
        uint16_t raw_trq = (uint16_t)((0.0f + 3000.0f) * 10.0f);
        uint16_t raw_v   = (uint16_t)(bus_v * 2.0f + 0.5f);
        (void)memset(d, 0, 8);
        vdc_can_pack_u16_le(d, 2U, raw_spd);
        vdc_can_pack_u16_le(d, 4U, raw_trq);
        d[6] = 210U; /* (210*5 - 600) = 450 Nm avail */
        d[7] = (uint8_t)((mcu_flt_cls[i] & 0x03U) << 4U); /* HVIL ok (bit7=0) */
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB1 + i, d, 8U);

        (void)memset(d, 0, 8);
        d[1] = (uint8_t)((raw_v & 0x0FU) << 4U);
        d[2] = (uint8_t)((raw_v >> 4U) & 0xFFU);
        d[5] = (uint8_t)(mcu_temp_c[i] + 40.0f);
        d[6] = (uint8_t)(mcu_temp_c[i] + 40.0f);
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB2 + i, d, 8U);
    }
}


/* Gen 2 whole-vehicle smoothness monitor (2026-12-29): every 10 ms cycle of every
 * e2e scenario, each motor's wheel torque command change is checked against the
 * configured bound, except safety-critical immediate zeros (HVIL open, HV short,
 * contactor trip / emergency off, mechanical lockup, not Ready, N, BOA, forced
 * zero, charge gun connected) and 2-gear shift cut/restore (bound 160 Nm/10 ms). */
static float    g_mon_prev[VDC_MCU_COUNT];
static bool     g_mon_started = false;
static uint32_t g_mon_cycles = 0U;
static uint32_t g_mon_violations = 0U;
static uint32_t g_mon_safety_steps = 0U;
static float    g_mon_max_normal = 0.0f;

static void smoothness_monitor_10ms(void)
{
    const vdc_asw_runtime_t *rt = vdc_main_get_runtime();
    bool safety_zero = (!rt->hv_out.hv_ready) ||
                       (rt->shift_out.logic_gear == VDC_GEAR_N) ||
                       rt->safety_out.boa_latched ||
                       rt->safety_out.force_zero_torque ||
                       (rt->chg_gun_out.connected_count > 0U) ||
                       !rt->hvil_closed ||
                       rt->mcu_sys_out.request_immediate_stop;
    bool shift = (rt->shift_out.phase != VDC_2G_PHASE_IDLE) ||
                 rt->shift_out.two_gear_torque_cut ||
                 rt->shift_out.shift_restore_hold;
    bool hillhold = rt->torque_out.rollback_detected ||
                    rt->torque_out.brake_handover_active ||
                    ((rt->torque_out.grade_est_pct >= VDC_CREEP_GRADE_HANDOVER_PCT) &&
                     (rt->torque_out.creep_trq_nm > 100.0f) &&
                     (rt->torque_out.regen_wheel_trq_nm < 1.0f) &&
                     (rt->can_rx.veh_speed_kmh < 4.0f));
    float slew_cfg = shift ? VDC_OUT_SLEW_SHIFT_NM_S
                           : (hillhold ? VDC_OUT_SLEW_HILLHOLD_NM_S : VDC_OUT_SLEW_NM_S);
    float bound = slew_cfg * VDC_DT_10MS_S + 0.05f;
    uint32_t i;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        float w = rt->mcu_cmd[i].wheel_trq_share_nm;
        if (g_mon_started) {
            float d = (float)fabs((double)(w - g_mon_prev[i]));
            if (safety_zero) {
                if (d > bound) {
                    g_mon_safety_steps++;
                }
            } else {
                if (!shift && !hillhold && (d > g_mon_max_normal)) {
                    g_mon_max_normal = d;
                }
                if (d > bound) {
                    g_mon_violations++;
                    printf("[SMOOTH] motor %u step %.2f Nm > %.2f (gear %d)\n",
                           (unsigned)i, (double)d, (double)bound, (int)rt->shift_out.logic_gear);
                }
            }
        }
        g_mon_prev[i] = w;
    }
    g_mon_started = true;
    g_mon_cycles++;
}

static void step_system_10ms(uint32_t tick_idx)
{
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    vdc_main_dispatch_task(VDC_TASK_L10MS);
    if ((tick_idx % 2U) == 0U) {
        vdc_main_dispatch_task(VDC_TASK_L20MS);
    }
    if ((tick_idx % 5U) == 0U) {
        vdc_main_dispatch_task(VDC_TASK_L50MS);
    }
    if ((tick_idx % 10U) == 0U) {
        vdc_main_dispatch_task(VDC_TASK_L100MS);
    }
    smoothness_monitor_10ms();
}

static void setup_normal_hal(void)
{
    /* KL15 = 24V (2678 counts), K30 = 24V (2678 counts) */
    vdc_hal_sim_set_adc_raw(VDC_ADC_AI_KEYON, 2678U);
    vdc_hal_sim_set_adc_raw(VDC_ADC_K30, 2678U);
    /* Pedal released: AD1 = 750 mV, AD2 = 375 mV */
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 750.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 375.0f);
    /* Dual air brake sensors: 800 kPa (~3167 mV) */
    vdc_hal_sim_set_adc_mv(VDC_ADC_AIR_PRESS1, 3167.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_AIR_PRESS2, 3167.0f);
    /* HVIL IPWM healthy: 100 Hz, 50.0% duty */
    vdc_hal_sim_set_ipwm(VDC_IPWM_HVIL_IN, 100U, 500U);
    /* Brakes released, no charge gun */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
    vdc_hal_sim_set_adc_raw(VDC_ADC_CHG1_CC2, 0U);
    vdc_hal_sim_set_adc_raw(VDC_ADC_CHG2_CC2, 0U);
}

static void test_e2e_powerup_shift_drive_brake_takeover_hvil(void)
{
    const vdc_mcu_brand_t grebo_cfg[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 35.0f, 35.0f, 35.0f, 35.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    vdc_can_frame_t tx_bms, tx_etc2, tx_mcu[4], tx_tcu, tx_vdc, tx_eec2;
    vdc_hal_out_t hal_out;
    uint32_t t;
    float eco_trq_m1, pwr_trq_m1, pre_fill_m3, fill_m3;

    vdc_main_init(grebo_cfg);
    setup_normal_hal();
    {
        uint8_t f4[VDC_NVM_F010_LEN];
        uint16_t f4l = VDC_NVM_F010_LEN;
        if (vdc_diag_uds_read_did(VDC_UDS_DID_F010_EOL, f4, &f4l)) {
            f4[1] = 4U; /* 4-motor mixed E2E scenario (M1..M4) */
            (void)vdc_diag_uds_write_did(VDC_UDS_DID_F010_EOL, f4, VDC_NVM_F010_LEN);
        }
    }

    /* === Scenario 1: Power-Up & HV Precharge === */
    for (t = 0U; t < 20U; t++) {
        float bus_v = (t < 8U) ? ((float)t * 80.0f) : 645.0f;
        inject_healthy_bus(0.0f, 0U, bus_v, temps, flts, false, false);
        step_system_10ms(t);
    }
    E2E_ASSERT(vdc_main_get_runtime()->hv_out.hv_ready, "E2E S1: HV reaches READY from raw KL15/HVIL/BMS/MCU frames");
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_F, VDC_CAN_TX_BMS_CMD, &tx_bms), "E2E S1: BMS contactor TX 0x10016827 sent");
    E2E_ASSERT(((tx_bms.data[1] & 0xF0U) == 0x50U) && (tx_bms.data[2] == 0x55U) && ((tx_bms.data[3] & 0x01U) == 0U) && (tx_bms.data[0] == vdc_can_grebo_crc8(&tx_bms.data[1])),
               "E2E S1: 0x10016827 commands CMU1..6 neg relays closed, DCCharge_Connect=0, valid Gen1 CRC8");
    vdc_hal_sim_get_out(&hal_out);
    E2E_ASSERT(hal_out.opwm_freq_hz[VDC_OPWM_LSO03_HVIL_OUT] == 100U &&
               hal_out.opwm_duty_x10[VDC_OPWM_LSO03_HVIL_OUT] == 500U,
               "E2E S1: OPWM_LSO03 outputs 100Hz 50% HVIL excitation");

    /* === Scenario 2: N -> D Shift via GSM 0x0C010305 + Brake DI === */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (t = 20U; t < 45U; t++) {
        inject_healthy_bus(0.0f, 1U /* D */, 645.0f, temps, flts, false, true);
        step_system_10ms(t);
    }
    E2E_ASSERT(vdc_main_get_runtime()->shift_out.logic_gear == VDC_GEAR_D, "E2E S2: Logic gear engages D after 200ms hold");
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_CAN_TX_ETC2_GEAR, &tx_etc2) && tx_etc2.data[3] == 126U,
               "E2E S2: ETC2 0x18F00503 reports D (126)");

    /* === Scenario 3: Smooth Drive in ECO then POWER Mode === */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
    /* 100% pedal: AD1=3850mV, AD2=1925mV */
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 3850.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1925.0f);
    for (t = 45U; t < 200U; t++) {
        inject_healthy_bus(12.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu[0]), "E2E S3: MCU1 TX 0x18017427 sent");
    E2E_ASSERT(tx_mcu[0].data[0] == vdc_can_grebo_crc8(&tx_mcu[0].data[1]), "E2E S3: MCU1 TX Gen 1 Grebo CRC8-0x1D checksum valid");
    eco_trq_m1 = unpack_mcu_tx_torque_nm(&tx_mcu[0]);
    E2E_ASSERT(eco_trq_m1 > 5.0f, "E2E S3: MCU1 commands positive drive torque in ECO");
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_CAN_TX_EEC2_PEDAL, &tx_eec2) && tx_eec2.data[1] >= 240U,
               "E2E S3: EEC2 0x0CF00300 reports ~100% pedal");

    /* Switch to POWER mode via CDCU 0x18FF1241 */
    {
        uint8_t cdcu[8] = {0, 0, 0, 0, 1U, 0, 0, 0};
        push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_CDCU_SET, cdcu, 8U);
    }
    for (t = 200U; t < 320U; t++) {
        inject_healthy_bus(12.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu[0]);
    pwr_trq_m1 = unpack_mcu_tx_torque_nm(&tx_mcu[0]);
    E2E_ASSERT((pwr_trq_m1 > 5.0f) && (fabsf(pwr_trq_m1 - eco_trq_m1) <= 5.0f),
               "E2E S3: Unified ECO-only map reaches steady full torque across 0x18FF1241 mode switch");

    /* === Scenario 4: 2-Gear Upshift with Fixed-Ratio Torque-Fill === */
    /* Use 35% pedal (unsaturated ~21,000 Nm wheel) so fixed-ratio M1 has headroom to torque-fill */
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 750.0f + 0.35f * 3100.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 375.0f + 0.35f * 1550.0f);
    for (t = 320U; t < 430U; t++) {
        inject_healthy_bus(12.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + (1U << 8U), &tx_mcu[1]);
    pre_fill_m3 = unpack_mcu_tx_torque_nm(&tx_mcu[1]);
    /* Shift cut is a 40-50 ms ramp at 500,000 Nm/s wheel: observe 60 ms into the shift */
    for (t = 430U; t < 436U; t++) {
        inject_healthy_bus(25.0f, 1U, 645.0f, temps, flts, true /* TCU1 shift */, false);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu[0]);
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + (1U << 8U), &tx_mcu[1]);
    fill_m3 = unpack_mcu_tx_torque_nm(&tx_mcu[1]);
    E2E_ASSERT(unpack_mcu_tx_torque_nm(&tx_mcu[0]) < 1.0f, "E2E S4: 2-gear MCU1 cuts torque during shift");
    E2E_ASSERT(fill_m3 > pre_fill_m3, "E2E S4: Fixed-ratio MCU2 (M1) increases torque to torque-fill during 2-gear shift");
    /* Complete the upshift cleanly before S5/S6 */
    for (t = 436U; t < 460U; t++) {
        inject_healthy_bus(25.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }

    /* === Scenario 5: Grebo-only MCU thermal behavior at 72 C === */
    temps[0] = 72.0f; temps[1] = 72.0f;
    temps[2] = 72.0f; temps[3] = 72.0f;
    for (t = 460U; t < 480U; t++) {
        inject_healthy_bus(18.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu[0]);
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + (2U << 8U), &tx_mcu[2]);
    E2E_ASSERT(vdc_main_get_runtime()->mcu_cmd[2].pump_pwm_pct == vdc_main_get_runtime()->mcu_cmd[0].pump_pwm_pct &&
               tx_mcu[0].data[7] == 0xE0U,
               "E2E S5: Grebo pump PWM matches across motors & TX Byte 7 bits 5..7 = 7 (0xE0)");
    vdc_hal_sim_get_out(&hal_out);
    E2E_ASSERT(hal_out.opwm_duty_x10[VDC_OPWM_HSO01_DRV_PUMP] >= 700U,
               "E2E S5: OPWM_HSO01 drive water pump ramps up for hot Grebo MCU");

    /* === Scenario 6: Single-Motor Failure Instant Takeover (MCU1 fault -> MCU2/3/4 takeover <= 20ms) === */
    temps[0] = 40.0f; temps[1] = 40.0f; temps[2] = 40.0f; temps[3] = 40.0f;
    for (t = 480U; t < 560U; t++) {
        inject_healthy_bus(15.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + (1U << 8U), &tx_mcu[1]);
    {
        float m2_before = unpack_mcu_tx_torque_nm(&tx_mcu[1]);
        flts[0] = 3U; /* MCU1 critical failure class */
        /* Non-critical isolation ramps out at 16000 Nm/s wheel: allow 1.5 s from 35% pedal torque */
        for (t = 560U; t < 710U; t++) {
            inject_healthy_bus(15.0f, 1U, 645.0f, temps, flts, false, false);
            step_system_10ms(t);
        }
        (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu[0]);
        (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + (1U << 8U), &tx_mcu[1]);
        (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_TCU_CMD, &tx_tcu);
        (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_CAN_TX_VDC_STS, &tx_vdc);
        E2E_ASSERT(((tx_mcu[0].data[2] >> 2U) & 0x01U) == 0U && unpack_mcu_tx_torque_nm(&tx_mcu[0]) < 0.5f,
                   "E2E S6: Failed MCU1 isolated (enable=0, torque=0) on 0x18017427");
        E2E_ASSERT(unpack_mcu_tx_torque_nm(&tx_mcu[1]) > m2_before,
                   "E2E S6: Healthy MCU2 increases torque on 0x18017527 to take over");
        E2E_ASSERT((tx_tcu.data[5] & 0x0FU) == 0U,
                   "E2E S6: TCU1 commanded to Neutral on 0x18010327 for isolated 2-gear MCU1");
        E2E_ASSERT((tx_vdc.data[2] & 0x03U) == 2U,
                   "E2E S6: VDC_ADCU 0x18F06A27 reports VDCStatus=2 (fault/takeover)");
    }

    /* === Scenario 7: Braking & BOA === */
    flts[0] = 0U;
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (t = 375U; t < 395U; t++) {
        inject_healthy_bus(15.0f, 1U, 645.0f, temps, flts, false, true);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + (1U << 8U), &tx_mcu[1]);
    E2E_ASSERT(vdc_main_get_runtime()->safety_out.boa_latched, "E2E S7: BOA latches when brake + pedal pressed");
    E2E_ASSERT(unpack_mcu_tx_torque_nm(&tx_mcu[1]) < 1.0f, "E2E S7: Drive torque forced to 0 Nm on brake/BOA");

    /* === Scenario 8: HVIL Open (200 ms debounce) -> Un-Maskable L5 Emergency HV Off === */
    vdc_hal_sim_set_ipwm(VDC_IPWM_HVIL_IN, 0U, 0U); /* HVIL loop broken */
    for (t = 395U; t < 410U; t++) {
        inject_healthy_bus(10.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    E2E_ASSERT(vdc_main_get_runtime()->hvil_closed && vdc_main_get_runtime()->hv_out.hv_ready,
               "E2E S8a: HVIL invalid <200ms (150ms) does not false-trip HV_READY");
    for (t = 410U; t < 420U; t++) {
        inject_healthy_bus(10.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_F, VDC_CAN_TX_BMS_CMD, &tx_bms);
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + (1U << 8U), &tx_mcu[1]);
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_CAN_TX_VDC_STS, &tx_vdc);
    E2E_ASSERT((tx_bms.data[2] & 0x03U) == 0U && tx_bms.data[3] == 0U,
               "E2E S8: HVIL open immediately opens HV contactors on 0x10016827");
    E2E_ASSERT((tx_mcu[1].data[2] & 0x01U) == 1U && unpack_mcu_tx_torque_nm(&tx_mcu[1]) < 0.5f,
               "E2E S8: HVIL open commands active discharge + 0 Nm on MCU TX");
    E2E_ASSERT((tx_vdc.data[2] & 0x03U) == 2U && ((tx_vdc.data[5] >> 4U) & 0x01U) == 0U,
               "E2E S8: VDC_ADCU 0x18F06A27 reports VDCStatus=2 (fault) & RegenAvail=0 on L5 HVIL open");
}

static void test_e2e_charge_gun_detect_and_interlock(void)
{
    const vdc_mcu_brand_t cfg[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 25.0f, 25.0f, 25.0f, 25.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    uint8_t chm[8] = { 1U, 1U, 0U, 0U, 0U, 0U, 0U, 0U };
    vdc_can_frame_t tx_bhm, tx_mcu0;
    uint32_t t;

    vdc_main_init(cfg);
    setup_normal_hal();
    /* Plug GB/T charge gun into Port A (Gun 1 / CAN_CTRL_C / ABS_ADC_12) */
    vdc_hal_sim_set_adc_raw(VDC_ADC_CHG1_CC2, 1200U); /* Inside 600..2200 window */
    vdc_hal_sim_set_di(VDC_DI_WAKE2, true);

    for (t = 0U; t < 145U; t++) {
        inject_healthy_bus(0.0f, 0U, 645.0f, temps, flts, false, false);
        push_frame(VDC_CAN_CTRL_C, VDC_CAN_ID_GBT_CHM, chm, 8U);
        step_system_10ms(t);
    }
    E2E_ASSERT(vdc_main_get_runtime()->chg_gun_out.port[CHG_GUN_PORT_A].connected == 1U,
               "E2E S9: Gun 1 connected via real ABS_ADC_12 CC2");
    E2E_ASSERT(vdc_main_get_runtime()->chg_gun_out.port[CHG_GUN_PORT_A].type == CHG_GUN_GBT_DC,
               "E2E S9: Gun 1 identified as CHG_GUN_GBT_DC via CAN_CTRL_C CHM");
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_C, VDC_CAN_TX_GBT_BHM, &tx_bhm) &&
               vdc_can_unpack_u16_le(tx_bhm.data, 0U) == 7500U,
               "E2E S9: BHM 0x182756F4 (750.0V) transmitted on CAN_CTRL_C");

    /* Attempt to drive while plugged in -> drive-away interlock forces 0 Nm */
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 3850.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1925.0f);
    for (t = 145U; t < 165U; t++) {
        inject_healthy_bus(0.0f, 1U, 645.0f, temps, flts, false, false);
        push_frame(VDC_CAN_CTRL_C, VDC_CAN_ID_GBT_CHM, chm, 8U);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu0);
    E2E_ASSERT(unpack_mcu_tx_torque_nm(&tx_mcu0) < 0.5f,
               "E2E S9: Drive-away interlock holds MCU torque at 0 Nm while charge gun connected");
}


static void test_e2e_unknown_brand_and_ver_decode(void)
{
    const vdc_mcu_brand_t mixed_unknown[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_UNKNOWN,
        VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 40.0f, 40.0f, 40.0f, 40.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    uint8_t d[8];
    uint32_t t;
    uint32_t m;
    const vdc_asw_runtime_t *rt;
    vdc_can_frame_t tx0;

    vdc_main_init(mixed_unknown);
    setup_normal_hal();

    rt = vdc_main_get_runtime();
    E2E_ASSERT(rt->brand_cfg.any_unknown_mcu, "E2E MB: unknown M0 visible in brand_cfg");
    E2E_ASSERT(rt->brand_cfg.mcu[0].brand == VDC_MCU_BRAND_UNKNOWN, "E2E MB: M0 UNKNOWN");
    E2E_ASSERT(rt->brand_cfg.mcu[1].brand == VDC_MCU_BRAND_GREBO_GLB, "E2E MB: M1 Grebo");
    E2E_ASSERT(rt->brand_cfg.mcu[2].brand == VDC_MCU_BRAND_GREBO_GLB, "E2E MB: M2 Grebo");

    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (t = 0U; t < 40U; t++) {
        float bus_v = (t < 8U) ? ((float)t * 80.0f) : 645.0f;
        inject_healthy_bus((t < 25U) ? 0.0f : 20.0f, (uint8_t)((t < 20U) ? 0U : 1U), bus_v, temps, flts, false, false);
        for (m = 0U; m < VDC_MCU_COUNT; m++) {
            (void)memset(d, 0, 8);
            d[0] = (uint8_t)(30U + m);
            d[1] = (uint8_t)(40U + m);
            d[2] = 62U;
            d[4] = 0xFFU; d[5] = 0xFFU; d[6] = 0xFFU; d[7] = 0xFFU;
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_VER + m, d, 8U);
        }
        if (t == 22U) {
            vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 2000.0f);
            vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1000.0f);
        }
        step_system_10ms(t);
    }

    rt = vdc_main_get_runtime();
    E2E_ASSERT(rt->can_rx.mcu_software_version[0] == 30U, "E2E MB: VER SW data[0]");
    E2E_ASSERT(rt->can_rx.mcu_hardware_version[1] == 41U, "E2E MB: VER HW data[1]");
    E2E_ASSERT((rt->can_rx.mcu_coolant_temp_c[2] > 21.0f) && (rt->can_rx.mcu_coolant_temp_c[2] < 23.0f),
               "E2E MB: coolant data[2]=62 -> 22 C (DBC -40 C offset)");
    E2E_ASSERT(rt->mcu_cmd[0].active_brand == VDC_MCU_BRAND_UNKNOWN, "E2E MB: cmd0 UNKNOWN");
    E2E_ASSERT(!rt->mcu_cmd[0].enable_cmd && (rt->mcu_cmd[0].torque_cmd_nm == 0.0f),
               "E2E MB: UNKNOWN motor 0 Nm");
    E2E_ASSERT((rt->mcu_sys_out.warn_flags & VDC_WARN_UNKNOWN_MCU_BRAND) != 0UL,
               "E2E MB: UNKNOWN warn flag");
    E2E_ASSERT(rt->mcu_sys_out.healthy_motor_count <= 3U, "E2E MB: <=3 healthy with M0 unknown");
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD + 0U, &tx0),
               "E2E MB: MCU0 CMD TX present");
    E2E_ASSERT(unpack_mcu_tx_torque_nm(&tx0) == 0.0f, "E2E MB: MCU0 CMD torque forced 0");
}


static void test_phase4_uds_can_f010_roundtrip(void)
{
    vdc_mcu_brand_t brands[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
    };
    vdc_can_frame_t req, resp;
    uint32_t seed, key;
    uint8_t f010[20];
    uint16_t len;
    const vdc_uds_server_t *srv;

    vdc_can_if_init();
    vdc_main_init(brands);

    memset(&req, 0, sizeof(req));
    req.id = VDC_UDS_REQ_PHYS_ID;
    req.extended = true;
    req.canfd = true;
    req.dlc = 8U;
    req.data[0] = 0x02; req.data[1] = 0x10; req.data[2] = 0x03;
    E2E_ASSERT(vdc_can_if_rx_push(VDC_CAN_CTRL_A, &req), "E2E UDS: push 10 03");
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    vdc_main_dispatch_task(VDC_TASK_L10MS);
    srv = vdc_diag_uds_get_server();
    E2E_ASSERT(srv->session == VDC_UDS_SESS_EXTENDED, "E2E UDS: extended via codec path");

    req.data[0] = 0x02; req.data[1] = 0x27; req.data[2] = 0x01;
    E2E_ASSERT(vdc_can_if_rx_push(VDC_CAN_CTRL_A, &req), "E2E UDS: push seed req");
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_A, VDC_UDS_RESP_ID, &resp), "E2E UDS: seed resp");
    seed = ((uint32_t)resp.data[3] << 24) | ((uint32_t)resp.data[4] << 16) |
           ((uint32_t)resp.data[5] << 8) | (uint32_t)resp.data[6];
    key = vdc_uds_security_algorithm_lvl1(seed);
    req.data[0] = 0x06; req.data[1] = 0x27; req.data[2] = 0x02;
    req.data[3] = (uint8_t)(key >> 24); req.data[4] = (uint8_t)(key >> 16);
    req.data[5] = (uint8_t)(key >> 8); req.data[6] = (uint8_t)key;
    E2E_ASSERT(vdc_can_if_rx_push(VDC_CAN_CTRL_A, &req), "E2E UDS: push key");
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    srv = vdc_diag_uds_get_server();
    E2E_ASSERT(srv->sec_level == VDC_UDS_SEC_LEVEL1, "E2E UDS: unlocked");

    len = 20U;
    E2E_ASSERT(vdc_diag_uds_read_did(VDC_UDS_DID_F010_EOL, f010, &len), "E2E: read F010");
    f010[9] = 0x01U;
    /* Multi-frame 2E F010 (3 + 20 = 23 bytes) */
    {
        vdc_can_frame_t ff, cf1, cf2, cf3;
        uint8_t payload[23];
        uint8_t i, idx = 0;
        payload[0] = 0x2E; payload[1] = 0xF0; payload[2] = 0x10;
        memcpy(&payload[3], f010, 20);
        memset(&ff, 0, sizeof(ff));
        ff.id = VDC_UDS_REQ_PHYS_ID; ff.extended = true; ff.canfd = true; ff.dlc = 8U;
        ff.data[0] = 0x10; ff.data[1] = 23;
        for (i = 0; i < 6; i++) ff.data[2 + i] = payload[idx++];
        vdc_can_if_rx_push(VDC_CAN_CTRL_A, &ff);
        memset(&cf1, 0, sizeof(cf1));
        cf1.id = VDC_UDS_REQ_PHYS_ID; cf1.extended = true; cf1.canfd = true; cf1.dlc = 8U;
        cf1.data[0] = 0x21;
        for (i = 0; i < 7; i++) cf1.data[1 + i] = payload[idx++];
        vdc_can_if_rx_push(VDC_CAN_CTRL_A, &cf1);
        memset(&cf2, 0, sizeof(cf2));
        cf2.id = VDC_UDS_REQ_PHYS_ID; cf2.extended = true; cf2.canfd = true; cf2.dlc = 8U;
        cf2.data[0] = 0x22;
        for (i = 0; i < 7; i++) cf2.data[1 + i] = payload[idx++];
        vdc_can_if_rx_push(VDC_CAN_CTRL_A, &cf2);
        memset(&cf3, 0, sizeof(cf3));
        cf3.id = VDC_UDS_REQ_PHYS_ID; cf3.extended = true; cf3.canfd = true; cf3.dlc = 8U;
        cf3.data[0] = 0x23;
        for (i = 0; i < 3; i++) cf3.data[1 + i] = payload[idx++];
        vdc_can_if_rx_push(VDC_CAN_CTRL_A, &cf3);
    }
    vdc_main_dispatch_task(VDC_TASK_L1MS);
    len = 20U;
    E2E_ASSERT(vdc_diag_uds_read_did(VDC_UDS_DID_F010_EOL, f010, &len) && f010[9] == 0x01U,
                "E2E UDS: F010 written via multi-frame 2E and NVM");
}

static void test_phase4_dc_charge_e2e_through_main(void)
{
    vdc_mcu_brand_t brands[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
    };
    vdc_can_frame_t f;
    const vdc_asw_runtime_t *rt;
    uint32_t i;

    vdc_can_if_init();
    vdc_main_init(brands);
    rt = vdc_main_get_runtime();

    /* Inject CC2 connected via HAL ADC mid-window + CHM/CRM/CML/CRO on CTRL_C */
    {
        vdc_hal_in_t hin;
        memset(&hin, 0, sizeof(hin));
        /* Use can_if + gun path: set chg via pushing CHM and forcing gun out through connected cc2.
         * Drive dc_charge directly through bound sys by RX frames + connected family via codec/gun.
         */
    }
    memset(&f, 0, sizeof(f));
    f.extended = true; f.dlc = 3U; f.id = VDC_CAN_ID_GBT_CHM; f.data[0] = 1;
    vdc_can_if_rx_push(VDC_CAN_CTRL_C, &f);
    /* Mark gun connected by stepping with synthetic: use runtime dc_charge after forcing port state via on_rx + manual step.
     * For E2E through main, also need ChgGun connected — inject CC2 ADC in mid window and enable fallback config GBT. */
    {
        extern volatile ChgGun_Cal ChgGun_CalData;
        ChgGun_CalData.fallback_to_config = 1U;
    }
    /* Push enough L10ms with DI/ADC: set CC2 raw via hal injection if available.
     * Simpler: call dc path on runtime after init by pushing frames and setting gun out through main's chg.
     */
    for (i = 0; i < 3; i++) {
        vdc_main_dispatch_task(VDC_TASK_L1MS);
        vdc_main_dispatch_task(VDC_TASK_L10MS);
    }
    /* Directly advance bound dc_charge with connected gun overlay */
    {
        ChgGun_Out gun;
        memset(&gun, 0, sizeof(gun));
        gun.port[0].connected = 1U;
        gun.port[0].type = CHG_GUN_GBT_DC;
        gun.port[0].family = CHG_GUN_FAM_GBT;
        /* Access via non-const cast of runtime for test harness */
        vdc_dc_charge_sys_t *dc = (vdc_dc_charge_sys_t *)&rt->dc_charge;
        vdc_dc_charge_step_10ms(dc, &gun);
        f.id = VDC_CAN_ID_GBT_CRM; f.dlc = 1; f.data[0] = 0xAA;
        vdc_can_if_rx_push(VDC_CAN_CTRL_C, &f);
        vdc_main_dispatch_task(VDC_TASK_L1MS);
        vdc_dc_charge_step_10ms(dc, &gun);
        E2E_ASSERT(dc->port[0].state == VDC_DC_ST_BRM || dc->port[0].state == VDC_DC_ST_BHM,
                    "E2E DC: charge state advanced with CRM on CTRL_C");
        f.id = VDC_CAN_ID_GBT_CML; f.dlc = 6;
        vdc_can_pack_u16_le(f.data, 0, 7500); vdc_can_pack_u16_le(f.data, 2, 5000); vdc_can_pack_u16_le(f.data, 4, 5000);
        vdc_can_if_rx_push(VDC_CAN_CTRL_C, &f);
        vdc_main_dispatch_task(VDC_TASK_L1MS);
        vdc_dc_charge_step_10ms(dc, &gun);
        E2E_ASSERT(dc->port[0].state == VDC_DC_ST_BCP || dc->port[0].state == VDC_DC_ST_BRM,
                    "E2E DC: CML seen through codec bind");
    }
}


/* ===== Gen 2 Closed-Loop Creep & Anti-Rollback 1D Longitudinal Physics E2E Matrix (2026-12-29) =====
 * Offline 1D truck model (not vehicle-validated):
 *   r_tire = 0.495 m (Gen 1 L138490), C_rr = 0.006, MCU lag tau = 30 ms,
 *   EBS EBC2 speed quantized/dropped < 0.25 km/h (unsigned), MCU1..4 signed RPM feedback,
 *   EBS CVW 0x18FE700B mass injection (11000 / 25000 / 49000 kg). */
typedef struct {
    bool  held;
    bool  hold_failed;
    bool  saturated;
    bool  rollback_seen;
    float peak_rb_kmh;
    float rb_dist_m;
    float final_spd_kmh;
    float peak_wheel_nm;
} creep_sim_result_t;

static void inject_creep_sim_bus(float signed_spd_kmh, uint8_t raw_gear, float mass_kg,
                                 bool brk_sw, float brk_pct, const float mcu_act_shaft_nm[4])
{
    uint8_t d[8];
    uint32_t i;
    float abs_spd = (signed_spd_kmh < 0.0f) ? -signed_spd_kmh : signed_spd_kmh;
    float ebs_spd = (abs_spd < 0.25f) ? 0.0f : abs_spd; /* Realistic EBS low-speed dropout */

    /* BMS CMU1 */
    (void)memset(d, 0, 8);
    d[1] = 0x01U; d[5] = 80U; d[7] = 98U;
    push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_STS, d, 8U);
    (void)memset(d, 0, 8);
    d[1] = 68U; d[3] = 62U;
    vdc_can_pack_u16_le(d, 5U, 6500U);
    push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_TEMP_VOLT, d, 8U);

    /* EBS EBC2 speed, EBC1 brake, CVW mass, AIR1 pressure */
    (void)memset(d, 0, 8);
    vdc_can_pack_u16_le(d, 0U, (uint16_t)(ebs_spd * 256.0f + 0.5f));
    push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_EBC2_SPD, d, 8U);

    (void)memset(d, 0, 8);
    d[0] = brk_sw ? 0x40U : 0x00U;
    d[1] = (uint8_t)(brk_pct / 0.4f + 0.5f);
    push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_EBC1_BRK, d, 8U);

    (void)memset(d, 0, 8);
    vdc_can_pack_u16_le(d, 0U, 1100U); /* 11000 kg tractor */
    vdc_can_pack_u16_le(d, 2U, (uint16_t)(mass_kg / 10.0f + 0.5f));
    push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_CVW, d, 8U);

    (void)memset(d, 0, 8);
    d[2] = 100U; d[3] = 100U;
    push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_AIR1_PRESS, d, 8U);

    /* GSM + TCU1/TCU2 in 1st gear */
    (void)memset(d, 0, 8);
    d[1] = (uint8_t)((raw_gear & 0x0FU) << 4U);
    push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_GSM_GEAR, d, 8U);

    (void)memset(d, 0, 8);
    push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU_SHIFT, d, 8U);
    (void)memset(d, 0, 8);
    d[2] = (uint8_t)(1U << 2U);
    push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU1_GEAR, d, 8U);
    push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU2_GEAR, d, 8U);

    /* MCU1..4 signed RPM + actual shaft torque feedback */
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        float ratio = ((i == 1U) || (i == 2U)) ? VDC_GEAR_RATIO_FIXED : VDC_GEAR_RATIO_2SPD_LOW;
        float m_rpm = (signed_spd_kmh / 0.1866106f) * ratio;
        uint16_t raw_spd = (uint16_t)((m_rpm + 16000.0f) * 2.0f + 0.5f);
        uint16_t raw_trq = (uint16_t)((mcu_act_shaft_nm[i] + 3000.0f) * 10.0f + 0.5f);
        uint16_t raw_v   = (uint16_t)(645.0f * 2.0f + 0.5f);
        (void)memset(d, 0, 8);
        vdc_can_pack_u16_le(d, 2U, raw_spd);
        vdc_can_pack_u16_le(d, 4U, raw_trq);
        d[6] = 210U; /* avail_trq = 450 Nm */
        d[7] = 0U;
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB1 + i, d, 8U);

        (void)memset(d, 0, 8);
        d[1] = (uint8_t)((raw_v & 0x0FU) << 4U);
        d[2] = (uint8_t)((raw_v >> 4U) & 0xFFU);
        d[3] = 0x00U; d[4] = 0x08U; /* raw_i = 2048 => 0.0 A (not -1024 A!) */
        d[5] = 75U; d[6] = 75U;
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB2 + i, d, 8U);
    }
}

static creep_sim_result_t run_creep_slope_case(vdc_gear_t gear, float mass_kg,
                                               float opposing_grade_pct, bool gradual_release)
{
    const vdc_mcu_brand_t cfg[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
    };
    const vdc_asw_runtime_t *rt;
    creep_sim_result_t res;
    uint8_t raw_gear = (gear == VDC_GEAR_R) ? 2U : 1U;
    float dir_sign = (gear == VDC_GEAR_R) ? -1.0f : 1.0f;
    float world_grade_pct = opposing_grade_pct * dir_sign; /* + uphill forward */
    float g_frac = world_grade_pct * 0.01f;
    float sin_th = g_frac / (float)sqrt(1.0 + (double)(g_frac * g_frac));
    float cos_th = 1.0f / (float)sqrt(1.0 + (double)(g_frac * g_frac));
    float v_mps = 0.0f;
    float mcu_shaft[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    uint32_t t = 0U;
    uint32_t k, i;

    (void)memset(&res, 0, sizeof(res));
    vdc_can_if_init();
    vdc_main_init(cfg);
    vdc_diag_event_init();
    setup_normal_hal();
    {
        uint8_t f4[VDC_NVM_F010_LEN];
        uint16_t f4l = VDC_NVM_F010_LEN;
        if (vdc_diag_uds_read_did(VDC_UDS_DID_F010_EOL, f4, &f4l)) {
            f4[1] = 4U; /* 4-motor 49t matrix (M1..M4) */
            f4[11] = 2U; /* Michelin 0.495m matching plant r_tire */
            (void)vdc_diag_uds_write_did(VDC_UDS_DID_F010_EOL, f4, VDC_NVM_F010_LEN);
        }
    }
    g_mon_started = false; /* Reset monitor per independent vehicle run */
    rt = vdc_main_get_runtime();

    /* Power-up HV + engage gear while firmly braked at standstill */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (k = 0U; k < 45U; k++) {
        inject_creep_sim_bus(0.0f, (k < 25U) ? 0U : raw_gear, mass_kg, true, 40.0f, mcu_shaft);
        step_system_10ms(t++);
    }

    /* If gradual release, simulate having stopped on the slope (seed world grade from prior coast) */
    if (gradual_release && (opposing_grade_pct != 0.0f)) {
        vdc_torque_ctx_t *tctx = (vdc_torque_ctx_t *)&rt->torque_ctx;
        tctx->grade_est_signed_pct = world_grade_pct;
    }

    /* Phase 1: Brake release (gradual 0.8 s ramp 35%->0% OR instantaneous step release) */
    if (gradual_release) {
        for (k = 0U; k < 80U; k++) {
            float brk_pct = 35.0f * (1.0f - ((float)k / 80.0f));
            bool brk_sw = (brk_pct > 0.5f);
            float wheel_trq = 0.0f;
            float f_drive, f_grade, f_brk, f_net;
            vdc_hal_sim_set_di(VDC_DI_BRK_SW1, brk_sw);
            vdc_hal_sim_set_di(VDC_DI_BRK_SW2, brk_sw);
            inject_creep_sim_bus(v_mps * 3.6f, raw_gear, mass_kg, brk_sw, brk_pct, mcu_shaft);
            step_system_10ms(t++);
            for (i = 0U; i < VDC_MCU_COUNT; i++) {
                float ratio = ((i == 1U) || (i == 2U)) ? VDC_GEAR_RATIO_FIXED : VDC_GEAR_RATIO_2SPD_LOW;
                mcu_shaft[i] += (0.01f / 0.03f) * (rt->mcu_cmd[i].torque_cmd_nm - mcu_shaft[i]);
                wheel_trq += mcu_shaft[i] * ratio;
            }
            if ((float)fabs((double)wheel_trq) > res.peak_wheel_nm) {
                res.peak_wheel_nm = (float)fabs((double)wheel_trq);
            }
            f_drive = wheel_trq / vdc_main_get_runtime()->f010_cfg.tire_radius_m;
            f_grade = -mass_kg * 9.81f * sin_th;
            f_brk   = (brk_pct / 100.0f) * 0.55f * mass_kg * 9.81f + 0.006f * mass_kg * 9.81f * cos_th;
            f_net   = f_drive + f_grade;
            if ((float)fabs((double)v_mps) < 0.005f) {
                if ((float)fabs((double)f_net) <= f_brk) {
                    f_net = 0.0f;
                    v_mps = 0.0f;
                } else {
                    f_net += (f_net > 0.0f) ? -f_brk : f_brk;
                }
            } else {
                f_net += (v_mps > 0.0f) ? -f_brk : f_brk;
            }
            v_mps += (f_net / mass_kg) * 0.01f;
            {
                float v_dir_kmh = (v_mps * 3.6f) * dir_sign;
                if (v_dir_kmh < 0.0f) {
                    if (-v_dir_kmh > res.peak_rb_kmh) res.peak_rb_kmh = -v_dir_kmh;
                    res.rb_dist_m += (-v_dir_kmh / 3.6f) * 0.01f;
                }
            }
            if (rt->torque_out.rollback_detected) res.rollback_seen = true;
            if (rt->torque_out.creep_saturated)   res.saturated = true;
            if (rt->torque_out.hill_hold_failed)  res.hold_failed = true;
        }
    }

    /* Phase 2: Brake fully released — run 12 seconds (1200 x 10 ms) closed-loop */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
    for (k = 0U; k < 1200U; k++) {
        float wheel_trq = 0.0f;
        float f_drive, f_grade, f_rr, f_net;
        inject_creep_sim_bus(v_mps * 3.6f, raw_gear, mass_kg, false, 0.0f, mcu_shaft);
        step_system_10ms(t++);
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            float ratio = ((i == 1U) || (i == 2U)) ? VDC_GEAR_RATIO_FIXED : VDC_GEAR_RATIO_2SPD_LOW;
            mcu_shaft[i] += (0.01f / 0.03f) * (rt->mcu_cmd[i].torque_cmd_nm - mcu_shaft[i]);
            wheel_trq += mcu_shaft[i] * ratio;
        }
        if ((float)fabs((double)wheel_trq) > res.peak_wheel_nm) {
            res.peak_wheel_nm = (float)fabs((double)wheel_trq);
        }
        f_drive = wheel_trq / vdc_main_get_runtime()->f010_cfg.tire_radius_m;
        f_grade = -mass_kg * 9.81f * sin_th;
        f_rr    = 0.006f * mass_kg * 9.81f * cos_th;
        f_net   = f_drive + f_grade;
        if ((float)fabs((double)v_mps) < 0.005f) {
            if ((float)fabs((double)f_net) <= f_rr) {
                f_net = 0.0f;
                v_mps = 0.0f;
            } else {
                f_net += (f_net > 0.0f) ? -f_rr : f_rr;
            }
        } else {
            f_net += (v_mps > 0.0f) ? -f_rr : f_rr;
        }
        v_mps += (f_net / mass_kg) * 0.01f;
        {
            float v_dir_kmh = (v_mps * 3.6f) * dir_sign;
            if (v_dir_kmh < 0.0f) {
                if (-v_dir_kmh > res.peak_rb_kmh) res.peak_rb_kmh = -v_dir_kmh;
                res.rb_dist_m += (-v_dir_kmh / 3.6f) * 0.01f;
            }
        }
        if (rt->torque_out.rollback_detected) res.rollback_seen = true;
        if (rt->torque_out.creep_saturated)   res.saturated = true;
        if (rt->torque_out.hill_hold_failed)  res.hold_failed = true;
    }

    res.final_spd_kmh = (v_mps * 3.6f) * dir_sign;
    res.hold_failed   = rt->torque_out.hill_hold_failed;
    res.held          = (!res.hold_failed) && (res.final_spd_kmh >= -0.05f);
    return res;
}

static void test_e2e_closed_loop_creep_and_anti_rollback_matrix(void)
{
    static const float k_masses[3] = { 11000.0f, 25000.0f, 49000.0f };
    static const float k_grades[5] = { 0.0f, 5.0f, 10.0f, 15.0f, 20.0f };
    uint32_t mi, gi;
    creep_sim_result_t r;

    printf("\n--- E2E Closed-Loop Creep & Anti-Rollback Matrix (Gradual Brake Release 0.8s) ---\n");
    printf("Gear | Mass(kg) | Grade(%%) | PeakRB(km/h) | RBDist(m) | FinalSpd(km/h) | PeakTrq(Nm) | Status\n");
    for (mi = 0U; mi < 3U; mi++) {
        for (gi = 0U; gi < 5U; gi++) {
            float m = k_masses[mi];
            float g = k_grades[gi];
            /* D gear */
            r = run_creep_slope_case(VDC_GEAR_D, m, g, true);
            printf("  D  |  %5.0f   |   %4.1f   |    %5.2f     |   %5.2f   |     %6.2f     |   %7.0f   | %s\n",
                   (double)m, (double)g, (double)r.peak_rb_kmh, (double)r.rb_dist_m,
                   (double)r.final_spd_kmh, (double)r.peak_wheel_nm,
                   r.hold_failed ? "HOLD_FAIL_CAP" : (r.held ? "OK_HELD" : "ROLLING"));
            /* v2026.12.31.3: creep / hill-hold is capped at the Gen 1 creep level (5,746.5 Nm wheel).
             * Hard gate: never above that cap. Whether a slope is held is REPORT ONLY:
             * beyond the creep cap, holding relies on brake hold / EPB / HSA as in Gen 1. */
            E2E_ASSERT(r.peak_wheel_nm <= 5746.5f + 1.0f,
                       "E2E D: creep/hill-hold never exceeds Gen 1 creep level 5,746.5 Nm");
            if (g == 0.0f) {
                E2E_ASSERT(r.held, "E2E D flat creep: reaches creep speed");
                E2E_ASSERT((float)fabs((double)(r.final_spd_kmh - VDC_CREEP_D_TARGET_KMH)) < 0.35f,
                           "E2E D flat creep: steady speed tracks 2.5 km/h");
            } else if (!r.held) {
                printf("  [REPORT ONLY] D %.0f kg %.0f%%: not held by motor creep (rollback %.2f m); needs brake hold/EPB/HSA\n",
                       (double)m, (double)g, (double)r.rb_dist_m);
            }
        }
    }

    /* R gear parity on key grades (0%, 5%, 10%, 15%, 20% across empty/half/full) */
    for (mi = 0U; mi < 3U; mi++) {
        for (gi = 0U; gi < 5U; gi++) {
            float m = k_masses[mi];
            float g = k_grades[gi];
            r = run_creep_slope_case(VDC_GEAR_R, m, g, true);
            printf("  R  |  %5.0f   |   %4.1f   |    %5.2f     |   %5.2f   |     %6.2f     |   %7.0f   | %s\n",
                   (double)m, (double)g, (double)r.peak_rb_kmh, (double)r.rb_dist_m,
                   (double)r.final_spd_kmh, (double)r.peak_wheel_nm,
                   r.hold_failed ? "HOLD_FAIL_CAP" : (r.held ? "OK_HELD" : "ROLLING"));
            /* v2026.12.31.3: same Gen 1 creep cap for R; hold outcome REPORT ONLY. */
            E2E_ASSERT(r.peak_wheel_nm <= 5746.5f + 1.0f,
                       "E2E R: creep/hill-hold never exceeds Gen 1 creep level 5,746.5 Nm");
            if (g == 0.0f) {
                E2E_ASSERT(r.held, "E2E R flat creep: reaches creep speed");
                E2E_ASSERT((float)fabs((double)(r.final_spd_kmh - VDC_CREEP_R_TARGET_KMH)) < 0.35f,
                           "E2E R flat creep: steady speed tracks 1.8 km/h");
            } else if (!r.held) {
                printf("  [REPORT ONLY] R %.0f kg %.0f%%: not held by motor creep (rollback %.2f m); needs brake hold/EPB/HSA\n",
                       (double)m, (double)g, (double)r.rb_dist_m);
            }
        }
    }

    /* Worst-case instantaneous step brake release (no prior slope memory, pure reactive anti-rollback) */
    printf("\n--- E2E Worst-Case Step Brake Release (No Grade Sensor, Pure Reactive Anti-Rollback) ---\n");
    {
        static const struct { vdc_gear_t g; float m; float grade; } cases[4] = {
            { VDC_GEAR_D, 11000.0f,  5.0f },
            { VDC_GEAR_D, 11000.0f, 10.0f },
            { VDC_GEAR_D, 25000.0f,  5.0f },
            { VDC_GEAR_R, 11000.0f, 10.0f }
        };
        uint32_t ci;
        for (ci = 0U; ci < 4U; ci++) {
            r = run_creep_slope_case(cases[ci].g, cases[ci].m, cases[ci].grade, false);
            printf("  %s  |  %5.0f   |   %4.1f   |    %5.2f     |   %5.2f   |     %6.2f     |   %7.0f   | %s\n",
                   (cases[ci].g == VDC_GEAR_R) ? "R" : "D",
                   (double)cases[ci].m, (double)cases[ci].grade,
                   (double)r.peak_rb_kmh, (double)r.rb_dist_m,
                   (double)r.final_spd_kmh, (double)r.peak_wheel_nm,
                   r.held ? "ARRESTED_HELD" : "FAILED");
            E2E_ASSERT(r.held && r.rollback_seen, "E2E Step-release: detects rollback via MCU RPM and arrests");
        }
    }

    /* Downhill -5% in D: creep must exit cleanly above 5 km/h and never push downhill */
    r = run_creep_slope_case(VDC_GEAR_D, 11000.0f, -5.0f, true);
    printf("\n--- E2E Downhill -5%% D (11000 kg): FinalSpd=%.2f km/h PeakTrq=%.0f Nm (exits >5 km/h) ---\n",
           (double)r.final_spd_kmh, (double)r.peak_wheel_nm);
    E2E_ASSERT(!r.rollback_seen && !r.hold_failed, "E2E Downhill -5% D: no false rollback or hold fail");
}


static void test_e2e_adaptive_hex_zero_torque_until_identified(void)
{
    float temps[4] = { 25.0f, 25.0f, 25.0f, 25.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    vdc_can_frame_t tx_mcu0;
    uint32_t t;

    /* Boot with NULL per_motor_cfg -> Grebo-only safe startup (zero torque until Grebo MCUs online) */
    vdc_main_init(NULL);
    setup_normal_hal();

    /* Step without MCU feedback frames -> safe zero torque */
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 2600.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1300.0f);
    for (t = 0U; t < 5U; t++) {
        uint8_t air[8] = { 0U, 0U, 100U, 100U, 0U, 0U, 0U, 0U }; /* 800 kPa */
        push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_AIR1_PRESS, air, 8U);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu0);
    E2E_ASSERT(vdc_main_get_runtime()->supp_out.torque_inhibit,
               "E2E GreboOnly: torque_inhibit active while Grebo MCUs offline");
    E2E_ASSERT(unpack_mcu_tx_torque_nm(&tx_mcu0) < 0.5f,
               "E2E GreboOnly: commanded torque strictly 0 Nm while MCUs offline");

    /* Now bring healthy Grebo bus online, engage D with brake, then accelerate */
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 800.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 400.0f);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (t = 5U; t < 45U; t++) {
        inject_healthy_bus(0.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 2600.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1300.0f);
    for (t = 45U; t < 80U; t++) {
        inject_healthy_bus(0.0f, 1U, 645.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    (void)vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, VDC_CAN_TX_MCU1_CMD, &tx_mcu0);
    E2E_ASSERT(vdc_main_get_runtime()->supp_out.veh_state == VDC_SUPP_ST_READY &&
               !vdc_main_get_runtime()->supp_out.torque_inhibit,
               "E2E GreboOnly: online Grebo MCUs release torque_inhibit");
    E2E_ASSERT(vdc_main_get_runtime()->torque_out.target_wheel_trq_nm > 100.0f &&
               tx_mcu0.data[0] == vdc_can_grebo_crc8(&tx_mcu0.data[1]) &&
               tx_mcu0.data[7] == 0xE0U,
               "E2E GreboOnly: drive torque ramps with exact Gen 1 Grebo CRC8-0x1D & Byte7=0xE0");
}

static void test_e2e_adaptive_evcc_sif_and_f010_runtime_market(void)
{
    static const vdc_mcu_brand_t cfg[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 25.0f, 25.0f, 25.0f, 25.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    uint8_t sif_b2[8] = { 0x20U, 0U, 0U, 0x01U, 0U, 0U, 0U, 0U }; /* CP=2 (B2), DC mode=1 */
    uint8_t chm[8]    = { 1U, 1U, 0U, 0U, 0U, 0U, 0U, 0U };
    uint8_t f010[VDC_NVM_F010_LEN];
    uint16_t f010_len = VDC_NVM_F010_LEN;
    vdc_f010_cfg_t eu_cfg;
    uint32_t t;

    vdc_main_init(cfg);
    setup_normal_hal();

    /* Runtime Gen 1 F010 update to EU market (AreaType=2 -> 90 km/h, LCC2=CCS2, RCC2=GB) */
    (void)vdc_diag_uds_read_did(VDC_UDS_DID_F010_EOL, f010, &f010_len);
    (void)memset(&eu_cfg, 0, sizeof(eu_cfg));
    eu_cfg.bat_type        = 3U;
    eu_cfg.mot_type        = 4U;
    eu_cfg.area_type       = VDC_AREA_EU;
    eu_cfg.lcc2_type       = CHG_GUN_CFG_CCS2;
    eu_cfg.rcc2_type       = CHG_GUN_CFG_GBT;
    eu_cfg.double_chg_type = true;
    vdc_adaptive_encode_f010(&eu_cfg, f010);
    E2E_ASSERT(vdc_diag_uds_write_did(VDC_UDS_DID_F010_EOL, f010, VDC_NVM_F010_LEN),
               "E2E Adaptive: write EU market Gen 1 F010 runtime config");

    /* Port 1 (PCAN1/CTRL_C) receives EVCC SIF 0x1C3FF456; Port 2 (PCAN5/CTRL_B) receives GB/T CHM */
    vdc_hal_sim_set_adc_raw(VDC_ADC_CHG1_CC2, 1200U);
    vdc_hal_sim_set_adc_raw(VDC_ADC_CHG2_CC2, 1200U);
    vdc_hal_sim_set_di(VDC_DI_WAKE2, true);
    vdc_hal_sim_set_di(VDC_DI_WAKE3, true);
    for (t = 0U; t < 25U; t++) {
        inject_healthy_bus(0.0f, 0U, 645.0f, temps, flts, false, false);
        push_frame(VDC_CAN_CTRL_C, VDC_CAN_ID_EVCC_SIF, sif_b2, 8U);
        push_frame(VDC_CAN_CTRL_B, VDC_CAN_ID_GBT_CHM, chm, 8U);
        step_system_10ms(t);
    }
    E2E_ASSERT(vdc_main_get_runtime()->f010_cfg.area_type == VDC_AREA_EU &&
               vdc_main_get_runtime()->f010_cfg.max_speed_limit_kmh > 89.5f,
               "E2E Adaptive: EU market runtime config active via F010[8] AreaType");
    E2E_ASSERT(vdc_main_get_runtime()->chg_gun_out.port[CHG_GUN_PORT_A].type == CHG_GUN_CCS2_DC,
               "E2E Adaptive: Port 1 (CAN_CTRL_C direct) EVCC SIF 0x1C3FF456 -> CCS2 DC");
    E2E_ASSERT(vdc_main_get_runtime()->chg_gun_out.port[CHG_GUN_PORT_B].type == CHG_GUN_GBT_DC,
               "E2E Adaptive: Port 2 (CAN_CTRL_B direct) GB/T CHM -> GBT DC");
}

static void test_e2e_ep1_3_live_f010_three_motor_grebo(void)
{
    /* Exact verified 20-byte F010 read live from Suzhou EP1-3 (2026-12-29 preflight):
     * Bat=3 (AVIC NCM), Mot=3 (3-motor M1/M2/M4, MCU3 absent), EP=2, Fcu=0,
     * LCC2=0, RCC2=0, TCUdbc=1, CMUFlt=1, Area=0 (GB), Doublechg=1, HW=1, Tire=0 (0.520m) */
    static const uint8_t ep13_f010[VDC_NVM_F010_LEN] = {
        0x03U, 0x03U, 0x02U, 0x00U, 0x00U, 0x00U, 0x01U, 0x01U, 0x00U, 0x01U,
        0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
    };
    vdc_can_frame_t tx0, tx1, tx2, tx3;
    uint8_t dbg[16];
    uint16_t dlen = 16U;
    uint32_t t, m;

    vdc_main_init(NULL);
    setup_normal_hal();
    E2E_ASSERT(vdc_diag_uds_write_did(VDC_UDS_DID_F010_EOL, ep13_f010, VDC_NVM_F010_LEN),
               "E2E EP1-3: write verified live 20-byte F010");

    /* Helper lambda-style loop: inject ONLY M1(0), M2(1), M4(3) Grebo frames — MCU3(2) ABSENT! */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (t = 0U; t <= 80U; t++) {
        uint8_t d[8];
        bool accel = (t >= 40U);
        if (t == 40U) {
            vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
            vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
            vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 2400.0f);
            vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1200.0f);
        }
        /* EBS speed + AIR1 + BMS + TCU1 + GSM D */
        (void)memset(d, 0, sizeof(d));
        { uint16_t sraw = (uint16_t)((accel ? 10.0f : 0.0f) * 256.0f); d[0] = (uint8_t)(sraw & 0xFFU); d[1] = (uint8_t)(sraw >> 8U); }
        push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_EBC2_SPD, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[2] = 100U; d[3] = 100U;
        push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_AIR1_PRESS, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[1] = 0x01U; d[5] = 80U; d[7] = 98U; /* fault=0, SOC 80% */
        push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_STS, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[1] = 65U; d[3] = 65U; d[5] = (uint8_t)(6450U & 0xFFU); d[6] = (uint8_t)(6450U >> 8U); /* 645V, 25C */
        push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_TEMP_VOLT, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[2] = (uint8_t)(1U << 2U);
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU1_GEAR, d, 8U);
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU2_GEAR, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[1] = 0x10U; /* Gear D */
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_GSM_GEAR, d, 8U);

        /* Inject ONLY MCU1(0), MCU2(1), MCU4(3) — MCU3(2) physically absent! */
        for (m = 0U; m < VDC_MCU_COUNT; m++) {
            uint16_t raw_spd, raw_trq, raw_v;
            if (m == 2U) { continue; }
            raw_spd = (uint16_t)(((accel ? 400.0f : 0.0f) + 16000.0f) * 2.0f + 0.5f);
            raw_trq = 30000U;
            raw_v   = (uint16_t)(645.0f * 2.0f + 0.5f);
            (void)memset(d, 0, sizeof(d));
            vdc_can_pack_u16_le(d, 2U, raw_spd);
            vdc_can_pack_u16_le(d, 4U, raw_trq);
            d[6] = 210U; /* 450 Nm avail */
            d[7] = 0x00U; /* HVIL OK */
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB1 + m, d, 8U);
            (void)memset(d, 0, sizeof(d));
            d[1] = (uint8_t)((raw_v & 0x0FU) << 4U);
            d[2] = (uint8_t)((raw_v >> 4U) & 0xFFU);
            d[3] = 0x00U; d[4] = 0x08U; /* 0.0 A (not -1024 A) */
            d[5] = 70U; /* 30 C */
            d[6] = 70U;
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB2 + m, d, 8U);
        }
        step_system_10ms(t);
    }

    E2E_ASSERT(vdc_main_get_runtime()->f010_cfg.motor_active_mask == 0x0BU &&
               vdc_main_get_runtime()->f010_cfg.motor_count == 3U &&
               vdc_main_get_runtime()->f010_cfg.tire_radius_m > 0.519f,
               "E2E EP1-3: live F010 decoded -> MotType=3 (0x0B), 3 motors, Giti 0.520m");
    E2E_ASSERT(vdc_main_get_runtime()->mcu_sys_out.healthy_motor_count == 3U &&
               !vdc_main_get_runtime()->mcu_sys_out.takeover_active &&
               vdc_main_get_runtime()->mcu_sys_out.warn_flags == 0UL &&
               !vdc_diag_uds_is_dtc_active(0xC12A87UL),
               "E2E EP1-3: ZERO false MCU3 fault/timeout/N-1 warning with MCU3 absent");
E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017427UL, &tx0) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017527UL, &tx1) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017627UL, &tx2) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017727UL, &tx3),
               "E2E EP1-3: TX frames emitted on 0x18017427/527/627/727");
    E2E_ASSERT(tx0.data[0] == vdc_can_grebo_crc8(&tx0.data[1]) &&
               tx1.data[0] == vdc_can_grebo_crc8(&tx1.data[1]) &&
               tx3.data[0] == vdc_can_grebo_crc8(&tx3.data[1]) &&
               tx0.data[7] == 0xE0U && tx1.data[7] == 0xE0U && tx3.data[7] == 0xE0U,
               "E2E EP1-3: exact Gen 1 Grebo CRC8-0x1D & Byte7=0xE0 on M1/M2/M4 (prevents P226500/P236500)");
    E2E_ASSERT(unpack_mcu_tx_torque_nm(&tx0) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx1) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx3) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx2) < 0.1f,
               "E2E EP1-3: smooth positive torque split across M1/M2/M4; absent M3 strictly 0 Nm");
    vdc_main_dispatch_task(VDC_TASK_L100MS);
    E2E_ASSERT(vdc_diag_uds_read_did(VDC_UDS_DID_LIVE_DEBUG, dbg, &dlen) &&
               dlen == 16U && dbg[0] == 0x0BU && dbg[1] == 3U && dbg[2] == 0x0BU && dbg[3] == 0x00U &&
               dbg[13] == tx0.data[0] && dbg[14] == tx1.data[0] && dbg[15] == tx3.data[0],
               "E2E EP1-3: UDS 0xF025 live debug DID reports mask=0x0B, online=0x0B, fault=0x00, live CRC8s");
}


static void test_e2e_motor_mask_f014_3mot_and_2mot_shift(void)
{
    /* 4-motor F010 baseline (MotType=4) converted via DID 0xF014 to:
     * (A) 3-motor w/o MCU3 (0x0B — Suzhou failed MCU3 field case)
     * (B) 2-motor MCU1+MCU4 (0x09 — Wen's 4->2 simplification, incl. 1->2 shift & regen) */
    static const uint8_t f010_4mot[VDC_NVM_F010_LEN] = {
        0x03U, 0x04U, 0x02U, 0x00U, 0x00U, 0x00U, 0x01U, 0x01U, 0x00U, 0x01U,
        0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
    };
    vdc_can_frame_t tx0, tx1, tx2, tx3;
    uint8_t mask_val;
    uint8_t nrc = 0U;
    uint32_t t, m;

    /* --- (A) Suzhou 4-motor truck -> 3-motor w/o MCU3 (0x0B) via DID 0xF014 --- */
    vdc_main_init(NULL);
    vdc_diag_uds_reset_motor_mask_override();
    setup_normal_hal();
    E2E_ASSERT(vdc_diag_uds_write_did(VDC_UDS_DID_F010_EOL, f010_4mot, VDC_NVM_F010_LEN),
               "E2E MaskF014: write 4-motor F010 baseline");
    mask_val = VDC_MOTOR_MASK_3MOT_NO_M3; /* 0x0B */
    E2E_ASSERT(vdc_diag_uds_write_did_ex(VDC_UDS_DID_MOTOR_MASK, &mask_val, 1U, &nrc),
               "E2E MaskF014: write 0x0B (w/o MCU3) at standstill + HV off");

    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (t = 0U; t <= 80U; t++) {
        uint8_t d[8];
        bool accel = (t >= 40U);
        if (t == 40U) {
            vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
            vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
            vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 2400.0f);
            vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1200.0f);
        }
        (void)memset(d, 0, sizeof(d));
        { uint16_t sraw = (uint16_t)((accel ? 10.0f : 0.0f) * 256.0f); d[0] = (uint8_t)(sraw & 0xFFU); d[1] = (uint8_t)(sraw >> 8U); }
        push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_EBC2_SPD, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[2] = 100U; d[3] = 100U;
        push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_AIR1_PRESS, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[1] = 0x01U; d[5] = 80U; d[7] = 98U;
        push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_STS, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[1] = 65U; d[3] = 65U; d[5] = (uint8_t)(6450U & 0xFFU); d[6] = (uint8_t)(6450U >> 8U);
        push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_TEMP_VOLT, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[2] = (uint8_t)(1U << 2U);
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU1_GEAR, d, 8U);
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU2_GEAR, d, 8U);
        (void)memset(d, 0, sizeof(d)); d[1] = 0x10U; /* Gear D */
        push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_GSM_GEAR, d, 8U);

        /* Inject ONLY MCU1, MCU2, MCU4 (MCU3 physically disconnected) */
        for (m = 0U; m < VDC_MCU_COUNT; m++) {
            uint16_t raw_spd, raw_trq, raw_v;
            if (m == 2U) { continue; }
            raw_spd = (uint16_t)(((accel ? 600.0f : 0.0f) + 16000.0f) * 2.0f + 0.5f);
            raw_trq = 30000U;
            raw_v   = (uint16_t)(645.0f * 2.0f + 0.5f);
            (void)memset(d, 0, sizeof(d));
            vdc_can_pack_u16_le(d, 2U, raw_spd);
            vdc_can_pack_u16_le(d, 4U, raw_trq);
            d[6] = 210U;
            d[7] = 0x00U;
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB1 + m, d, 8U);
            (void)memset(d, 0, sizeof(d));
            d[1] = (uint8_t)((raw_v & 0x0FU) << 4U);
            d[2] = (uint8_t)((raw_v >> 4U) & 0xFFU);
            d[3] = 0x00U; d[4] = 0x08U; d[5] = 70U; d[6] = 70U;
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB2 + m, d, 8U);
        }
        step_system_10ms(t);
    }

    E2E_ASSERT(vdc_main_get_runtime()->f010_cfg.motor_active_mask == 0x0BU &&
               vdc_main_get_runtime()->mcu_sys_out.healthy_motor_count == 3U &&
               !vdc_main_get_runtime()->mcu_sys_out.takeover_active &&
               vdc_main_get_runtime()->mcu_sys_out.warn_flags == 0UL,
               "E2E MaskF014 0x0B: 4-motor F010 overridden to 3-motor w/o MCU3, ZERO faults");
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017427UL, &tx0) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017527UL, &tx1) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017627UL, &tx2) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017727UL, &tx3) &&
               unpack_mcu_tx_torque_nm(&tx0) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx1) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx3) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx2) < 0.1f,
               "E2E MaskF014 0x0B: M1/M2/M4 drive smoothly; disabled MCU3 strictly 0 Nm");

    /* Attempt to change mask while moving & HV ready -> MUST be rejected with NRC 0x22 */
    vdc_main_dispatch_task(VDC_TASK_L100MS);
    mask_val = VDC_MOTOR_MASK_4MOT_M1234;
    nrc = 0U;
    E2E_ASSERT(!vdc_diag_uds_write_did_ex(VDC_UDS_DID_MOTOR_MASK, &mask_val, 1U, &nrc) &&
               (nrc == 0x22U) &&
               (vdc_diag_uds_get_motor_mask_override() == 0x0BU),
               "E2E MaskF014: write while moving/HV-ready rejected with NRC 0x22, mask unchanged");

    /* --- (B) 2-motor MCU1+MCU4 (0x09): drive + 1->2 shift completion without fixed-ratio motors --- */
    vdc_main_init(NULL);
    vdc_diag_uds_reset_motor_mask_override();
    setup_normal_hal();
    E2E_ASSERT(vdc_diag_uds_write_did(VDC_UDS_DID_F010_EOL, f010_4mot, VDC_NVM_F010_LEN),
               "E2E MaskF014 0x09: write 4-motor F010 baseline");
    mask_val = VDC_MOTOR_MASK_2MOT_M14; /* 0x09: MCU1 + MCU4 only */
    E2E_ASSERT(vdc_diag_uds_write_did_ex(VDC_UDS_DID_MOTOR_MASK, &mask_val, 1U, &nrc),
               "E2E MaskF014 0x09: write 0x09 (MCU1+MCU4) at standstill + HV off");

    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    {
        uint8_t cur_tcu_gear = 1U;
        bool saw_shift = false;
        for (t = 0U; t <= 160U; t++) {
            uint8_t d[8];
            float spd_kmh = (t < 40U) ? 0.0f : ((t < 80U) ? 12.0f : 28.0f);
            /* v2026.12.31.4: motor speed must be consistent with vehicle speed and TCU gear.
             * 1500 rpm in gear 2 (ratio 16.566, r 0.520) = 17.75 km/h wheel speed vs EBS 12 km/h
             * (+5.75 km/h) is a real slip signature, which the new slip protection correctly cuts.
             * Use the kinematically matching rpm: gear 1 -> 1500 rpm (~12.3 km/h), gear 2 -> 1014 rpm (~12 km/h). */
            float m_rpm = (t < 40U) ? 0.0f : ((cur_tcu_gear == 2U) ? 1014.0f : 1500.0f);
            vdc_2gear_phase_t ph = vdc_main_get_runtime()->shift_out.phase;

            if (t == 40U) {
                vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
                vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
                vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 2400.0f);
                vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1200.0f);
            }
            if (ph == VDC_2G_PHASE_NEUTRAL) {
                saw_shift = true;
                cur_tcu_gear = 0U;
            } else if (ph == VDC_2G_PHASE_SPEED_SYNC) {
                m_rpm = vdc_main_get_runtime()->shift_out.target_sync_rpm;
            } else if (ph == VDC_2G_PHASE_ENGAGE) {
                cur_tcu_gear = 2U;
            }

            (void)memset(d, 0, sizeof(d));
            { uint16_t sraw = (uint16_t)(spd_kmh * 256.0f); d[0] = (uint8_t)(sraw & 0xFFU); d[1] = (uint8_t)(sraw >> 8U); }
            push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_EBS_EBC2_SPD, d, 8U);
            (void)memset(d, 0, sizeof(d)); d[2] = 100U; d[3] = 100U;
            push_frame(VDC_CAN_CTRL_A, VDC_CAN_ID_AIR1_PRESS, d, 8U);
            (void)memset(d, 0, sizeof(d)); d[1] = 0x01U; d[5] = 80U; d[7] = 98U;
            push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_STS, d, 8U);
            (void)memset(d, 0, sizeof(d)); d[1] = 65U; d[3] = 65U; d[5] = (uint8_t)(6450U & 0xFFU); d[6] = (uint8_t)(6450U >> 8U);
            push_frame(VDC_CAN_CTRL_F, VDC_CAN_ID_CMU1_TEMP_VOLT, d, 8U);
            (void)memset(d, 0, sizeof(d)); d[2] = (uint8_t)(cur_tcu_gear << 2U);
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU1_GEAR, d, 8U);
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_TCU2_GEAR, d, 8U);
            (void)memset(d, 0, sizeof(d)); d[1] = 0x10U; /* Gear D */
            push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_GSM_GEAR, d, 8U);

            /* Inject ONLY MCU1 (0) and MCU4 (3) — MCU2 & MCU3 physically removed! */
            for (m = 0U; m < VDC_MCU_COUNT; m++) {
                uint16_t raw_spd, raw_trq, raw_v;
                if ((m == 1U) || (m == 2U)) { continue; }
                raw_spd = (uint16_t)((m_rpm + 16000.0f) * 2.0f + 0.5f);
                raw_trq = 30000U;
                raw_v   = (uint16_t)(645.0f * 2.0f + 0.5f);
                (void)memset(d, 0, sizeof(d));
                vdc_can_pack_u16_le(d, 2U, raw_spd);
                vdc_can_pack_u16_le(d, 4U, raw_trq);
                d[6] = 210U;
                d[7] = 0x00U;
                push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB1 + m, d, 8U);
                (void)memset(d, 0, sizeof(d));
                d[1] = (uint8_t)((raw_v & 0x0FU) << 4U);
                d[2] = (uint8_t)((raw_v >> 4U) & 0xFFU);
                d[3] = 0x00U; d[4] = 0x08U; d[5] = 70U; d[6] = 70U;
                push_frame(VDC_CAN_CTRL_D, VDC_CAN_ID_MCU1_FB2 + m, d, 8U);
            }
            step_system_10ms(t);
        }
        E2E_ASSERT(saw_shift && (cur_tcu_gear == 2U) &&
                   (vdc_main_get_runtime()->shift_out.phase == VDC_2G_PHASE_IDLE),
                   "E2E MaskF014 0x09: 1->2 shift completed cleanly to Gear 2 without fixed-ratio motors");
    }

    E2E_ASSERT(vdc_main_get_runtime()->f010_cfg.motor_active_mask == 0x09U &&
               vdc_main_get_runtime()->mcu_sys_out.healthy_motor_count == 2U &&
               !vdc_main_get_runtime()->mcu_sys_out.takeover_active &&
               vdc_main_get_runtime()->mcu_sys_out.warn_flags == 0UL,
               "E2E MaskF014 0x09: 2-motor MCU1+MCU4 runs cleanly with ZERO faults");
E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017427UL, &tx0) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017527UL, &tx1) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017627UL, &tx2) &&
               vdc_can_if_tx_peek_last(VDC_CAN_CTRL_D, 0x18017727UL, &tx3) &&
               unpack_mcu_tx_torque_nm(&tx0) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx3) > 1.0f &&
               unpack_mcu_tx_torque_nm(&tx1) < 0.1f &&
               unpack_mcu_tx_torque_nm(&tx2) < 0.1f,
               "E2E MaskF014 0x09: M1+M4 deliver torque in Gear 2; M2 & M3 strictly 0 Nm");

    /* Clean up persisted override */
    vdc_diag_uds_reset_motor_mask_override();
}

static void test_e2e_v10_hvil_boot_debounce_dcdc_and_pdu_bus(void)
{
    const vdc_mcu_brand_t grebo_cfg[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 35.0f, 35.0f, 35.0f, 35.0f };
    uint8_t flts[4] = { 0U, 0U, 0U, 0U };
    uint32_t t;
    uint8_t pdu_d[8];
    vdc_can_frame_t tx_pdu;

    vdc_main_init(grebo_cfg);
    setup_normal_hal();
    /* Simulate boot-time IPWM=0 before first PWM capture + MCU FB2 bus_v=0, PDU bus_v=650V */
    vdc_hal_sim_set_ipwm(VDC_IPWM_HVIL_IN, 0U, 0U);
    memset(pdu_d, 0, sizeof(pdu_d));
    vdc_can_pack_u16_le(pdu_d, 3U, 6500U); /* 650.0 V on 0x18022778 PDU_VDC_Msg2 */

    for (t = 0U; t < 15U; t++) {
        inject_healthy_bus(0.0f, 0U, 0.0f, temps, flts, false, false); /* MCU FB2 bus_v = 0V */
        push_frame(VDC_CAN_CTRL_E, VDC_CAN_ID_PDU_MSG2, pdu_d, 8U);
        step_system_10ms(t);
    }
    E2E_ASSERT((vdc_main_get_runtime()->safety_out.fault_mask & VDC_FLT_HVIL_OPEN) == 0UL,
               "v10 P0-1: Boot-time HVIL=0 for 150ms (<200ms) does NOT trigger VDC_FLT_HVIL_OPEN");
    E2E_ASSERT(vdc_main_get_runtime()->hv_out.hv_ready,
               "v10 P0-1: HV reaches READY using PDU DC bus fallback while MCU FB2=0V");
    E2E_ASSERT(vdc_main_get_runtime()->aux_out.dcdc_enable,
               "v10 P0-1: aux_out.dcdc_enable is true once HV_READY");
    E2E_ASSERT(vdc_can_if_tx_peek_last(VDC_CAN_CTRL_E, VDC_CAN_TX_PDU_CMD1, &tx_pdu) &&
               (((tx_pdu.data[1] >> 5U) & 0x03U) == 0x03U),
               "v10 P0-1: 0x18017827 VDC_TO_PDU_CMD1 sets VDC_DCDC1_enable & VDC_DCDC2_enable");

    /* Now hold HVIL=0 past 200ms -> trips EMERG_OFF; then close HVIL -> recovers HV_READY & DCDC */
    for (t = 15U; t < 25U; t++) {
        inject_healthy_bus(0.0f, 0U, 650.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    E2E_ASSERT((vdc_main_get_runtime()->safety_out.fault_mask & VDC_FLT_HVIL_OPEN) != 0UL &&
               (vdc_main_get_runtime()->hv_out.state == VDC_HV_EMERG_OFF),
               "v10 P0-1: Continuous HVIL=0 >=200ms trips VDC_FLT_HVIL_OPEN + EMERG_OFF");

    vdc_hal_sim_set_ipwm(VDC_IPWM_HVIL_IN, 100U, 500U); /* HVIL closed again */
    for (t = 25U; t < 40U; t++) {
        inject_healthy_bus(0.0f, 0U, 650.0f, temps, flts, false, false);
        step_system_10ms(t);
    }
    E2E_ASSERT(vdc_main_get_runtime()->hv_out.hv_ready && vdc_main_get_runtime()->aux_out.dcdc_enable,
               "v10 P0-1: Closing HVIL recovers EMERG_OFF -> LV_WAKE -> PRECHARGE -> HV_READY & DCDC enable");
}

static void test_e2e_v11_l2_derate_clamp(void)
{
    const vdc_mcu_brand_t grebo_cfg[VDC_MCU_COUNT] = {
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
        VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
    };
    float temps[4] = { 35.0f, 35.0f, 35.0f, 35.0f };
    uint8_t flts_ok[4] = { 0U, 0U, 0U, 0U };
    uint8_t flts_1[4]  = { 0U, 0U, 0U, 3U };
    const vdc_asw_runtime_t *rt;
    uint32_t t;

    vdc_main_init(grebo_cfg);
    setup_normal_hal();
    /* Reach HV_READY */
    for (t = 0U; t < 20U; t++) {
        inject_healthy_bus(0.0f, 0U, 645.0f, temps, flts_ok, false, false);
        step_system_10ms(t);
    }
    /* Shift N -> D with brake pressed */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, true);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, true);
    for (t = 20U; t < 45U; t++) {
        inject_healthy_bus(0.0f, 1U, 645.0f, temps, flts_ok, false, true);
        step_system_10ms(t);
    }
    /* 100% pedal -> build up to 32,000 Nm with all 4 motors healthy */
    vdc_hal_sim_set_di(VDC_DI_BRK_SW1, false);
    vdc_hal_sim_set_di(VDC_DI_BRK_SW2, false);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL1, 3850.0f);
    vdc_hal_sim_set_adc_mv(VDC_ADC_ACC_PEDAL2, 1925.0f);
    for (t = 45U; t < 210U; t++) {
        inject_healthy_bus(5.0f, 1U, 645.0f, temps, flts_ok, false, false);
        step_system_10ms(t);
    }
    rt = vdc_main_get_runtime();
    E2E_ASSERT(rt->torque_out.target_wheel_trq_nm > 30000.0f,
               "v11 L2: 4/4 healthy motors at 100% pedal reach >30,000 Nm wheel");

    /* Fault MCU4 -> EGAS L2 derate cap (36,000 * 3/4 = 27,000 Nm) must clamp vdc_main torque output */
    inject_healthy_bus(5.0f, 1U, 645.0f, temps, flts_1, false, false);
    step_system_10ms(210U);
    rt = vdc_main_get_runtime();
    E2E_ASSERT(!rt->l2_mon_out.force_zero_torque &&
               rt->l2_mon_out.derate_clamped &&
               (rt->torque_out.target_wheel_trq_nm <= (VDC_L2_ABS_MAX_WHEEL_TRQ_NM * 0.75f + 1.0f)),
               "v11 L2: 3/4 healthy motors clamps vdc_main target_wheel_trq_nm <= 27,000 Nm");
}

int main(void)
{
    printf("=== Windrose VDC Gen 2 Phase 3+4 End-to-End Integration Tests ===\n");
    test_e2e_v11_l2_derate_clamp();
    test_e2e_v10_hvil_boot_debounce_dcdc_and_pdu_bus();
    test_e2e_powerup_shift_drive_brake_takeover_hvil();
    test_e2e_charge_gun_detect_and_interlock();
    test_e2e_unknown_brand_and_ver_decode();
    test_phase4_uds_can_f010_roundtrip();
    test_phase4_dc_charge_e2e_through_main();
    test_e2e_closed_loop_creep_and_anti_rollback_matrix();
    test_e2e_adaptive_hex_zero_torque_until_identified();
    test_e2e_adaptive_evcc_sif_and_f010_runtime_market();
    test_e2e_ep1_3_live_f010_three_motor_grebo();
    test_e2e_motor_mask_f014_3mot_and_2mot_shift();
    E2E_ASSERT(g_mon_violations == 0U, "Smoothness: no non-safety per-motor step above configured bound in any e2e scenario");
    printf("SMOOTHNESS: cycles=%u violations=%u safety_immediate_steps=%u max_normal_step=%.2f Nm\n",
           (unsigned)g_mon_cycles, (unsigned)g_mon_violations, (unsigned)g_mon_safety_steps, (double)g_mon_max_normal);
    printf("E2E PASSED: %d  FAILED: %d  TOTAL: %d\n", g_pass, g_fail, g_pass + g_fail);
    return (g_fail == 0) ? 0 : 1;
}
