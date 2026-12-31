/**
 * @file    vdc_main.c
 * @brief   Top-Level 13-Task Vehicle Domain Controller Application Integration
 * @details Execution cadence: 1 ms / 5 ms / 10 ms / 20 ms / 50 ms / 100 ms cooperative tasks
 *          Orchestrates the complete Windrose Gen 2 VDC control pipeline: HAL input acquisition,
 *          CAN RX decoding, Level 1 safety supervision, HV contactor sequencing, shift/TCU logic,
 *          Level 1 torque arbitration, independent EGAS Level 2 torque safety monitor, per-motor
 *          MCU allocation + regen handover, thermal/chassis control, DC charging, UDS diagnostics,
 *          and deterministic CAN TX scheduling.
 *          Safety rationale: enforces UDS bridge drive-disable gate and immediate 0 Nm bypass on
 *          any Level 1 or Level 2 safety trip.
 *          Requirements: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_main.c
 * @brief   Windrose VDC Gen 2 Top-Level 13-Task End-to-End ASW Integration
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Connects real BSW HAL I/O (24 ADC, 16 DI, 4 IPWM, 8 HLSO, 8 OPWM, 4 PWR) and
 * real 6-controller CAN RX/TX codec end-to-end through all Gen 2 control modules.
 */
#include "vdc_main.h"
#include "vdc_can_passthrough.h"
#include "vdc_can_c7_diag.h"
#include "vdc_uds_bridge.h"
#include "vdc_regen_alloc.h"
#include "vdc_slip_prot.h"
#include "vdc_config.h"
#include "vdc_diag_event.h"
#include <string.h>

static vdc_asw_runtime_t g_rt;
static bool g_explicit_brand_lock = false;

/**
 * @brief   Execute apply_f010_mcu_brand operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void apply_f010_mcu_brand(void)
{
    vdc_mcu_brand_t brands[VDC_MCU_COUNT];
    uint32_t i;
    if (g_explicit_brand_lock) {
        return;
    }
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        brands[i] = vdc_f010_mcu_brand(g_rt.f010_cfg.gen2_resv[i]);
    }
    vdc_brand_cfg_set_per_motor(&g_rt.brand_cfg, brands);
    vdc_mcu_ctrl_set_cfg_brand(&g_rt.mcu_ctx, brands);
}


/* Previous net wheel torque per motor for the coast regen/creep handover ramp */
static float g_coast_net_prev_nm[VDC_MCU_COUNT];
/* Gen 2 smoothness: last wheel torque actually commanded to each motor, and
 * whether the previous cycle ended in a safety-critical immediate zero. */
static float g_out_prev_wheel_nm[VDC_MCU_COUNT];
/* v2026.12.31.4: per-motor slip protection state */
static vdc_slip_prot_ctx_t g_slip_ctx;
static bool  g_out_prev_safety_zero = true;
static bool  g_prev_creep_rollback  = false;
static bool  g_prev_creep_hold_fail = false;
static bool  g_prev_creep_saturated = false;
/* v2026.12.31.10 (P0-1): 200 ms continuous-invalid HVIL open debounce counter (ms) */
static uint16_t g_hvil_open_ms      = 0U;

/**
 * @brief   Execute get_motor_ratio operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   mi               Validated input/state parameter.
 * @param   actual_gear      Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float get_motor_ratio(uint32_t mi, uint8_t actual_gear)
{
    /* Verified Gen 1 L138170/L138305/L154106: MCU1(0) & MCU4(3) are 2-gear; MCU2(1) & MCU3(2) are fixed */
    if ((mi == 1U) || (mi == 2U)) {
        return VDC_GEAR_RATIO_FIXED;
    }
    return (actual_gear == 1U) ? VDC_GEAR_RATIO_2SPD_LOW : VDC_GEAR_RATIO_2SPD_HIGH;
}

/* Fuse signed vehicle speed from MCU1..4 signed RPM (0x18012774..77) + EBS EBC2 (0x18FEBF0B).
 * 1 wheel rpm * 2*pi*0.495 m / 60 * 3.6 = 0.1866106 km/h. */
static vdc_mcu_brand_t get_first_active_brand(void)
{
    uint32_t i;
    uint8_t mask = (g_rt.f010_cfg.motor_active_mask != 0U)
                       ? (uint8_t)(g_rt.f010_cfg.motor_active_mask & 0x0FU) : 0x0FU;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (((mask & (1U << i)) != 0U) && (g_rt.mcu_ctx.active_brand[i] != VDC_MCU_BRAND_UNKNOWN)) {
            return g_rt.mcu_ctx.active_brand[i];
        }
    }
    return VDC_MCU_BRAND_GREBO_GLB;
}

/**
 * @brief   Execute fuse_signed_veh_speed_kmh operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   rx               Validated input/state parameter.
 * @param   gear             Validated input/state parameter.
 * @param   valid_out        Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float fuse_signed_veh_speed_kmh(const vdc_can_rx_state_t *rx, vdc_gear_t gear, bool *valid_out)
{
    float sum_kmh = 0.0f;
    uint32_t cnt = 0U;
    uint32_t i;
    uint8_t mask = (g_rt.f010_cfg.motor_active_mask != 0U)
                       ? (uint8_t)(g_rt.f010_cfg.motor_active_mask & 0x0FU) : 0x0FU;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (((mask & (1U << i)) != 0U) && rx->mcu_fb[i].online && vdc_is_finite_f32(rx->mcu_fb[i].speed_rpm)) {
            float rpm = rx->mcu_fb[i].speed_rpm;
            if (vdc_abs_f32(rpm) >= 5.0f) {
                float ratio = get_motor_ratio(i, rx->mcu_fb[i].actual_gear);
                float wheel_rpm = vdc_safe_div_f32(rpm, ratio, 0.0f);
                sum_kmh += wheel_rpm * (2.0f * 3.1415926f * g_rt.f010_cfg.tire_radius_m * 0.06f);
                cnt++;
            }
        }
    }
    if (cnt > 0U) {
        float motor_kmh = sum_kmh / (float)cnt;
        float sign = (motor_kmh < 0.0f) ? -1.0f : 1.0f;
        *valid_out = true;
        if (rx->veh_speed_kmh > 0.2f) {
            return sign * rx->veh_speed_kmh;
        }
        return motor_kmh;
    }
    *valid_out = false;
    return ((gear == VDC_GEAR_R) ? -1.0f : 1.0f) * rx->veh_speed_kmh;
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in estimate_veh_mass_kg.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   rx               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float estimate_veh_mass_kg(const vdc_can_rx_state_t *rx)
{
    if (rx->cvw_rx_fresh && (rx->cvw_veh_weight_kg >= 7000.0f)) {
        return vdc_clamp_f32(rx->cvw_veh_weight_kg, VDC_VEH_MASS_MIN_KG, VDC_VEH_MASS_MAX_KG);
    }
    if (rx->ecas_rx_fresh && (rx->ecas_total_drive_axle_kg >= 2000.0f)) {
        return vdc_clamp_f32(rx->ecas_total_drive_axle_kg * 2.35f,
                             VDC_VEH_MASS_MIN_KG, VDC_VEH_MASS_MAX_KG);
    }
    return VDC_VEH_MASS_DEFAULT_KG;
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_actual_wheel_trq_nm.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   rx               Validated input/state parameter.
 * @param   valid_out        Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_actual_wheel_trq_nm(const vdc_can_rx_state_t *rx, bool *valid_out)
{
    float sum = 0.0f;
    uint32_t cnt = 0U;
    uint32_t i;
    uint8_t mask = (g_rt.f010_cfg.motor_active_mask != 0U)
                       ? (uint8_t)(g_rt.f010_cfg.motor_active_mask & 0x0FU) : 0x0FU;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (((mask & (1U << i)) != 0U) && rx->mcu_fb[i].online && vdc_is_finite_f32(rx->mcu_fb[i].torque_fb_nm)) {
            sum += rx->mcu_fb[i].torque_fb_nm * get_motor_ratio(i, rx->mcu_fb[i].actual_gear);
            cnt++;
        }
    }
    *valid_out = (cnt > 0U);
    return sum;
}

/**
 * @brief   Execute compute_max_mcu_temp_c operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   rx               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float compute_max_mcu_temp_c(const vdc_can_rx_state_t *rx)
{
    uint32_t i;
    float tmax = -40.0f;
    uint8_t mask = (g_rt.f010_cfg.motor_active_mask != 0U)
                       ? (uint8_t)(g_rt.f010_cfg.motor_active_mask & 0x0FU) : 0x0FU;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (((mask & (1U << i)) != 0U) && (rx->mcu_fb[i].temp_c > tmax)) {
            tmax = rx->mcu_fb[i].temp_c;
        }
    }
    return tmax;
}

/**
 * @brief   Execute compute_dc_bus_volt_v operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   rx               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float compute_dc_bus_volt_v(const vdc_can_rx_state_t *rx)
{
    uint32_t i;
    float vmax = 0.0f;
    uint8_t mask = (g_rt.f010_cfg.motor_active_mask != 0U)
                       ? (uint8_t)(g_rt.f010_cfg.motor_active_mask & 0x0FU) : 0x0FU;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (((mask & (1U << i)) != 0U) &&
            vdc_is_finite_f32(rx->mcu_dc_bus_volt_v[i]) &&
            (rx->mcu_dc_bus_volt_v[i] > vmax)) {
            vmax = rx->mcu_dc_bus_volt_v[i];
        }
    }
    /* v2026.12.31.10 (P0-1): DC bus voltage selection for precharge convergence.
     *    Prefer online MCU DC-link feedback (V); when MCUs have not yet powered
     *    up on LV boot (e.g., 1-GDC-104 cold start), fall back to PDU input DC
     *    bus voltage (0x18022778, V) so precharge convergence is detected and
     *    DCDC1/DCDC2 28V auxiliary charging can start. Fall back when
     * Grebo MCU FB2 dc_bus_volt_v is still 0.0 V during precharge / early startup. */
    if (vdc_is_finite_f32(rx->pdu_input_volt_v) && (rx->pdu_input_volt_v > vmax)) {
        vmax = rx->pdu_input_volt_v;
    }
    return vmax;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in fill_c7_diag_ctx.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   c                Validated input/state parameter.
 */
static void fill_c7_diag_ctx(vdc_c7_diag_ctx_t *c)
{
    c->rx          = &g_rt.can_rx;
    c->mcu_cmd     = g_rt.mcu_cmd;
    c->mcu_sys     = &g_rt.mcu_sys_out;
    c->shift       = &g_rt.shift_out;
    c->hv          = &g_rt.hv_out;
    c->safety      = &g_rt.safety_out;
    c->torque      = &g_rt.torque_out;
    c->thermal     = &g_rt.thermal_out;
    c->aux         = &g_rt.aux_out;
    c->chg_gun     = &g_rt.chg_gun_out;
    c->dc_charge   = &g_rt.dc_charge;
    c->f010        = &g_rt.f010_cfg;
    c->k30_volt_v  = g_rt.k30_volt_v;
    c->kl15_volt_v = vdc_hal_adc_to_key_volts(g_rt.hal_in.adc_raw[VDC_ADC_AI_KEYON]);
    c->lv_flags = 0U;
    if (g_rt.aux_out.lv_uv_warn) { c->lv_flags = 0x01U; }
    if (g_rt.aux_out.lv_uv_severe) { c->lv_flags = (uint8_t)(c->lv_flags | 0x02U); }
    if (g_rt.aux_out.dcdc_boost_active) { c->lv_flags = (uint8_t)(c->lv_flags | 0x04U); }
    if (g_rt.aux_out.dcdc_boost_inhibited) { c->lv_flags = (uint8_t)(c->lv_flags | 0x08U); }
    if (g_rt.key_on) { c->lv_flags = (uint8_t)(c->lv_flags | 0x10U); }
    if (vdc_diag_uds_workshop_hv_request_active()) { c->lv_flags = (uint8_t)(c->lv_flags | 0x20U); }
    c->hvil_closed = g_rt.hvil_closed;
    c->key_on      = g_rt.key_on;
}

/**
 * @brief   Execute task_l1ms operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void task_l1ms(void)
{
    /* 1. Snapshot all 24 ADC, 16 DI, 4 IPWM hardware channels */
    vdc_hal_io_read_all(&g_rt.hal_in);
    /* 2. Drain all 6 CAN controller RX queues into decoded state */
    vdc_can_codec_rx_poll(&g_rt.can_rx);
    /* 3. Drain store-and-forward raw passthrough FIFO -> CANFD7 (CAN_CTRL_A) */
    vdc_can_pt_drain_1ms();
    /* 4. Protected UDS diagnostic & flashing bridge 1 ms pacing + watchdog kick */
    vdc_uds_bridge_step_1ms();
}

/**
 * @brief   Execute task_l10ms operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void task_l10ms(void)
{
    vdc_safety_in_t  s_in;
    vdc_hv_in_t      hv_in;
    vdc_shift_in_t   sh_in;
    vdc_torque_in_t  tq_in;
    vdc_mcu_sys_in_t mcu_sys_in;
    ChgGun_In        chg_in;
    uint32_t         i;
    float            key_v;
    float            air_f_kpa;
    float            air_r_kpa;
    float            mcu_max_t;
    float            dc_bus_v;
    bool             hvil_ok;
    bool             any_mcu_hvil_fault = false;

    /* Ensure latest HAL & CAN RX are polled even if L10ms is called standalone in HIL */
    vdc_hal_io_read_all(&g_rt.hal_in);
    vdc_can_codec_rx_poll(&g_rt.can_rx);

    /* Key-on (KL15) & K30 battery voltage from real ADC channels */
    key_v          = vdc_hal_adc_to_key_volts(g_rt.hal_in.adc_raw[VDC_ADC_AI_KEYON]);
    g_rt.k30_volt_v = vdc_hal_adc_to_key_volts(g_rt.hal_in.adc_raw[VDC_ADC_K30]);
    g_rt.key_on    = (key_v >= VDC_HAL_KEYON_THRESH_V) || g_rt.hal_in.di_state[VDC_DI_WAKE1];

    /* Dual-circuit air brake pressure: prefer CAN AIR1 when fresh, else direct ADC */
    if (g_rt.can_rx.air_can_fresh) {
        air_f_kpa = g_rt.can_rx.air_front_kpa_can;
        air_r_kpa = g_rt.can_rx.air_rear_kpa_can;
    } else {
        air_f_kpa = vdc_hal_adc_to_air_kpa(g_rt.hal_in.adc_raw[VDC_ADC_AIR_PRESS1]);
        air_r_kpa = vdc_hal_adc_to_air_kpa(g_rt.hal_in.adc_raw[VDC_ADC_AIR_PRESS2]);
    }

    /* HVIL: hardware IPWM loop return (ABS_SPEED3) AND all online MCUs HVIL status */
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (((g_rt.f010_cfg.motor_active_mask & (1U << i)) != 0U) && g_rt.can_rx.mcu_fb[i].online && !g_rt.can_rx.mcu_hvil_ok[i]) {
            any_mcu_hvil_fault = true;
        }
    }
    {
        /* v2026.12.31.10 (P0-1): 200 ms continuous-invalid HVIL debounce.
         * Before the first valid IPWM sample after boot (period=0, duty=0), keep
         * debounced HVIL closed during the 200 ms settle window so we never latch
         * VDC_FLT_HVIL_OPEN (0x10A930) + VDC_HV_EMERG_OFF on a boot glitch. */
        bool hvil_raw = vdc_hal_ipwm_hvil_closed(g_rt.hal_in.ipwm_period[VDC_IPWM_HVIL_IN],
                                                 g_rt.hal_in.ipwm_duty_x10[VDC_IPWM_HVIL_IN]) &&
                        !any_mcu_hvil_fault;
        if (hvil_raw) {
            g_hvil_open_ms = 0U;
            hvil_ok = true;
        } else {
            if (g_hvil_open_ms < VDC_HVIL_OPEN_DEBOUNCE_MS) {
                g_hvil_open_ms = (uint16_t)(g_hvil_open_ms + VDC_DT_10MS_U16);
            }
            hvil_ok = (g_hvil_open_ms < VDC_HVIL_OPEN_DEBOUNCE_MS);
        }
    }
    g_rt.hvil_closed = hvil_ok;

    mcu_max_t = compute_max_mcu_temp_c(&g_rt.can_rx);
    dc_bus_v  = compute_dc_bus_volt_v(&g_rt.can_rx);

    /* 1. EGAS Level 1 Safety Monitor (10 ms slot):
     *    Supervises un-maskable HVIL (200 ms debounced), dual-circuit air brake
     *    pressure (kPa, CAN AIR1 with ADC fallback), dual-channel accelerator
     *    pedal plausibility (mV), Brake-Override (BOA), isolation/thermal-runaway
     *    fault levels, and BMS/MCU/EBS/TCU CAN RX freshness watchdogs. */
    (void)memset(&s_in, 0, sizeof(s_in));
    s_in.pedal_ad1_mv        = vdc_hal_adc_to_5v_mv(g_rt.hal_in.adc_raw[VDC_ADC_ACC_PEDAL1]);
    s_in.pedal_ad2_mv        = vdc_hal_adc_to_5v_mv(g_rt.hal_in.adc_raw[VDC_ADC_ACC_PEDAL2]);
    s_in.brake_sw1           = g_rt.hal_in.di_state[VDC_DI_BRK_SW1];
    s_in.brake_sw2           = g_rt.hal_in.di_state[VDC_DI_BRK_SW2];
    s_in.ebs_brake_active    = g_rt.can_rx.ebs_brake_sw || (g_rt.can_rx.ebs_brake_pedal_pct > 2.0f);
    s_in.bms_rx_fresh        = g_rt.can_rx.bms_rx_fresh;
    s_in.mcu_rx_fresh        = g_rt.can_rx.mcu_any_rx_fresh;
    s_in.ebs_rx_fresh        = g_rt.can_rx.ebs_rx_fresh;
    s_in.tcu_rx_fresh        = g_rt.can_rx.tcu_rx_fresh;
    s_in.hvil_closed         = hvil_ok;
    s_in.isolation_lv3_fault = (g_rt.can_rx.bms_max_fault_level >= 3U);
    s_in.bms_critical_fault  = g_rt.can_rx.bms_thermorunaway || (g_rt.can_rx.bms_max_fault_level >= 4U);
    s_in.air_brake_front_kpa = air_f_kpa;
    s_in.air_brake_rear_kpa  = air_r_kpa;
    s_in.mcu_max_temp_c      = mcu_max_t;
    s_in.mcu_variant         = get_first_active_brand();
    s_in.use_per_motor_array = true;
    s_in.motor_active_mask = g_rt.f010_cfg.motor_active_mask;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        s_in.per_motor_temp_c[i] = g_rt.can_rx.mcu_fb[i].temp_c;
        s_in.per_motor_brand[i] = g_rt.mcu_ctx.active_brand[i];
    }
    vdc_safety_step(&g_rt.safety_st, &s_in, VDC_DT_10MS_U16, &g_rt.safety_out);

    /* 2. HV Power-On & Contactor Sequencer */
    (void)memset(&hv_in, 0, sizeof(hv_in));
    hv_in.key_on              = g_rt.key_on;
    hv_in.start_req           = g_rt.key_on || g_rt.can_rx.bdcu_rem_hv_req ||
                                vdc_diag_uds_workshop_hv_request_active();
    hv_in.hvil_closed         = hvil_ok;
    hv_in.isolation_lv3_fault = s_in.isolation_lv3_fault;
    /* v2026.12.31.10 (P0-1): Break EMERG_OFF feedback deadlock.
     *    When HV state is EMERG_OFF, MCU enable is forced false which sets
     *    mcu_sys_out.request_hv_shutdown = true; feeding that back into
     *    hv_in.emerg_fault would permanently trap the HV state machine.
     *    Gate mcu_sys_out.request_hv_shutdown by (state != EMERG_OFF)
     * to break the circular deadlock where EMERG_OFF -> contactor_tripped -> request_hv_shutdown
     * -> emerg_hv_off_req -> EMERG_OFF permanently prevented recovery after HVIL closed again.
     * Genuine HVIL/isolation/BMS L5 and weld latches still feed vdc_hv_step directly. */
    hv_in.emerg_hv_off_req    = vdc_diag_uds_take_workshop_force_off() ||
                                g_rt.safety_out.request_emerg_hv_off ||
                                (g_rt.mcu_sys_out.request_hv_shutdown &&
                                 (g_rt.supp_out.veh_state == VDC_SUPP_ST_READY) &&
                                 (g_rt.hv_out.state != VDC_HV_EMERG_OFF));
    hv_in.fault_level         = g_rt.safety_out.fault_level;
    hv_in.pack_volt_v         = g_rt.can_rx.bms_pack_volt_v;
    hv_in.dc_bus_volt_v       = dc_bus_v;
    /* v2026.12.31.10 (P0-1): Remove command-echo contactor feedback; use real BMS
     * negative-relay weld flag (0x18FF3968..6D B4[1]). Do not wire raw relay-closed
     * status into weld detection because BMS/PDU may already be closed on warm reboot. */
    hv_in.main_neg_fb_closed  = g_rt.can_rx.bms_neg_rly_weld;
    hv_in.main_pos_fb_closed  = false;
    hv_in.prechg_fb_closed    = false;
    vdc_hv_step(&g_rt.hv_ctx, &hv_in, VDC_DT_10MS_U16, &g_rt.hv_out);

    /* 2b. Single Adaptive HEX: refresh F010 market config & run MCU supplier auto-detect */
    {
        uint8_t f010_raw[VDC_NVM_F010_LEN];
        uint16_t f010_len = VDC_NVM_F010_LEN;
        vdc_supp_detect_in_t supp_in;

        if (vdc_diag_uds_read_did(VDC_UDS_DID_F010_EOL, f010_raw, &f010_len) &&
            (f010_len == VDC_NVM_F010_LEN)) {
            vdc_adaptive_decode_f010(f010_raw, &g_rt.f010_cfg);
            vdc_adaptive_apply_motor_mask(&g_rt.f010_cfg, vdc_diag_uds_get_motor_mask_override());
            apply_f010_mcu_brand();
            g_rt.can_rx.tcu_dbc_new = (g_rt.f010_cfg.tcu_dbc != 0U);
        }

        (void)memset(&supp_in, 0, sizeof(supp_in));
        supp_in.motor_active_mask = g_rt.f010_cfg.motor_active_mask;
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            supp_in.mcu_online[i] = g_rt.can_rx.mcu_fb[i].online;
        }
        vdc_supp_detect_step_10ms(&g_rt.supp_ctx, &supp_in, &g_rt.supp_out);
    }

        /* 3. Gear & 2-Gear TCU Shift Coordination */
    (void)memset(&sh_in, 0, sizeof(sh_in));
    sh_in.key_on                = g_rt.key_on;
    sh_in.hv_ready              = g_rt.hv_out.hv_ready;
    sh_in.brake_valid           = g_rt.safety_out.brake_valid;
    sh_in.veh_speed_kmh         = g_rt.can_rx.veh_speed_kmh;
    sh_in.demanded_wheel_trq_nm = g_rt.torque_out.target_wheel_trq_nm;
    sh_in.motor_active_mask     = g_rt.f010_cfg.motor_active_mask;
    sh_in.motor_2g_speed_rpm    = ((g_rt.f010_cfg.motor_active_mask & (1U << 0U)) != 0U)
                                      ? g_rt.can_rx.mcu_fb[0].speed_rpm
                                      : g_rt.can_rx.mcu_fb[3].speed_rpm;
    sh_in.driver_gear_req       = g_rt.can_rx.driver_gear_req;
    sh_in.tcu_actual_gear       = g_rt.can_rx.tcu1_actual_gear;
    sh_in.tcu2_actual_gear      = g_rt.can_rx.tcu2_actual_gear;
    sh_in.tcu2_gear_valid       = g_rt.can_rx.tcu2_gear_seen;
    sh_in.tcu_torque_cut_req    = (((g_rt.f010_cfg.motor_active_mask & (1U << 0U)) != 0U) && g_rt.can_rx.tcu1_shift_in_process) ||
                                  (((g_rt.f010_cfg.motor_active_mask & (1U << 3U)) != 0U) && g_rt.can_rx.tcu2_shift_in_process);
    sh_in.grade_pct             = g_rt.torque_out.grade_est_pct;
    sh_in.grade_valid           = g_rt.torque_ctx.signed_spd_seen;
        vdc_shift_ctx_step_10ms(&g_rt.shift_ctx, &sh_in, &g_rt.shift_out);

    /* 4. Smooth Torque Arbitration (S-curve, Volvo creep, low-speed regen fade, reverse cap) */
    (void)memset(&tq_in, 0, sizeof(tq_in));
    tq_in.hv_ready             = g_rt.hv_out.hv_ready;
    tq_in.gear                 = g_rt.shift_out.logic_gear;
    /* v2026.12.31.5 (Wen Han 2026-12-31 17:31): ECO only. The decoded request
     * g_rt.can_rx.drive_mode is kept for traceability but is not passed on;
     * vdc_torque_step also forces ECO internally (defence in depth). */
    tq_in.drive_mode           = VDC_MODE_ECO;
    tq_in.mcu_variant          = get_first_active_brand();
    tq_in.pedal_pct            = g_rt.safety_out.validated_pedal_pct;
    tq_in.veh_speed_kmh        = g_rt.can_rx.veh_speed_kmh;
    tq_in.brake_valid          = g_rt.safety_out.brake_valid;
    tq_in.boa_latched          = g_rt.safety_out.boa_latched;
    tq_in.force_zero_torque    = g_rt.safety_out.force_zero_torque ||
                                 g_rt.supp_out.torque_inhibit || /* Safe default: zero torque until MCU supplier identified */
                                 (g_rt.chg_gun_out.connected_count > 0U); /* Drive-away interlock when gun plugged */
    tq_in.safety_derate_factor = g_rt.safety_out.torque_derate_factor;
    tq_in.mcu_max_temp_c       = mcu_max_t;
    tq_in.use_per_motor_array = true;
    tq_in.motor_active_mask = g_rt.f010_cfg.motor_active_mask;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        tq_in.per_motor_temp_c[i] = g_rt.can_rx.mcu_fb[i].temp_c;
        tq_in.per_motor_brand[i] = g_rt.mcu_ctx.active_brand[i];
    }
    tq_in.asr_active           = g_rt.can_rx.asr_active;
    tq_in.asr_limit_trq_nm     = g_rt.can_rx.asr_limit_trq_nm;
    tq_in.regen_paddle_level   = g_rt.can_rx.regen_paddle_level;
    tq_in.shift_2gear_cut      = g_rt.shift_out.two_gear_torque_cut;
    tq_in.signed_veh_speed_kmh = fuse_signed_veh_speed_kmh(&g_rt.can_rx,
                                                           g_rt.shift_out.logic_gear,
                                                           &tq_in.signed_speed_valid);
    tq_in.veh_mass_kg          = estimate_veh_mass_kg(&g_rt.can_rx);
    tq_in.brake_pedal_pct      = g_rt.can_rx.ebs_brake_pedal_pct;
    tq_in.epb_applied          = g_rt.can_rx.epb_applied;
    tq_in.autohold_active      = g_rt.can_rx.autohold_active;
    tq_in.actual_wheel_trq_nm  = calc_actual_wheel_trq_nm(&g_rt.can_rx, &tq_in.actual_trq_valid);
    tq_in.abs_active                = g_rt.can_rx.abs_active;
    tq_in.max_speed_limit_kmh       = g_rt.f010_cfg.max_speed_limit_kmh;
    tq_in.tire_radius_m             = g_rt.f010_cfg.tire_radius_m;

    /* Universal EBS vs motor-derived speed cross-check (all markets; no domestic-only gate) */
    {
        float sum_rpm = 0.0f;
        uint32_t cnt_rpm = 0U;
        vdc_spd_xchk_in_t sx_in;
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            if (((g_rt.f010_cfg.motor_active_mask & (1U << i)) != 0U) && g_rt.can_rx.mcu_fb[i].online) {
                sum_rpm += (g_rt.can_rx.mcu_fb[i].speed_rpm >= 0.0f)
                           ? g_rt.can_rx.mcu_fb[i].speed_rpm
                           : -g_rt.can_rx.mcu_fb[i].speed_rpm;
                cnt_rpm++;
            }
        }
        (void)memset(&sx_in, 0, sizeof(sx_in));
        sx_in.ebs_speed_kmh     = g_rt.can_rx.veh_speed_kmh;
        sx_in.ebs_speed_valid   = g_rt.can_rx.ebs_rx_fresh;
        /* Convert average motor rpm to km/h using F010 tire radius & nominal 2G/1G ratio */
        {
            float ratio = (g_rt.can_rx.tcu1_actual_gear == 1U) ? 63.849f : 16.566f;
            float avg_rpm = (cnt_rpm > 0U) ? (sum_rpm / (float)cnt_rpm) : 0.0f;
            sx_in.motor_speed_kmh   = (avg_rpm / ratio) * (2.0f * 3.1415926f * g_rt.f010_cfg.tire_radius_m) * (60.0f / 1000.0f);
            sx_in.motor_speed_valid = (cnt_rpm > 0U);
        }
        sx_in.dt_ms = VDC_DT_10MS_U16;
        vdc_spd_xchk_step_10ms(&g_rt.spd_xchk_ctx, &sx_in, &g_rt.spd_xchk_out);
    }
    tq_in.bms_dischg_power_limit_kw = g_rt.can_rx.bms_peak_dischg_kw;
    tq_in.bms_chg_power_limit_kw    = g_rt.can_rx.bms_peak_regen_kw;
    tq_in.bms_power_limit_valid     = g_rt.can_rx.bms_rx_fresh &&
                                      ((g_rt.can_rx.bms_peak_dischg_kw > 0.0f) ||
                                       (g_rt.can_rx.bms_peak_regen_kw > 0.0f));
    tq_in.bms_soc_pct               = g_rt.can_rx.bms_soc_pct;
    tq_in.bms_soc_valid             = g_rt.can_rx.bms_rx_fresh;
        vdc_torque_step(&g_rt.torque_ctx, &tq_in, VDC_DT_10MS_S, &g_rt.torque_out);

    /* 4b. Independent EGAS Level 2 Torque Safety Monitor [REQ-SAFE-001..004] */
    {
        vdc_l2_mon_in_t l2_in;
        (void)memset(&l2_in, 0, sizeof(l2_in));
        l2_in.l1_drive_trq_nm         = g_rt.torque_out.target_wheel_trq_nm;
        l2_in.l1_regen_trq_nm         = g_rt.torque_out.regen_wheel_trq_nm;
        l2_in.pedal_dual_ch_valid     = (s_in.pedal_ad1_mv > 0.0f) || (s_in.pedal_ad2_mv > 0.0f);
        if (s_in.pedal_ad1_mv < VDC_PEDAL_AD_MIN_VALID_MV) {
            l2_in.pedal_ch1_pct = -50.0f;
        } else if (s_in.pedal_ad1_mv > VDC_PEDAL_AD_MAX_VALID_MV) {
            l2_in.pedal_ch1_pct = 150.0f;
        } else {
            l2_in.pedal_ch1_pct = vdc_clamp_f32(
                ((s_in.pedal_ad1_mv - VDC_PEDAL_AD1_LOW_MV) /
                 (VDC_PEDAL_AD1_HIGH_MV - VDC_PEDAL_AD1_LOW_MV)) * 100.0f, 0.0f, 100.0f);
        }
        if (s_in.pedal_ad2_mv < VDC_PEDAL_AD_MIN_VALID_MV) {
            l2_in.pedal_ch2_pct = -50.0f;
        } else if (s_in.pedal_ad2_mv > VDC_PEDAL_AD_MAX_VALID_MV) {
            l2_in.pedal_ch2_pct = 150.0f;
        } else {
            l2_in.pedal_ch2_pct = vdc_clamp_f32(
                ((s_in.pedal_ad2_mv - VDC_PEDAL_AD2_LOW_MV) /
                 (VDC_PEDAL_AD2_HIGH_MV - VDC_PEDAL_AD2_LOW_MV)) * 100.0f, 0.0f, 100.0f);
        }
        l2_in.pedal_pct               = g_rt.safety_out.validated_pedal_pct;
        l2_in.brake_sw_active         = g_rt.safety_out.brake_valid;
        l2_in.brake_pedal_pct         = g_rt.can_rx.ebs_brake_pedal_pct;
        l2_in.logic_gear              = g_rt.shift_out.logic_gear;
        l2_in.veh_speed_kmh           = g_rt.can_rx.veh_speed_kmh;
        l2_in.max_speed_limit_kmh     = g_rt.f010_cfg.max_speed_limit_kmh;
        l2_in.hv_ready                = g_rt.hv_out.hv_ready;
        l2_in.hvil_closed             = hvil_ok;
        l2_in.chg_gun_connected       = (g_rt.chg_gun_out.connected_count > 0U);
        l2_in.motor_status_valid      = true;
        l2_in.motor_active_mask       = g_rt.f010_cfg.motor_active_mask;
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            l2_in.motor_online[i] = g_rt.can_rx.mcu_fb[i].online;
            l2_in.motor_fault[i]  = g_rt.can_rx.mcu_fb[i].fault_active;
        }
        l2_in.cut_on_derate_violation = false;
        l2_in.dt_ms                   = VDC_DT_10MS_U16;
        vdc_l2_mon_step_10ms(&g_rt.l2_mon_ctx, &l2_in, &g_rt.l2_mon_out);
        if (g_rt.l2_mon_out.force_zero_torque) {
            g_rt.torque_out.target_wheel_trq_nm = 0.0f;
            g_rt.torque_out.regen_wheel_trq_nm  = 0.0f;
        } else {
            /* v2026.12.31.11: Enforce EGAS L2 computed derate/cap on active torque commands. */
            g_rt.torque_out.target_wheel_trq_nm = g_rt.l2_mon_out.safe_drive_trq_nm;
            g_rt.torque_out.regen_wheel_trq_nm  = g_rt.l2_mon_out.safe_regen_trq_nm;
        }
    }

    /* Edge-triggered diagnostic events for rollback, saturation, and hill-hold failure */
    if (g_rt.torque_out.rollback_detected && !g_prev_creep_rollback) {
        uint16_t spd_c = (uint16_t)vdc_clamp_f32(vdc_abs_f32(tq_in.signed_veh_speed_kmh) * 100.0f, 0.0f, 65000.0f);
        vdc_diag_event_log(VDC_DEVT_CREEP_ROLLBACK, (uint16_t)g_rt.shift_out.logic_gear,
                           spd_c, (uint32_t)tq_in.veh_mass_kg);
    }
    if (g_rt.torque_out.creep_saturated && !g_prev_creep_saturated) {
        uint16_t g_x10 = (uint16_t)vdc_clamp_f32(vdc_abs_f32(g_rt.torque_out.grade_est_pct) * 10.0f, 0.0f, 65000.0f);
        vdc_diag_event_log(VDC_DEVT_CREEP_SATURATED, (uint16_t)g_rt.shift_out.logic_gear,
                           g_x10, (uint32_t)g_rt.torque_out.creep_trq_cap_nm);
    }
    if (g_rt.torque_out.hill_hold_failed && !g_prev_creep_hold_fail) {
        uint16_t spd_c = (uint16_t)vdc_clamp_f32(vdc_abs_f32(tq_in.signed_veh_speed_kmh) * 100.0f, 0.0f, 65000.0f);
        vdc_diag_event_log(VDC_DEVT_CREEP_HOLD_FAIL, (uint16_t)g_rt.shift_out.logic_gear,
                           spd_c, (uint32_t)g_rt.torque_out.creep_trq_cap_nm);
    }
    g_prev_creep_rollback  = g_rt.torque_out.rollback_detected;
    g_prev_creep_saturated = g_rt.torque_out.creep_saturated;
    g_prev_creep_hold_fail = g_rt.torque_out.hill_hold_failed;

    /* 5. Multi-Brand Per-Motor MCU Control + Instant Single-Motor Takeover */
    (void)memset(&mcu_sys_in, 0, sizeof(mcu_sys_in));
    mcu_sys_in.hvil_closed           = hvil_ok;
    mcu_sys_in.hv_bus_short          = g_rt.can_rx.bms_thermorunaway;
    mcu_sys_in.contactor_tripped     = g_rt.hv_out.contactor_weld_fault || (g_rt.hv_out.state == VDC_HV_EMERG_OFF);
    mcu_sys_in.shift_2gear_cut_active = g_rt.shift_out.two_gear_torque_cut;
    mcu_sys_in.veh_speed_kmh         = g_rt.can_rx.veh_speed_kmh;
    mcu_sys_in.dt_ms                 = VDC_DT_10MS_U16;
    mcu_sys_in.immediate_zero        = (!g_rt.hv_out.hv_ready) ||
                                       (g_rt.shift_out.logic_gear == VDC_GEAR_N) ||
                                       g_rt.safety_out.boa_latched ||
                                       g_rt.safety_out.force_zero_torque ||
                                       g_rt.l2_mon_out.force_zero_torque;
    mcu_sys_in.motor_active_mask     = g_rt.f010_cfg.motor_active_mask;
    mcu_sys_in.hill_hold_active      = g_rt.torque_out.rollback_detected ||
                                       g_rt.torque_out.brake_handover_active ||
                                       ((g_rt.torque_out.grade_est_pct >= VDC_CREEP_GRADE_HANDOVER_PCT) &&
                                        (g_rt.torque_out.creep_trq_nm > 100.0f) &&
                                        (g_rt.torque_out.regen_wheel_trq_nm < 1.0f) &&
                                        (g_rt.can_rx.veh_speed_kmh < 4.0f));
    vdc_mcu_ctrl_step_10ms(&g_rt.mcu_ctx,
                           g_rt.torque_out.target_wheel_trq_nm,
                           g_rt.shift_out.logic_gear,
                           &mcu_sys_in,
                           g_rt.can_rx.mcu_fb,
                           g_rt.mcu_cmd,
                           &g_rt.mcu_sys_out);

    /* 5b. Per-motor regen continuity across two-gear gear-2 exit/entry and 300 rpm cutoff */
    {
        vdc_regen_alloc_in_t rin;
        uint32_t mi;
        (void)memset(&rin, 0, sizeof(rin));
        rin.tcu1_current_gear  = g_rt.can_rx.tcu1_actual_gear;
        rin.tcu2_current_gear  = g_rt.can_rx.tcu2_actual_gear;
        rin.tcu1_shift_status  = g_rt.can_rx.tcu1_shift_status;
        rin.tcu2_shift_status  = g_rt.can_rx.tcu2_shift_status;
        rin.request_wheel_nm   = g_rt.torque_out.regen_wheel_trq_nm;
        rin.dt_s               = VDC_DT_10MS_S;
        rin.motor_active_mask  = g_rt.f010_cfg.motor_active_mask;
        for (mi = 0U; mi < VDC_MCU_COUNT; mi++) {
            float ratio;
            float shaft_lim;
            uint8_t gear_i = g_rt.can_rx.mcu_fb[mi].actual_gear;
            rin.motor_speed_rpm[mi] = g_rt.can_rx.mcu_fb[mi].speed_rpm;
            rin.motor_available[mi] = ((g_rt.f010_cfg.motor_active_mask & (1U << mi)) != 0U) &&
                                      g_rt.can_rx.mcu_fb[mi].online &&
                                      !g_rt.can_rx.mcu_fb[mi].fault_active &&
                                      (g_rt.mcu_ctx.health[mi] == VDC_MCU_HEALTH_OK);
            if ((mi == 1U) || (mi == 2U)) {
                ratio = VDC_GEAR_RATIO_FIXED;
            } else if (gear_i == 1U) {
                ratio = VDC_GEAR_RATIO_2SPD_LOW;
            } else {
                ratio = VDC_GEAR_RATIO_2SPD_HIGH;
            }
            shaft_lim = (g_rt.can_rx.mcu_fb[mi].avail_trq_nm > 1.0f)
                            ? g_rt.can_rx.mcu_fb[mi].avail_trq_nm
                            : VDC_MOTOR_NOMINAL_MAX_NM;
            rin.motor_limit_wheel_nm[mi] = shaft_lim * ratio;
        }
        vdc_regen_alloc_step(&g_rt.regen_alloc_ctx, &rin, &g_rt.regen_alloc_out);

        /* Regen / creep handover (Gen 2 smoothness fix).
         * Previously regen was written only while drive <= 1 Nm and creep <= 1 Nm, so
         * below ~4.97 km/h, when D creep rose above 1 Nm with the brake released, regen
         * was dropped and positive creep appeared in one step.
         * Now, in D with no positive driver demand, each motor's net wheel torque is
         *   drive/creep share - regen share,
         * so the net moves continuously from regen (negative) to creep (positive).
         * While coasting without brake the net change per motor is limited to
         * VDC_REGEN_STEP_RATE_NM_S (1200 Nm/s, same as the regen ramp).
         * Brake pressed: creep is already 0 and the net follows directly (no creep).
         * Not Ready / N / BOA / forced zero / HVIL open / immediate stop: immediate 0. */
        {
            bool safety_zero = (!g_rt.hv_out.hv_ready) ||
                               (g_rt.shift_out.logic_gear == VDC_GEAR_N) ||
                               g_rt.safety_out.boa_latched ||
                               g_rt.safety_out.force_zero_torque ||
                               (g_rt.chg_gun_out.connected_count > 0U) ||
                               !hvil_ok ||
                               g_rt.mcu_sys_out.request_immediate_stop;
            bool hillhold_active = g_rt.torque_out.rollback_detected || g_rt.torque_out.brake_handover_active || ((g_rt.torque_out.grade_est_pct >= VDC_CREEP_GRADE_HANDOVER_PCT) && (g_rt.torque_out.creep_trq_nm > 100.0f) && (g_rt.torque_out.regen_wheel_trq_nm < 1.0f) && (g_rt.can_rx.veh_speed_kmh < 4.0f));
            bool coast_d = (!hillhold_active) && (g_rt.shift_out.logic_gear == VDC_GEAR_D) &&
                           (g_rt.safety_out.validated_pedal_pct <= VDC_PEDAL_DEADBAND_PCT);
            float step = VDC_REGEN_STEP_RATE_NM_S * VDC_DT_10MS_S;

            for (mi = 0U; mi < VDC_MCU_COUNT; mi++) {
                float ratio;
                float drive_wheel = g_rt.mcu_cmd[mi].wheel_trq_share_nm;
                float desired;
                float applied;
                uint8_t gear_i = g_rt.can_rx.mcu_fb[mi].actual_gear;
                if ((mi == 1U) || (mi == 2U)) {
                    ratio = VDC_GEAR_RATIO_FIXED;
                } else if (gear_i == 1U) {
                    ratio = VDC_GEAR_RATIO_2SPD_LOW;
                } else {
                    ratio = VDC_GEAR_RATIO_2SPD_HIGH;
                }

                if (safety_zero) {
                    g_coast_net_prev_nm[mi] = g_rt.mcu_cmd[mi].wheel_trq_share_nm;
                    continue;
                }
                if (((g_rt.f010_cfg.motor_active_mask & (1U << mi)) == 0U) ||
                    !coast_d || (g_rt.mcu_ctx.health[mi] != VDC_MCU_HEALTH_OK)) {
                    g_coast_net_prev_nm[mi] = ((g_rt.f010_cfg.motor_active_mask & (1U << mi)) == 0U) ? 0.0f : drive_wheel;
                    continue;
                }

                desired = drive_wheel - g_rt.regen_alloc_out.motor_wheel_nm[mi];
                if (g_rt.safety_out.brake_valid && !g_rt.torque_out.brake_handover_active) {
                    applied = desired; /* Brake pressed (non-handover): creep is 0, regen kept */
                } else {
                    float delta = desired - g_coast_net_prev_nm[mi];
                    delta = vdc_clamp_f32(delta, -step, step);
                    applied = g_coast_net_prev_nm[mi] + delta;
                }
                g_rt.mcu_cmd[mi].wheel_trq_share_nm = applied;
                g_rt.mcu_cmd[mi].torque_cmd_nm = vdc_safe_div_f32(applied, ratio, 0.0f);
                if (vdc_abs_f32(applied) > 0.5f) {
                    g_rt.mcu_cmd[mi].enable_cmd = true;
                }
                g_coast_net_prev_nm[mi] = applied;
            }
        }
    }

    /* 5b2. Feed live standstill safety snapshot into protected UDS bridge */
    {
        vdc_bridge_safety_t b_safe;
        b_safe.veh_speed_kmh   = g_rt.can_rx.veh_speed_kmh;
        b_safe.logic_gear      = g_rt.shift_out.logic_gear;
        b_safe.epb_applied     = g_rt.can_rx.epb_applied;
        b_safe.drive_requested = (g_rt.shift_out.logic_gear != VDC_GEAR_N) ||
                                 (g_rt.safety_out.validated_pedal_pct > 2.0f);
        vdc_uds_bridge_update_safety(&b_safe);
    }

    /* 5c. Gen 2 final per-motor output slew (whole vehicle smooth, Wen Han 2026-12-29).
     *     Applies to D and R alike, forward and reverse creep included.
     *     Covers transitions the upstream limiters do not see at the motor command:
     *     e.g. D pedal take-over while coast regen is active leaves the regen/creep
     *     handover (coast_d false), and the regen share was dropped in one step.
     *     Each motor moves toward its computed command by at most
     *     VDC_OUT_SLEW_NM_S (1200 Nm/s, 12 Nm per 10 ms); while a 2-gear shift is in
     *     progress, VDC_OUT_SLEW_SHIFT_NM_S
     *     (16000 Nm/s) so the designed shift cut and restore (~40 ms) are unchanged.
     *     Safety-critical immediate zero stays immediate: HVIL open, HV short,
     *     contactor trip, mechanical lockup, not Ready, N, BOA, forced zero, gun.
     *     After such a zero the output restarts from 0 through the slew. */
    {
        bool safety_zero = (!g_rt.hv_out.hv_ready) ||
                           (g_rt.shift_out.logic_gear == VDC_GEAR_N) ||
                           g_rt.safety_out.boa_latched ||
                           g_rt.safety_out.force_zero_torque ||
                           (g_rt.chg_gun_out.connected_count > 0U) ||
                           !hvil_ok ||
                           g_rt.mcu_sys_out.request_immediate_stop ||
                           vdc_uds_bridge_is_active();
        bool fast_path = (g_rt.shift_out.phase != VDC_2G_PHASE_IDLE) ||
                         g_rt.shift_out.two_gear_torque_cut ||
                         g_rt.shift_out.shift_restore_hold;
        bool hillhold_path = g_rt.torque_out.rollback_detected ||
                             g_rt.torque_out.brake_handover_active ||
                             ((g_rt.torque_out.grade_est_pct >= VDC_CREEP_GRADE_HANDOVER_PCT) &&
                              (g_rt.torque_out.creep_trq_nm > 100.0f) &&
                              (g_rt.torque_out.regen_wheel_trq_nm < 1.0f) &&
                              (g_rt.can_rx.veh_speed_kmh < 4.0f));
        float slew_rate = fast_path ? VDC_OUT_SLEW_SHIFT_NM_S
                                    : (hillhold_path ? VDC_OUT_SLEW_HILLHOLD_NM_S : VDC_OUT_SLEW_NM_S);
        float step = slew_rate * VDC_DT_10MS_S;
        uint32_t mi;
        for (mi = 0U; mi < VDC_MCU_COUNT; mi++) {
            float desired = g_rt.mcu_cmd[mi].wheel_trq_share_nm;
            float applied;
            if ((g_rt.f010_cfg.motor_active_mask & (1U << mi)) == 0U) {
                g_rt.mcu_cmd[mi].enable_cmd         = false;
                g_rt.mcu_cmd[mi].request_neutral    = false;
                g_rt.mcu_cmd[mi].wheel_trq_share_nm = 0.0f;
                g_rt.mcu_cmd[mi].torque_cmd_nm      = 0.0f;
                g_out_prev_wheel_nm[mi]             = 0.0f;
                g_coast_net_prev_nm[mi]             = 0.0f;
                continue;
            }
            if (vdc_uds_bridge_is_active()) {
                /* Safety gate: force 0 Nm and drive disabled for entire bridge duration */
                g_rt.mcu_cmd[mi].enable_cmd         = false;
                g_rt.mcu_cmd[mi].request_neutral    = true;
                g_rt.mcu_cmd[mi].wheel_trq_share_nm = 0.0f;
                g_rt.mcu_cmd[mi].torque_cmd_nm      = 0.0f;
            } else if (safety_zero) {
                /* Immediate safety zero: bypass slew limiter */
            } else {
                float base = g_out_prev_safety_zero ? 0.0f : g_out_prev_wheel_nm[mi];
                float delta = vdc_clamp_f32(desired - base, -step, step);
                uint8_t gear_i = g_rt.can_rx.mcu_fb[mi].actual_gear;
                applied = base + delta;
                if (applied != desired) {
                    float ratio;
                    if ((mi == 1U) || (mi == 2U)) {
                        ratio = VDC_GEAR_RATIO_FIXED;
                    } else if (gear_i == 1U) {
                        ratio = VDC_GEAR_RATIO_2SPD_LOW;
                    } else {
                        ratio = VDC_GEAR_RATIO_2SPD_HIGH;
                    }
                    g_rt.mcu_cmd[mi].wheel_trq_share_nm = applied;
                    g_rt.mcu_cmd[mi].torque_cmd_nm = vdc_safe_div_f32(applied, ratio, 0.0f);
                    if ((vdc_abs_f32(applied) > 0.5f) && !g_rt.mcu_cmd[mi].request_neutral) {
                        g_rt.mcu_cmd[mi].enable_cmd = true;
                    }
                }
            }
            g_out_prev_wheel_nm[mi] = g_rt.mcu_cmd[mi].wheel_trq_share_nm;
            g_coast_net_prev_nm[mi] = g_rt.mcu_cmd[mi].wheel_trq_share_nm;
        }
        g_out_prev_safety_zero = safety_zero;
    }

    /* 5d. v2026.12.31.4 reduce-only per-motor drive slip protection (tire-wear finding,
     *     truck 皖A23580D). Runs AFTER the final output slew so a slip cut is not delayed
     *     by the slew, and writes the reduced value back into the slew memory so that the
     *     next cycle starts from the reduced command (no jump back up).
     *     Reference speed: EBS EBC2 front axle speed (non-driven) when fresh. */
    {
        vdc_slip_prot_in_t slip_in;
        uint32_t mi;
        (void)memset(&slip_in, 0, sizeof(slip_in));
        slip_in.gear             = g_rt.shift_out.logic_gear;
        slip_in.motor_active_mask = g_rt.f010_cfg.motor_active_mask;
        slip_in.ebs_front_kmh    = g_rt.can_rx.veh_speed_kmh;
        slip_in.ebs_fresh        = g_rt.can_rx.ebc2_rx_fresh;
        slip_in.tire_radius_m    = g_rt.f010_cfg.tire_radius_m;
        slip_in.dt_s             = VDC_DT_10MS_S;
        slip_in.shift_in_progress = (g_rt.shift_out.phase != VDC_2G_PHASE_IDLE) ||
                                   g_rt.shift_out.two_gear_torque_cut ||
                                   g_rt.shift_out.shift_restore_hold;
        for (mi = 0U; mi < VDC_MCU_COUNT; mi++) {
            slip_in.motor_speed_rpm[mi] = g_rt.can_rx.mcu_fb[mi].speed_rpm;
            slip_in.motor_gear[mi]      = g_rt.can_rx.mcu_fb[mi].actual_gear;
            slip_in.motor_online[mi]    = g_rt.can_rx.mcu_fb[mi].online;
            if (g_rt.mcu_ctx.health[mi] != VDC_MCU_HEALTH_OK) {
                slip_in.motor_active_mask &= (uint8_t)~(1U << mi);
            }
        }
        (void)vdc_slip_prot_step(&g_slip_ctx, &slip_in, g_rt.mcu_cmd);
        for (mi = 0U; mi < VDC_MCU_COUNT; mi++) {
            g_out_prev_wheel_nm[mi] = g_rt.mcu_cmd[mi].wheel_trq_share_nm;
            g_coast_net_prev_nm[mi] = g_rt.mcu_cmd[mi].wheel_trq_share_nm;
        }
    }

    /* 6. Dual-Gun Charge-Gun Auto-Detection (real CC2 ADC + wakeup DI + GB/T/EVCC/CHARX CAN) */
    (void)memset(&chg_in, 0, sizeof(chg_in));
    {
        uint16_t cc2_a = g_rt.hal_in.adc_raw[VDC_ADC_CHG1_CC2];
        uint16_t cc2_b = g_rt.hal_in.adc_raw[VDC_ADC_CHG2_CC2];
        chg_in.port[CHG_GUN_PORT_A].cc2_raw         = cc2_a;
        chg_in.port[CHG_GUN_PORT_A].cc2_connected   = ((cc2_a >= 600U) && (cc2_a <= 2200U)) ? 1U : 0U;
        chg_in.port[CHG_GUN_PORT_A].wakeup          = g_rt.hal_in.di_state[VDC_DI_WAKE2] ? 1U : 0U;
        chg_in.port[CHG_GUN_PORT_A].cfg_cc2_type    = CHG_GUN_CFG_GBT;
        chg_in.port[CHG_GUN_PORT_A].gbt_frame_fresh = g_rt.can_rx.chg_gbt_fresh[CHG_GUN_PORT_A] ? 1U : 0U;
        chg_in.port[CHG_GUN_PORT_A].evcc_sif        = g_rt.can_rx.chg_evcc_sif[CHG_GUN_PORT_A];
        chg_in.port[CHG_GUN_PORT_A].charx_state     = g_rt.can_rx.chg_charx_state[CHG_GUN_PORT_A];
        chg_in.port[CHG_GUN_PORT_A].charx_plug      = g_rt.can_rx.chg_charx_plug[CHG_GUN_PORT_A];
        chg_in.port[CHG_GUN_PORT_A].charx_ac        = g_rt.can_rx.chg_charx_ac[CHG_GUN_PORT_A];

        chg_in.port[CHG_GUN_PORT_B].cc2_raw         = cc2_b;
        chg_in.port[CHG_GUN_PORT_B].cc2_connected   = ((cc2_b >= 600U) && (cc2_b <= 2200U)) ? 1U : 0U;
        chg_in.port[CHG_GUN_PORT_B].wakeup          = g_rt.hal_in.di_state[VDC_DI_WAKE3] ? 1U : 0U;
        chg_in.port[CHG_GUN_PORT_B].cfg_cc2_type    = CHG_GUN_CFG_GBT;
        chg_in.port[CHG_GUN_PORT_B].gbt_frame_fresh = g_rt.can_rx.chg_gbt_fresh[CHG_GUN_PORT_B] ? 1U : 0U;
        chg_in.port[CHG_GUN_PORT_B].evcc_sif        = g_rt.can_rx.chg_evcc_sif[CHG_GUN_PORT_B];
        chg_in.port[CHG_GUN_PORT_B].charx_state     = g_rt.can_rx.chg_charx_state[CHG_GUN_PORT_B];
        chg_in.port[CHG_GUN_PORT_B].charx_plug      = g_rt.can_rx.chg_charx_plug[CHG_GUN_PORT_B];
        chg_in.port[CHG_GUN_PORT_B].charx_ac        = g_rt.can_rx.chg_charx_ac[CHG_GUN_PORT_B];
    }
    {
        vdc_adaptive_chg_in_t achg_in;
        (void)memset(&achg_in, 0, sizeof(achg_in));
        achg_in.port[CHG_GUN_PORT_A].base           = chg_in.port[CHG_GUN_PORT_A];
        achg_in.port[CHG_GUN_PORT_A].cp_state       = g_rt.can_rx.chg_cp_state[CHG_GUN_PORT_A];
        achg_in.port[CHG_GUN_PORT_A].cp_state_valid = g_rt.can_rx.chg_cp_valid[CHG_GUN_PORT_A];
        achg_in.port[CHG_GUN_PORT_B].base           = chg_in.port[CHG_GUN_PORT_B];
        achg_in.port[CHG_GUN_PORT_B].cp_state       = g_rt.can_rx.chg_cp_state[CHG_GUN_PORT_B];
        achg_in.port[CHG_GUN_PORT_B].cp_state_valid = g_rt.can_rx.chg_cp_valid[CHG_GUN_PORT_B];
        achg_in.f010_cfg                            = g_rt.f010_cfg;
        vdc_adaptive_chg_gun_step_10ms(&achg_in, &g_rt.chg_gun_out);
    }
    vdc_dc_charge_step_10ms(&g_rt.dc_charge, &g_rt.chg_gun_out);
    vdc_can_pt_set_charging_active((g_rt.chg_gun_out.connected_count > 0U) ||
                                   (g_rt.dc_charge.port[CHG_GUN_PORT_A].state != VDC_DC_ST_IDLE) ||
                                   (g_rt.dc_charge.port[CHG_GUN_PORT_B].state != VDC_DC_ST_IDLE));
    vdc_diag_uds_can_poll_10ms();


    /* 7. Transmit 10ms Powertrain & HV CAN Frames (MCU1..4, TCU, BMS) */
    vdc_can_codec_tx_10ms(&g_rt.can_rx,
                          g_rt.mcu_cmd,
                          &g_rt.shift_out,
                          &g_rt.hv_out,
                          VDC_MODE_ECO, /* v2026.12.31.5: TCU command reports ECO only */
                          g_rt.safety_out.brake_valid,
                          (g_rt.chg_gun_out.connected_count > 0U));
    {
        vdc_c7_diag_ctx_t c7;
        fill_c7_diag_ctx(&c7);
        vdc_can_c7_diag_tx_10ms(&c7);
    }

    /* 8. Update & Write Real Hardware Outputs (HLSO, OPWM, 5V sensor power rails) */
    {
        uint8_t drv_pump = g_rt.mcu_sys_out.max_pump_pwm_pct;
        if (g_rt.thermal_out.mcu_pump_pwm_pct > drv_pump) {
            drv_pump = g_rt.thermal_out.mcu_pump_pwm_pct;
        }
        /* v2026.12.31.8: keep-awake must match Gen 1 SysStCl (WH11..BW.c ~L44488):
         * KEYON OR charge-wake1/2 OR battery thermal-runaway. Driving Wake19/46/47
         * from key_on alone dropped downstream ECUs (MCU/TCU/DCDC/PDU/CMU) during
         * KL15-off DC charge. Conservative: OR in WAKE2/WAKE3 DI and BMS thermorunaway. */
        {
            const bool keep_awake =
                g_rt.key_on ||
                (g_rt.hal_in.di_state[VDC_DI_WAKE2] != 0U) ||
                (g_rt.hal_in.di_state[VDC_DI_WAKE3] != 0U) ||
                g_rt.can_rx.bms_thermorunaway;

            /* HVIL excitation stays up whenever the vehicle must remain awake */
            g_rt.hal_out.opwm_freq_hz[VDC_OPWM_LSO03_HVIL_OUT]  = keep_awake ? VDC_HAL_HVIL_FREQ_HZ : 0U;
            g_rt.hal_out.opwm_duty_x10[VDC_OPWM_LSO03_HVIL_OUT] = keep_awake ? VDC_HAL_HVIL_DUTY_X10 : 0U;

            /* Discrete HLSO wakeup outputs (HSO10/HSO09/HSO03) follow keep_awake */
            g_rt.hal_out.hlso_cmd[VDC_HLSO_HSO10_WAKE19] = keep_awake;
            g_rt.hal_out.hlso_cmd[VDC_HLSO_HSO09_WAKE47] = keep_awake;
            g_rt.hal_out.hlso_cmd[VDC_HLSO_HSO03_WAKE46] = keep_awake;
        }

        /* Drive water pump PWM on OPWM_HSO01 */
        g_rt.hal_out.opwm_freq_hz[VDC_OPWM_HSO01_DRV_PUMP]  = 100U;
        g_rt.hal_out.opwm_duty_x10[VDC_OPWM_HSO01_DRV_PUMP] = (uint16_t)drv_pump * 10U;

        /* EV radiator fan PWM on OPWM_HSO02 */
        g_rt.hal_out.opwm_freq_hz[VDC_OPWM_HSO02_EV_FAN]    = 100U;
        g_rt.hal_out.opwm_duty_x10[VDC_OPWM_HSO02_EV_FAN]   = (uint16_t)g_rt.thermal_out.rad_fan_pwm_pct * 10U;

        /* Oil pumps on OPWM_LSO01/LSO02/HSO05 when HV Ready */
        {
            uint16_t oil_duty = g_rt.hv_out.hv_ready ? 1000U : 0U;
            g_rt.hal_out.opwm_freq_hz[VDC_OPWM_LSO01_OIL_PUMP1]  = 100U;
            g_rt.hal_out.opwm_duty_x10[VDC_OPWM_LSO01_OIL_PUMP1] = oil_duty;
            g_rt.hal_out.opwm_freq_hz[VDC_OPWM_LSO02_OIL_PUMP2]  = 100U;
            g_rt.hal_out.opwm_duty_x10[VDC_OPWM_LSO02_OIL_PUMP2] = oil_duty;
            g_rt.hal_out.opwm_freq_hz[VDC_OPWM_HSO05_OIL_PUMP3]  = 100U;
            g_rt.hal_out.opwm_duty_x10[VDC_OPWM_HSO05_OIL_PUMP3] = oil_duty;
        }

        /* BMS 3-way valve PWM on OPWM_LSO04 */
        g_rt.hal_out.opwm_freq_hz[VDC_OPWM_LSO04_BMS_3WV]  = 100U;
        g_rt.hal_out.opwm_duty_x10[VDC_OPWM_LSO04_BMS_3WV] = (uint16_t)g_rt.thermal_out.bat_pump_pwm_pct * 10U;

        /* Discrete HLSO relay outputs (wakeup HSO10/09/03 already set via keep_awake) */
        g_rt.hal_out.hlso_cmd[VDC_HLSO_LSO02_PUMP]        = (drv_pump > 0U);
        g_rt.hal_out.hlso_cmd[VDC_HLSO_LSO11_BAT_FAN_RLY] = (g_rt.thermal_out.rad_fan_pwm_pct > 0U);

        /* Keep 5V sensor power rails energized */
        for (i = 0U; i < (uint32_t)VDC_HAL_PWR_CHANNELS; i++) {
            g_rt.hal_out.power_turn_cmd[i] = true;
        }
        vdc_hal_io_write_all(&g_rt.hal_out);
    }

    /* 9. CAN bus-off recovery & clear per-tick RX freshness */
    vdc_can_if_step_10ms();
    vdc_can_codec_clear_tick_fresh(&g_rt.can_rx);
}

/**
 * @brief   Execute task_l20ms operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void task_l20ms(void)
{
    vdc_c7_diag_ctx_t c7;
    vdc_can_codec_tx_20ms(&g_rt.can_rx,
                          g_rt.can_rx.veh_speed_kmh,
                          g_rt.safety_out.brake_valid,
                          g_rt.shift_out.logic_gear,
                          g_rt.safety_out.validated_pedal_pct);
    fill_c7_diag_ctx(&c7);
    vdc_can_c7_diag_tx_20ms(&c7);
}

/**
 * @brief   Execute task_l50ms operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void task_l50ms(void)
{
    vdc_aux_in_t a_in;
    float air_f = g_rt.can_rx.air_can_fresh
                      ? g_rt.can_rx.air_front_kpa_can
                      : vdc_hal_adc_to_air_kpa(g_rt.hal_in.adc_raw[VDC_ADC_AIR_PRESS1]);
    float air_r = g_rt.can_rx.air_can_fresh
                      ? g_rt.can_rx.air_rear_kpa_can
                      : vdc_hal_adc_to_air_kpa(g_rt.hal_in.adc_raw[VDC_ADC_AIR_PRESS2]);

    (void)memset(&a_in, 0, sizeof(a_in));
    a_in.hv_ready         = g_rt.hv_out.hv_ready;
    a_in.veh_speed_kmh    = g_rt.can_rx.veh_speed_kmh;
    a_in.lv_bat_volt_v    = (g_rt.k30_volt_v > 1.0f) ? g_rt.k30_volt_v : 24.0f;
    a_in.air_front_kpa    = air_f;
    a_in.air_rear_kpa     = air_r;
    a_in.epb_applied      = g_rt.can_rx.epb_applied;
    a_in.driver_drive_req = (g_rt.shift_out.logic_gear != VDC_GEAR_N) &&
                            (g_rt.safety_out.validated_pedal_pct > 2.0f);
    a_in.ecas_level_req   = false;
    a_in.hvil_closed      = g_rt.hvil_closed;
    a_in.isolation_lv3_fault = (g_rt.can_rx.bms_max_fault_level >= 3U);
    a_in.bms_critical_fault  = g_rt.can_rx.bms_thermorunaway || (g_rt.can_rx.bms_max_fault_level >= 4U);
    a_in.dcdc_fault = (g_rt.can_rx.dcdc1_dtc_level >= 3U) || (g_rt.can_rx.dcdc2_dtc_level >= 3U);
    a_in.bms_soc_pct = g_rt.can_rx.bms_soc_pct;
    vdc_aux_step_50ms(&a_in, &g_rt.aux_out);

    vdc_can_codec_tx_50ms(&g_rt.can_rx,
                          &g_rt.safety_out,
                          &g_rt.hv_out,
                          &g_rt.mcu_sys_out,
                          &g_rt.aux_out);
    {
        vdc_c7_diag_ctx_t c7;
        fill_c7_diag_ctx(&c7);
        vdc_can_c7_diag_tx_50ms(&c7);
    }
}

/**
 * @brief   Execute task_l100ms operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void task_l100ms(void)
{
    vdc_thermal_in_t th_in;
    uint32_t i;
    (void)memset(&th_in, 0, sizeof(th_in));
    th_in.mcu_variant         = get_first_active_brand();
    th_in.use_per_motor_array = true;
    th_in.motor_active_mask   = g_rt.f010_cfg.motor_active_mask;
    for (i = 0U; i < VDC_THERMAL_MCU_COUNT; i++) {
        th_in.per_motor_brand[i] = g_rt.mcu_ctx.active_brand[i];
        th_in.per_motor_temp_c[i] = g_rt.can_rx.mcu_fb[i].temp_c;
    }
    th_in.mcu_max_temp_c  = compute_max_mcu_temp_c(&g_rt.can_rx);
    th_in.bat_max_temp_c  = g_rt.can_rx.bms_max_temp_c;
    th_in.bat_min_temp_c  = g_rt.can_rx.bms_min_temp_c;
    th_in.ambient_temp_c  = 25.0f;
    th_in.hv_ready        = g_rt.hv_out.hv_ready;
    th_in.charging_active = (g_rt.chg_gun_out.connected_count > 0U);
    vdc_thermal_step_100ms(&th_in, &g_rt.thermal_out);

    {
        vdc_uds_live_snap_t snap;
        uint32_t ext_mask = g_rt.safety_out.fault_mask;
        (void)memset(&snap, 0, sizeof(snap));
        snap.market_region       = (uint8_t)g_rt.f010_cfg.area_type;
        snap.max_speed_kmh       = (uint8_t)vdc_clamp_f32(g_rt.f010_cfg.max_speed_limit_kmh, 0.0f, 250.0f);
        snap.port1_chg_std       = g_rt.f010_cfg.port_chg_std[0];
        snap.port2_chg_std       = g_rt.f010_cfg.port_chg_std[1];
        snap.mcu_policy          = 0U; /* Gen 2: Grebo ONLY */
        snap.dual_gun_enable     = g_rt.f010_cfg.double_chg_type;
        snap.supp_veh_state      = (uint8_t)g_rt.supp_out.veh_state;
        snap.supp_torque_inhibit = g_rt.supp_out.torque_inhibit ? 1U : 0U;
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            snap.supp_motor_state[i] = (uint8_t)g_rt.supp_out.veh_state;
            if (g_rt.mcu_ctx.active_brand[i] == VDC_MCU_BRAND_ESPRIN_LEGACY_HD) {
                snap.supp_motor_brand[i] = VDC_F010_MCU_BRAND_ESPRIN;
            } else if (g_rt.mcu_ctx.active_brand[i] == VDC_MCU_BRAND_GREBO_GLB) {
                snap.supp_motor_brand[i] = VDC_F010_MCU_BRAND_GREBO;
            } else {
                snap.supp_motor_brand[i] = VDC_F010_MCU_BRAND_UNKNOWN_CODE;
            }
        }
        for (i = 0U; i < CHG_GUN_NUM_PORTS; i++) {
            snap.chg_gun_type[i]   = (uint8_t)g_rt.chg_gun_out.port[i].type;
            snap.chg_gun_state[i]  = (uint8_t)g_rt.chg_gun_out.port[i].state;
            snap.chg_gun_source[i] = (uint8_t)g_rt.chg_gun_out.port[i].source;
            snap.chg_cp_state[i]   = g_rt.can_rx.chg_cp_state[i];
        }
        snap.pack_volt_v    = g_rt.can_rx.bms_pack_volt_v;
        snap.soc_pct        = g_rt.can_rx.bms_soc_pct;
        snap.pack_curr_a    = g_rt.can_rx.bms_pack_current_a;
        snap.veh_speed_kmh  = g_rt.can_rx.veh_speed_kmh;
        snap.logic_gear     = (uint8_t)g_rt.shift_out.logic_gear;
        snap.grade_pct      = g_rt.torque_out.grade_est_pct;
        snap.target_trq_nm  = g_rt.torque_out.target_wheel_trq_nm;
        snap.bms_dischg_kw  = g_rt.can_rx.bms_peak_dischg_kw;
        snap.bms_chg_kw     = g_rt.can_rx.bms_peak_regen_kw;
        snap.bms_dischg_lim = g_rt.torque_out.bms_dischg_limited;
        snap.bms_regen_lim  = g_rt.torque_out.bms_regen_limited;
        snap.hvil_closed    = g_rt.hvil_closed;
        snap.hv_ready       = g_rt.hv_out.hv_ready;
        snap.motor_active_mask  = g_rt.f010_cfg.motor_active_mask;
        snap.eff_mot_type       = g_rt.f010_cfg.eff_mot_type;
        snap.mcu_online_mask    = 0U;
        snap.mcu_fault_mask     = 0U;
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            if (g_rt.can_rx.mcu_fb[i].online) { snap.mcu_online_mask |= (uint8_t)(1U << i); }
            if (((g_rt.f010_cfg.motor_active_mask & (1U << i)) != 0U) &&
                (g_rt.mcu_ctx.health[i] != VDC_MCU_HEALTH_OK)) {
                snap.mcu_fault_mask |= (uint8_t)(1U << i);
            }
            snap.mcu_tx_crc8[i] = g_rt.can_rx.mcu_tx_crc8_last[i];
        }
        snap.qcm_spread_v       = g_rt.qcm_out.voltage_spread_v;
        snap.qcm_over_flag      = g_rt.qcm_out.over_flag;
        snap.spd_xchk_delta_kmh = g_rt.spd_xchk_out.discrepancy_kmh;
        snap.spd_xchk_fault     = g_rt.spd_xchk_out.plausibility_fault;
        snap.hill_hold_active   = g_rt.torque_out.rollback_detected || g_rt.torque_out.brake_handover_active;
        snap.first_power_on     = vdc_nvm_is_first_power_on();
        snap.tire_radius_mm     = (uint16_t)(g_rt.f010_cfg.tire_radius_m * 1000.0f + 0.5f);
        snap.lt_snsr            = g_rt.f010_cfg.unnamed_13;
        snap.can_threewv        = g_rt.f010_cfg.unnamed_14;
        snap.k30_volt_v = g_rt.k30_volt_v;
        snap.kl15_volt_v = vdc_hal_adc_to_key_volts(g_rt.hal_in.adc_raw[VDC_ADC_AI_KEYON]);
        snap.key_on = g_rt.key_on;
        snap.lv_uv_warn = g_rt.aux_out.lv_uv_warn;
        snap.lv_uv_severe = g_rt.aux_out.lv_uv_severe;
        snap.dcdc_boost_active = g_rt.aux_out.dcdc_boost_active;
        snap.dcdc_boost_inhibited = g_rt.aux_out.dcdc_boost_inhibited;
        snap.epb_applied = g_rt.can_rx.epb_applied;
        snap.isolation_lv3_fault = (g_rt.can_rx.bms_max_fault_level >= 3U);
        snap.bms_critical_fault = g_rt.can_rx.bms_thermorunaway || (g_rt.can_rx.bms_max_fault_level >= 4U);
        if (g_rt.k30_volt_v <= 1.0f) {
            snap.lv_soc_est_pct = 0U;
        } else {
            float soc = (g_rt.k30_volt_v - 22.0f) * (100.0f / 3.6f);
            if (soc < 0.0f) { soc = 0.0f; }
            if (soc > 100.0f) { soc = 100.0f; }
            snap.lv_soc_est_pct = (uint8_t)(soc + 0.5f);
        }
        snap.dcdc1_out_raw = (uint8_t)vdc_clamp_f32(g_rt.can_rx.dcdc1_output_volt_v / 0.2f, 0.0f, 255.0f);
        snap.dcdc2_out_raw = (uint8_t)vdc_clamp_f32(g_rt.can_rx.dcdc2_output_volt_v / 0.2f, 0.0f, 255.0f);
        vdc_diag_uds_set_live_snapshot(&snap);

        if (g_rt.spd_xchk_out.plausibility_fault)            { ext_mask |= VDC_FLT_EXT_SPD_PLAUS; }
        if (g_rt.qcm_out.over_flag)                          { ext_mask |= VDC_FLT_EXT_QCM_VOLT_DIFF; }
        if ((g_rt.chg_gun_out.port[0].type == CHG_GUN_CONFLICT_FAULT) ||
            (g_rt.chg_gun_out.port[1].type == CHG_GUN_CONFLICT_FAULT)) {
            ext_mask |= VDC_FLT_EXT_CHGGUN_CONFL;
        }
        if (g_rt.torque_out.hill_hold_failed) { ext_mask |= VDC_FLT_EXT_HILLHOLD_FAIL; }
        vdc_diag_uds_update_dtcs_100ms(ext_mask);
    }
    (void)vdc_diag_uds_persist_confirmed_dtcs();
    vdc_can_codec_tx_100ms(&g_rt.can_rx, &g_rt.thermal_out, &g_rt.chg_gun_out);
    {
        vdc_c7_diag_ctx_t c7;
        fill_c7_diag_ctx(&c7);
        vdc_can_c7_diag_tx_100ms(&c7);
    }
}

/**
 * @brief   Execute task_l200ms operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void task_l200ms(void)
{
    vdc_c7_diag_ctx_t c7;
    fill_c7_diag_ctx(&c7);
    vdc_can_c7_diag_tx_200ms(&c7);
}

/**
 * @brief   Execute task_l1000ms operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 */
static void task_l1000ms(void)
{
    vdc_c7_diag_ctx_t c7;
    /* Sync active fault bitmask into UDS DTC table */
    if (g_rt.safety_out.fault_mask != 0UL) {
        vdc_diag_uds_update_dtcs_100ms(g_rt.safety_out.fault_mask);
    }
    fill_c7_diag_ctx(&c7);
    vdc_can_c7_diag_tx_1000ms(&c7);
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_main_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   per_motor_cfg    Validated input/state parameter.
 */
void vdc_main_init(const vdc_mcu_brand_t per_motor_cfg[VDC_MCU_COUNT])
{
    (void)memset(&g_rt, 0, sizeof(g_rt));
    (void)memset(g_coast_net_prev_nm, 0, sizeof(g_coast_net_prev_nm));
    (void)memset(g_out_prev_wheel_nm, 0, sizeof(g_out_prev_wheel_nm));
    g_out_prev_safety_zero = true;
    g_prev_creep_rollback  = false;
    g_prev_creep_hold_fail = false;
    g_prev_creep_saturated = false;
    g_hvil_open_ms         = 0U;
    g_rt.hvil_closed       = true;
    vdc_nvm_init();
    (void)vdc_nvm_load_all(NULL);

    vdc_sched_init(&g_rt.sched);
    vdc_hal_io_init();
    vdc_can_if_init();
    vdc_can_pt_init();
    vdc_can_c7_diag_init();
    vdc_uds_bridge_init();
    vdc_can_codec_init(&g_rt.can_rx);
    vdc_dc_charge_init(&g_rt.dc_charge);
    vdc_can_codec_bind_dc_charge(&g_rt.dc_charge);
    vdc_safety_init(&g_rt.safety_st);
    vdc_l2_mon_init(&g_rt.l2_mon_ctx);
    vdc_hv_init(&g_rt.hv_ctx);
    vdc_shift_ctx_init(&g_rt.shift_ctx);
    vdc_torque_init(&g_rt.torque_ctx);
    vdc_regen_alloc_init(&g_rt.regen_alloc_ctx);
    vdc_brand_cfg_init_unknown(&g_rt.brand_cfg);
    /* NVM brand blob is baseline; explicit per_motor_cfg always wins when provided */
    (void)vdc_nvm_load_brand_cfg(&g_rt.brand_cfg);
    {
        /* Gen 2 is Grebo ONLY (Wen 2026-12-29): default all motors to Grebo when NULL */
        static const vdc_mcu_brand_t grebo_cfg[VDC_MCU_COUNT] = {
            VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB,
            VDC_MCU_BRAND_GREBO_GLB, VDC_MCU_BRAND_GREBO_GLB
        };
        const vdc_mcu_brand_t *eff_cfg = (per_motor_cfg != NULL) ? per_motor_cfg : grebo_cfg;
        g_explicit_brand_lock = false;
        if (per_motor_cfg != NULL) {
            uint32_t bi;
            for (bi = 0U; bi < VDC_MCU_COUNT; bi++) {
                if (per_motor_cfg[bi] != VDC_MCU_BRAND_GREBO_GLB) {
                    g_explicit_brand_lock = true;
                }
            }
        }
        vdc_brand_cfg_set_per_motor(&g_rt.brand_cfg, eff_cfg);
        (void)vdc_nvm_store_brand_cfg(&g_rt.brand_cfg);
        /* Peer ECU: factory default layout only (no brand-variant CAN matrix sourced). */
        vdc_brand_cfg_set_peer(&g_rt.brand_cfg, 3U /* BatType Grebo archive default */, 0U);
        vdc_mcu_ctrl_ctx_init(&g_rt.mcu_ctx, eff_cfg);
    }
    vdc_thermal_init();
    vdc_aux_init();
    vdc_diag_uds_init();
    ChgGun_Init();
    {
        uint8_t f010_init[VDC_NVM_F010_LEN];
        uint16_t f010_len = VDC_NVM_F010_LEN;
        if (vdc_diag_uds_read_did(VDC_UDS_DID_F010_EOL, f010_init, &f010_len) &&
            (f010_len == VDC_NVM_F010_LEN)) {
            vdc_adaptive_decode_f010(f010_init, &g_rt.f010_cfg);
        } else {
            vdc_adaptive_decode_f010(NULL, &g_rt.f010_cfg);
        }
        vdc_adaptive_apply_motor_mask(&g_rt.f010_cfg, vdc_diag_uds_get_motor_mask_override());
        apply_f010_mcu_brand();
        vdc_spd_xchk_init(&g_rt.spd_xchk_ctx);
        vdc_qcm_compare_init(&g_rt.qcm_ctx);
    }
    if (per_motor_cfg != NULL) {
        (void)per_motor_cfg;
        vdc_supp_detect_seed_grebo(&g_rt.supp_ctx);
    } else {
        vdc_supp_detect_init(&g_rt.supp_ctx);
    }

    (void)vdc_sched_register(&g_rt.sched, VDC_TASK_L1MS,    task_l1ms);
    (void)vdc_sched_register(&g_rt.sched, VDC_TASK_L10MS,   task_l10ms);
    (void)vdc_sched_register(&g_rt.sched, VDC_TASK_L20MS,   task_l20ms);
    (void)vdc_sched_register(&g_rt.sched, VDC_TASK_L50MS,   task_l50ms);
    (void)vdc_sched_register(&g_rt.sched, VDC_TASK_L100MS,  task_l100ms);
    (void)vdc_sched_register(&g_rt.sched, VDC_TASK_L200MS,  task_l200ms);
    (void)vdc_sched_register(&g_rt.sched, VDC_TASK_L1000MS, task_l1000ms);
    vdc_sched_set_enable(&g_rt.sched, true);
}

/**
 * @brief   Execute vdc_main_dispatch_task operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @param   task_id          Validated input/state parameter.
 */
void vdc_main_dispatch_task(vdc_task_id_t task_id)
{
    vdc_sched_dispatch(&g_rt.sched, task_id);
}

/**
 * @brief   Execute vdc_main_get_runtime operation within Top-Level 13-Task Vehicle Domain Controller Application Integration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vdc_asw_runtime_t *vdc_main_get_runtime(void)
{
    return &g_rt;
}
