/**
 * @file    vcu_safety_mon.c
 * @brief   EGAS Level 1 Functional Safety Monitor (Pedal, BOA, HVIL, Air-Brake, CAN WDT)
 * @details Execution cadence: 10 ms deterministic supervision
 *          Primary Level 1 safety supervisor validating dual-channel accelerator pedal ADC voltages
 *          (AD1/AD2 mV), brake-override (BOA), un-maskable HVIL status, dual-circuit air-brake
 *          pressure (kPa), per-motor inverter temperatures (degC), and BMS/MCU/EBS/TCU CAN freshness.
 *          Safety rationale:
 *            - Outputs worst-case fault severity (L0..L5), conservative torque derate factor [0..1],
 *              force_zero_torque, and request_emerg_hv_off independently of driver demand.
 *          Requirements: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-005] [REQ-SAFE-006]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_safety_mon.c
 * @brief   Windrose VCU Gen 2 Safety Monitor Implementation
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_safety_mon.h"

/**
 * @brief   Execute sat_add_u16 operation within EGAS Level 1 Functional Safety Monitor (Pedal, BOA, HVIL, Air-Brake, CAN WDT).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-005] [REQ-SAFE-006]
 * @param   a                Validated input/state parameter.
 * @param   b                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint16_t sat_add_u16(uint16_t a, uint16_t b)
{
    uint32_t sum = (uint32_t)a + (uint32_t)b;
    return (sum > 65535UL) ? 65535U : (uint16_t)sum;
}

/**
 * @brief   Execute raise_fault_level operation within EGAS Level 1 Functional Safety Monitor (Pedal, BOA, HVIL, Air-Brake, CAN WDT).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-005] [REQ-SAFE-006]
 * @param   cur              Validated input/state parameter.
 * @param   req              Validated input/state parameter.
 */
static void raise_fault_level(vcu_fault_level_t *cur, vcu_fault_level_t req)
{
    if ((uint8_t)req > (uint8_t)(*cur)) {
        *cur = req;
    }
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_safety_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-005] [REQ-SAFE-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 */
void vcu_safety_init(vcu_safety_state_t *st)
{
    if (st == NULL) {
        return;
    }
    st->pedal_diff_ms       = 0U;
    st->boa_ms              = 0U;
    st->bms_wdg_ms          = 0U;
    st->mcu_wdg_ms          = 0U;
    st->ebs_wdg_ms          = 0U;
    st->tcu_wdg_ms          = 0U;
    st->boa_latched         = false;
    st->pedal_fault_latched = false;
    st->derate_applied      = 1.0f;
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms deterministic supervision) in vcu_safety_step.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-005] [REQ-SAFE-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   dt_ms            Control step period in milliseconds (nominally 10 ms).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_safety_step(vcu_safety_state_t *st, const vcu_safety_in_t *in,
                     uint16_t dt_ms, vcu_safety_out_t *out)
{
    bool ad1_oor;
    bool ad2_oor;
    float p1_pct;
    float p2_pct;
    float pedal_raw;
    vcu_mcu_profile_t mcu_prof;

    if ((st == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    out->validated_pedal_pct  = 0.0f;
    out->brake_valid          = (in->brake_sw1 || in->brake_sw2 || in->ebs_brake_active);
    out->boa_latched          = false;
    out->fault_mask           = 0UL;
    out->fault_level          = VCU_FAULT_L0_NONE;
    out->torque_derate_factor = 1.0f;
    out->force_zero_torque    = false;
    out->request_emerg_hv_off = false;

    /* 1. Dual-pedal range & plausibility check (safe division, no NaN/Inf) */
    ad1_oor = (!vcu_is_finite_f32(in->pedal_ad1_mv)) ||
              (in->pedal_ad1_mv < VCU_PEDAL_AD_MIN_VALID_MV) ||
              (in->pedal_ad1_mv > VCU_PEDAL_AD_MAX_VALID_MV);
    ad2_oor = (!vcu_is_finite_f32(in->pedal_ad2_mv)) ||
              (in->pedal_ad2_mv < VCU_PEDAL_AD_MIN_VALID_MV) ||
              (in->pedal_ad2_mv > VCU_PEDAL_AD_MAX_VALID_MV);

    if (ad1_oor) {
        out->fault_mask |= VCU_FLT_PEDAL_AD1_OOR;
    }
    if (ad2_oor) {
        out->fault_mask |= VCU_FLT_PEDAL_AD2_OOR;
    }

    p1_pct = vcu_clamp_f32(
        vcu_safe_div_f32(in->pedal_ad1_mv - VCU_PEDAL_AD1_LOW_MV,
                         VCU_PEDAL_AD1_HIGH_MV - VCU_PEDAL_AD1_LOW_MV, 0.0f) * 100.0f,
        0.0f, 100.0f);
    p2_pct = vcu_clamp_f32(
        vcu_safe_div_f32(in->pedal_ad2_mv - VCU_PEDAL_AD2_LOW_MV,
                         VCU_PEDAL_AD2_HIGH_MV - VCU_PEDAL_AD2_LOW_MV, 0.0f) * 100.0f,
        0.0f, 100.0f);

    if (ad1_oor && ad2_oor) {
        out->fault_mask |= VCU_FLT_PEDAL_BOTH_FAIL;
        st->pedal_fault_latched = true;
        raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
        pedal_raw = 0.0f;
    } else if (ad1_oor || ad2_oor) {
        /* Single channel lost: derate to limp and cap pedal */
        raise_fault_level(&out->fault_level, VCU_FAULT_L3_DERATE_40);
        pedal_raw = ad1_oor ? p2_pct : p1_pct;
    } else {
        if (vcu_abs_f32(p1_pct - p2_pct) > VCU_PEDAL_PLAUS_DIFF_PCT) {
            st->pedal_diff_ms = sat_add_u16(st->pedal_diff_ms, dt_ms);
        } else {
            st->pedal_diff_ms = 0U;
        }
        if (st->pedal_diff_ms >= VCU_PEDAL_PLAUS_DEBOUNCE_MS) {
            out->fault_mask |= VCU_FLT_PEDAL_PLAUS_DIFF;
            st->pedal_fault_latched = true;
            raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
            pedal_raw = 0.0f;
        } else {
            pedal_raw = vcu_min_f32(p1_pct, p2_pct);
        }
    }

    if (st->pedal_fault_latched) {
        pedal_raw = 0.0f;
        raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
    }

    /* 2. Brake Override Accelerator (BOA): closes factory 0-20% blind spot */
    if (out->brake_valid && (pedal_raw > VCU_BOA_PEDAL_TRIG_PCT)) {
        st->boa_ms = sat_add_u16(st->boa_ms, dt_ms);
        if (st->boa_ms >= VCU_BOA_DEBOUNCE_MS) {
            st->boa_latched = true;
        }
    } else {
        st->boa_ms = 0U;
        if ((!out->brake_valid) && (pedal_raw < VCU_BOA_PEDAL_RELEASE_PCT)) {
            st->boa_latched = false;
        }
    }

    if (st->boa_latched) {
        out->boa_latched = true;
        out->fault_mask |= VCU_FLT_BOA_ACTIVE;
        pedal_raw = 0.0f;
    }

    out->validated_pedal_pct = pedal_raw;

    /* 3. Centralized CAN RX Timeout Watchdogs */
    st->bms_wdg_ms = in->bms_rx_fresh ? 0U : sat_add_u16(st->bms_wdg_ms, dt_ms);
    st->mcu_wdg_ms = in->mcu_rx_fresh ? 0U : sat_add_u16(st->mcu_wdg_ms, dt_ms);
    st->ebs_wdg_ms = in->ebs_rx_fresh ? 0U : sat_add_u16(st->ebs_wdg_ms, dt_ms);
    st->tcu_wdg_ms = in->tcu_rx_fresh ? 0U : sat_add_u16(st->tcu_wdg_ms, dt_ms);

    if (st->bms_wdg_ms >= VCU_WDG_BMS_TIMEOUT_MS) {
        out->fault_mask |= VCU_FLT_CAN_BMS_TIMEOUT;
        raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
    }
    if (st->mcu_wdg_ms >= VCU_WDG_MCU_TIMEOUT_MS) {
        out->fault_mask |= VCU_FLT_CAN_MCU_TIMEOUT;
        raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
    }
    if (st->ebs_wdg_ms >= VCU_WDG_EBS_TIMEOUT_MS) {
        out->fault_mask |= VCU_FLT_CAN_EBS_TIMEOUT;
        raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
    }
    if (st->tcu_wdg_ms >= VCU_WDG_TCU_TIMEOUT_MS) {
        out->fault_mask |= VCU_FLT_CAN_TCU_TIMEOUT;
        raise_fault_level(&out->fault_level, VCU_FAULT_L3_DERATE_40);
    }

    /* 4. Unmaskable HV / Chassis / Thermal safety checks (fixes factory H1 *_SwtM=2U) */
    if (!in->hvil_closed) {
        out->fault_mask |= VCU_FLT_HVIL_OPEN;
        raise_fault_level(&out->fault_level, VCU_FAULT_L5_EMERG_HV_OFF);
    }
    if (in->isolation_lv3_fault) {
        out->fault_mask |= VCU_FLT_ISOLATION_LV3;
        raise_fault_level(&out->fault_level, VCU_FAULT_L5_EMERG_HV_OFF);
    }
    if (in->bms_critical_fault) {
        out->fault_mask |= VCU_FLT_BMS_CRITICAL;
        raise_fault_level(&out->fault_level, VCU_FAULT_L5_EMERG_HV_OFF);
    }
    if ((in->air_brake_front_kpa < VCU_AIR_BRAKE_MIN_KPA) ||
        (in->air_brake_rear_kpa < VCU_AIR_BRAKE_MIN_KPA)) {
        out->fault_mask |= VCU_FLT_AIR_BRAKE_LOW;
        raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
    }

    if (in->use_per_motor_array) {
        uint32_t mi;
        uint8_t mask = (in->motor_active_mask != 0U) ? (uint8_t)(in->motor_active_mask & 0x0FU) : 0x0FU;
        bool cutoff = false;
        bool derate = false;
        for (mi = 0U; mi < 4U; mi++) {
            vcu_mcu_profile_t mp;
            if ((mask & (1U << mi)) == 0U) {
                continue;
            }
            if (in->per_motor_brand[mi] == VCU_MCU_BRAND_UNKNOWN) {
                continue; /* already torque-isolated; do not apply another brand's cutoff */
            }
            mp = vcu_get_mcu_profile(in->per_motor_brand[mi]);
            if (in->per_motor_temp_c[mi] >= mp.overtemp_cutoff_c) {
                cutoff = true;
            } else if (in->per_motor_temp_c[mi] >= mp.overtemp_derate_start_c) {
                derate = true;
            }
        }
        if (cutoff) {
            out->fault_mask |= VCU_FLT_MCU_OVERTEMP;
            raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
        } else if (derate) {
            out->fault_mask |= VCU_FLT_MCU_OVERTEMP;
            raise_fault_level(&out->fault_level, VCU_FAULT_L2_DERATE_70);
        }
    } else {
        mcu_prof = vcu_get_mcu_profile(in->mcu_variant);
        if (in->mcu_max_temp_c >= mcu_prof.overtemp_cutoff_c) {
            out->fault_mask |= VCU_FLT_MCU_OVERTEMP;
            raise_fault_level(&out->fault_level, VCU_FAULT_L4_TORQUE_ZERO);
        } else if (in->mcu_max_temp_c >= mcu_prof.overtemp_derate_start_c) {
            out->fault_mask |= VCU_FLT_MCU_OVERTEMP;
            raise_fault_level(&out->fault_level, VCU_FAULT_L2_DERATE_70);
        }
    }

    /* 5. Map 5-level fault hierarchy to deterministic outputs */
    switch (out->fault_level) {
        case VCU_FAULT_L0_NONE:
        case VCU_FAULT_L1_WARN:
            out->torque_derate_factor = 1.0f;
            break;
        case VCU_FAULT_L2_DERATE_70:
            out->torque_derate_factor = 0.70f;
            break;
        case VCU_FAULT_L3_DERATE_40:
            out->torque_derate_factor = 0.40f;
            break;
        case VCU_FAULT_L4_TORQUE_ZERO:
            out->torque_derate_factor = 0.0f;
            out->force_zero_torque    = true;
            break;
        case VCU_FAULT_L5_EMERG_HV_OFF:
        default:
            out->torque_derate_factor = 0.0f;
            out->force_zero_torque    = true;
            out->request_emerg_hv_off = true;
            break;
    }

    /* 6. Gen 2 smoothness (Wen Han 2026-12-29: whole vehicle must be smooth):
     *    the fault derate target steps 1.0 / 0.7 / 0.4, so the applied factor is
     *    rate-limited. Down: 1.5 /s (1.0 -> 0.4 in 0.4 s, protection still prompt).
     *    Up (recovery): 0.5 /s (0.4 -> 1.0 in 1.2 s, no surge when a fault clears).
     *    L4 / L5 set force_zero_torque, which cuts torque to 0 immediately upstream;
     *    the applied factor is set to 0 at once so recovery restarts from 0.
     *    Rates are engineering choices pending calibration. */
    {
        float target = out->torque_derate_factor;
        if (out->force_zero_torque) {
            st->derate_applied = 0.0f;
        } else {
            float dt_s = (float)dt_ms * 0.001f;
            if (target < st->derate_applied) {
                float d = VCU_DERATE_DOWN_RATE_PER_S * dt_s;
                st->derate_applied = ((st->derate_applied - target) > d) ? (st->derate_applied - d) : target;
            } else if (target > st->derate_applied) {
                float d = VCU_DERATE_UP_RATE_PER_S * dt_s;
                st->derate_applied = ((target - st->derate_applied) > d) ? (st->derate_applied + d) : target;
            }
        }
        out->torque_derate_factor = st->derate_applied;
    }

    if (out->force_zero_torque || out->boa_latched) {
        out->validated_pedal_pct = 0.0f;
    }
}
