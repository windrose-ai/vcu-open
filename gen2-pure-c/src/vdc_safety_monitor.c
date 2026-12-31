/**
 * @file    vdc_safety_monitor.c
 * @brief   Independent EGAS Level 2 Torque Safety Monitor implementation
 *
 * @details Pure ISO C99, zero dynamic memory, zero recursion, MISRA C:2012
 *          aligned. Executes in O(1) bounded time after Level 1 torque
 *          arbitration and independently verifies:
 *            - REQ-SAFE-001: Dual-channel accelerator pedal plausibility
 *            - REQ-SAFE-002: Unconditional brake-override (BOA)
 *            - REQ-SAFE-003: Speed / gear / direction / HV physical torque envelope
 *            - REQ-SAFE-004: Single-motor fault derating & 1-cycle zero-torque cut
 *
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
 */
#include "vdc_safety_monitor.h"
#include <string.h>

/** Check IEEE-754 float finiteness without relying on <math.h> macros. */
static bool l2_is_finite(float x)
{
    /* NaN fails (x == x); +/-Inf exceeds finite float range. */
    bool not_nan = (x == x);
    bool in_range = (x >= -1.0e20f) && (x <= 1.0e20f);
    return not_nan && in_range;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_l2_mon_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-003] [REQ-SAFE-004]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vdc_l2_mon_init(vdc_l2_mon_ctx_t *ctx)
{
    if (ctx != NULL) {
        (void)memset(ctx, 0, sizeof(*ctx));
    }
}

/* [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-003] [REQ-SAFE-004] */
void vdc_l2_mon_step_10ms(vdc_l2_mon_ctx_t *ctx,
                          const vdc_l2_mon_in_t *in,
                          vdc_l2_mon_out_t *out)
{
    uint16_t viol = VDC_L2_VIOL_NONE;
    float    allowed_drive = VDC_L2_ABS_MAX_WHEEL_TRQ_NM;
    float    drive_in;
    float    regen_in;
    bool     brake_active;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    (void)memset(out, 0, sizeof(*out));
    ctx->step_count++;

    drive_in = in->l1_drive_trq_nm;
    regen_in = in->l1_regen_trq_nm;

    /* ---- 0. NaN / Inf guard [REQ-SAFE-003] ---- */
    if (!l2_is_finite(drive_in) || !l2_is_finite(regen_in)) {
        viol |= VDC_L2_VIOL_NAN_INF;
        out->safe_drive_trq_nm    = 0.0f;
        out->safe_regen_trq_nm    = 0.0f;
        out->allowed_max_drive_nm = 0.0f;
        out->violation_mask       = viol;
        out->l2_fault_active      = true;
        out->force_zero_torque    = true;
        ctx->last_violation_mask  = viol;
        ctx->total_violation_count++;
        return;
    }

    /* ---- 1. Independent dual-channel pedal plausibility [REQ-SAFE-001] ---- */
    if (in->pedal_dual_ch_valid) {
        bool ch1_oor = (!l2_is_finite(in->pedal_ch1_pct)) ||
                       (in->pedal_ch1_pct < VDC_L2_PEDAL_MIN_VALID_PCT) ||
                       (in->pedal_ch1_pct > VDC_L2_PEDAL_MAX_VALID_PCT);
        bool ch2_oor = (!l2_is_finite(in->pedal_ch2_pct)) ||
                       (in->pedal_ch2_pct < VDC_L2_PEDAL_MIN_VALID_PCT) ||
                       (in->pedal_ch2_pct > VDC_L2_PEDAL_MAX_VALID_PCT);
        float diff = vdc_abs_f32(in->pedal_ch1_pct - in->pedal_ch2_pct);

        if (ch1_oor || ch2_oor) {
            ctx->pedal_mismatch_ms = VDC_L2_PEDAL_DEBOUNCE_MS;
        } else if (diff > VDC_L2_PEDAL_DIFF_MAX_PCT) {
            uint32_t next_ms = (uint32_t)ctx->pedal_mismatch_ms + (uint32_t)in->dt_ms;
            ctx->pedal_mismatch_ms = (next_ms > 60000U) ? 60000U : (uint16_t)next_ms;
        } else {
            ctx->pedal_mismatch_ms = 0U;
        }

        if (ctx->pedal_mismatch_ms >= VDC_L2_PEDAL_DEBOUNCE_MS) {
            allowed_drive = 0.0f;
            if (drive_in > VDC_L2_ZERO_TRQ_EPS_NM) {
                viol |= VDC_L2_VIOL_PEDAL_PLAUS;
            }
        }
    } else {
        ctx->pedal_mismatch_ms = 0U;
    }

    /* ---- 2. Unconditional brake-override supervision [REQ-SAFE-002] ---- */
    brake_active = in->brake_sw_active || (in->brake_pedal_pct >= VDC_L2_BOA_BRAKE_PEDAL_PCT);
    if (brake_active) {
        if ((in->pedal_pct > VDC_L2_BOA_PEDAL_THRESH_PCT) ||
            (in->veh_speed_kmh >= VDC_L2_BOA_CREEP_SPEED_MAX_KMH)) {
            allowed_drive = 0.0f;
            if (drive_in > VDC_L2_ZERO_TRQ_EPS_NM) {
                viol |= VDC_L2_VIOL_BRAKE_OVERRIDE;
            }
        } else {
            /* Below 5 km/h with pedal released: allow bounded hill-hold creep handover only */
            if (allowed_drive > VDC_L2_BOA_CREEP_MAX_WHEEL_NM) {
                allowed_drive = VDC_L2_BOA_CREEP_MAX_WHEEL_NM;
            }
            if (drive_in > VDC_L2_BOA_CREEP_MAX_WHEEL_NM) {
                viol |= VDC_L2_VIOL_BRAKE_OVERRIDE;
            }
        }
    }

    /* ---- 3. HV / Interlock / Gear / Speed / Physical Envelope [REQ-SAFE-003] ---- */
    if ((!in->hv_ready) || (!in->hvil_closed) || in->chg_gun_connected) {
        allowed_drive = 0.0f;
        if ((drive_in > VDC_L2_ZERO_TRQ_EPS_NM) || (regen_in > VDC_L2_ZERO_TRQ_EPS_NM)) {
            viol |= VDC_L2_VIOL_HV_INTERLOCK;
        }
    }

    if (in->logic_gear == VDC_GEAR_N) {
        allowed_drive = 0.0f;
        if ((drive_in > VDC_L2_ZERO_TRQ_EPS_NM) || (regen_in > VDC_L2_ZERO_TRQ_EPS_NM)) {
            viol |= VDC_L2_VIOL_GEAR_N_TRQ;
        }
    } else if (in->logic_gear == VDC_GEAR_R) {
        float rev_cap = VDC_REV_SPEED_CAP_KMH + VDC_L2_REV_OVERSPEED_MARGIN_KMH;
        if (in->veh_speed_kmh > rev_cap) {
            allowed_drive = 0.0f;
            if (drive_in > VDC_L2_ZERO_TRQ_EPS_NM) {
                viol |= VDC_L2_VIOL_SPEED_ENV;
            }
        }
    } else {
        /* VDC_GEAR_D */
        float vmax = (in->max_speed_limit_kmh > 1.0f) ? in->max_speed_limit_kmh : 90.0f;
        if (in->veh_speed_kmh > (vmax + VDC_L2_FWD_OVERSPEED_MARGIN_KMH)) {
            allowed_drive = 0.0f;
            if (drive_in > VDC_L2_ZERO_TRQ_EPS_NM) {
                viol |= VDC_L2_VIOL_SPEED_ENV;
            }
        }
    }

    if ((drive_in < -VDC_L2_ZERO_TRQ_EPS_NM) ||
        (drive_in > VDC_L2_ABS_MAX_WHEEL_TRQ_NM) ||
        (regen_in < -VDC_L2_ZERO_TRQ_EPS_NM) ||
        (regen_in > VDC_L2_ABS_MAX_REGEN_WHEEL_NM)) {
        viol |= VDC_L2_VIOL_TRQ_ENV;
    }

    /* ---- 4. Single-motor fault derating & zero-torque cut [REQ-SAFE-004] ---- */
    if (in->motor_status_valid) {
        uint8_t active_cnt = 0U;
        uint8_t healthy_cnt = 0U;
        uint32_t i;
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            if ((in->motor_active_mask & (1U << i)) != 0U) {
                active_cnt++;
                if (in->motor_online[i] && (!in->motor_fault[i])) {
                    healthy_cnt++;
                }
            }
        }
        out->active_motor_count  = active_cnt;
        out->healthy_motor_count = healthy_cnt;

        if (active_cnt > 0U) {
            if (healthy_cnt == 0U) {
                allowed_drive = 0.0f;
                if (drive_in > VDC_L2_ZERO_TRQ_EPS_NM) {
                    viol |= VDC_L2_VIOL_MOTOR_DERATE;
                }
            } else if (healthy_cnt < active_cnt) {
                float derated_cap = VDC_L2_ABS_MAX_WHEEL_TRQ_NM *
                                    ((float)healthy_cnt / (float)active_cnt);
                if (allowed_drive > derated_cap) {
                    allowed_drive = derated_cap;
                }
                if (drive_in > derated_cap) {
                    if (in->cut_on_derate_violation) {
                        viol |= VDC_L2_VIOL_MOTOR_DERATE;
                    } else {
                        out->derate_clamped = true;
                    }
                }
            }
        }
    }

    /* ---- 5. Arbitrate final Level 2 safe output ---- */
    out->allowed_max_drive_nm = allowed_drive;
    out->violation_mask       = viol;

    if (viol != VDC_L2_VIOL_NONE) {
        /* Any L2 violation cuts torque to 0 Nm within this single 10 ms cycle */
        out->safe_drive_trq_nm   = 0.0f;
        out->safe_regen_trq_nm   = 0.0f;
        out->l2_fault_active     = true;
        out->force_zero_torque   = true;
        ctx->last_violation_mask = viol;
        ctx->total_violation_count++;
    } else {
        float safe_drv = drive_in;
        if (safe_drv > allowed_drive) {
            safe_drv = allowed_drive;
            out->derate_clamped = true;
        }
        out->safe_drive_trq_nm = safe_drv;
        out->safe_regen_trq_nm = regen_in;
        out->l2_fault_active   = false;
        out->force_zero_torque = false;
    }
}

/* [REQ-SAFE-004] */
bool vdc_l2_mon_verify_motor_sum(float allowed_max_nm,
                                 const float *motor_wheel_nm,
                                 uint32_t motor_count)
{
    float    pos_sum = 0.0f;
    uint32_t i;

    if ((motor_wheel_nm == NULL) || (!l2_is_finite(allowed_max_nm))) {
        return false;
    }
    for (i = 0U; i < motor_count; i++) {
        if (!l2_is_finite(motor_wheel_nm[i])) {
            return false;
        }
        if (motor_wheel_nm[i] > 0.0f) {
            pos_sum += motor_wheel_nm[i];
        }
    }
    return (pos_sum <= (allowed_max_nm + 10.0f));
}
