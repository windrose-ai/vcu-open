/**
 * @file    vcu_safety_monitor.c
 * @brief   Independent EGAS Level 2 Torque Safety Monitor implementation
 *
 * @details Pure ISO C99, zero dynamic memory, zero recursion, MISRA C:2012
 *          aligned. Executes in O(1) bounded time immediately after Level 1
 *          torque arbitration (10 ms control slot) and independently supervises
 *          every safety-critical torque boundary before MCU command dispatch:
 *            - REQ-SAFE-001: Dual-channel accelerator pedal plausibility (debounce)
 *            - REQ-SAFE-002: Unconditional brake-override (BOA) with <5 km/h creep
 *            - REQ-SAFE-003: Speed / gear / direction / HV physical torque envelope
 *            - REQ-SAFE-004: Single-motor fault derating & 1-cycle (10 ms) 0 Nm cut
 *
 *          Design rationale:
 *            - Level 2 never trusts Level 1 internal state flags; it re-evaluates
 *              raw physical boundaries (pedal channels, brake switches, HV ready,
 *              HVIL, charge-gun interlock, gear, vehicle speed, healthy MCU count).
 *            - Any detected violation immediately forces safe_drive_trq_nm = 0 and
 *              safe_regen_trq_nm = 0 within the same 10 ms cycle (zero latency).
 *
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
 */
#include "vcu_safety_monitor.h"
#include <string.h>

/**
 * @brief   Check IEEE-754 single-precision finiteness without <math.h> macros.
 * @details Bare-metal TriCore / MISRA C:2012 builds avoid <math.h> isfinite()
 *          library dependencies. By IEEE-754 definition, NaN compares unequal to
 *          itself, while +/-Inf exceeds +/-1e20 (well above any physical Nm/km/h
 *          value in a heavy-duty truck).
 * @param   x  Single-precision floating-point quantity to validate.
 * @return  true if x is neither NaN nor +/-Inf (within [-1e20, +1e20]).
 */
static bool l2_is_finite(float x)
{
    /* NaN fails (x == x); +/-Inf exceeds finite float range. */
    bool not_nan = (x == x);
    bool in_range = (x >= -1.0e20f) && (x <= 1.0e20f);
    return not_nan && in_range;
}

/**
 * @brief   Initialize Level 2 safety monitor state to deterministic safe defaults.
 * @details Zero-initializes persistent debounce timers and violation counters so
 *          all fault latches start clean at cold boot prior to the first 10 ms tick.
 *          Traceability: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-003] [REQ-SAFE-004]
 * @param   ctx  Persistent Level 2 monitor context (must be non-NULL).
 */
void vcu_l2_mon_init(vcu_l2_mon_ctx_t *ctx)
{
    if (ctx != NULL) {
        (void)memset(ctx, 0, sizeof(*ctx));
    }
}

/**
 * @brief   Execute one 10 ms EGAS Level 2 independent torque supervision cycle.
 * @details Evaluates 5 independent safety barriers in strict fail-safe order:
 *            0. NaN / Inf guard on Level 1 drive and regen torque outputs (Nm).
 *            1. Dual-channel accelerator pedal range & cross-channel diff check
 *               (debounced over VCU_L2_PEDAL_DEBOUNCE_MS to reject EMI glitches).
 *            2. Unconditional Brake-Override (BOA): cuts drive torque to 0 Nm when
 *               brake + accelerator are pressed or speed >= 5 km/h; permits only
 *               bounded hill-hold creep handover (<= 10,000 Nm wheel) below 5 km/h
 *               with accelerator released.
 *            3. HV / HVIL / charge-gun interlock, Neutral gear zero-torque lock,
 *               reverse/forward overspeed envelope, and absolute wheel torque bounds.
 *            4. Active-vs-healthy motor count proportional derating & 0-healthy cut.
 *            5. Single-cycle (10 ms) fail-safe arbitration to 0 Nm on any violation.
 *          Traceability: [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-003] [REQ-SAFE-004]
 * @param   ctx  Persistent Level 2 monitor context (debounce timers, counters).
 * @param   in   Current 10 ms sensor, interlock, and Level 1 torque inputs.
 * @param   out  Arbitrated safe torque outputs (Nm) and violation bitmask.
 */
/* [REQ-SAFE-001] [REQ-SAFE-002] [REQ-SAFE-003] [REQ-SAFE-004] */
void vcu_l2_mon_step_10ms(vcu_l2_mon_ctx_t *ctx,
                          const vcu_l2_mon_in_t *in,
                          vcu_l2_mon_out_t *out)
{
    uint16_t viol = VCU_L2_VIOL_NONE;
    float    allowed_drive = VCU_L2_ABS_MAX_WHEEL_TRQ_NM;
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

    /* ---- 0. NaN / Inf guard [REQ-SAFE-003] ----
     * Any corrupted floating-point output from Level 1 bypasses all remaining
     * checks and immediately forces 0 Nm drive and 0 Nm regen. */
    if (!l2_is_finite(drive_in) || !l2_is_finite(regen_in)) {
        viol |= VCU_L2_VIOL_NAN_INF;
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

    /* ---- 1. Independent dual-channel pedal plausibility [REQ-SAFE-001] ----
     * Hard out-of-range (open/short sensor) trips immediately by saturating the
     * debounce counter; channel-to-channel disagreement (> VCU_L2_PEDAL_DIFF_MAX_PCT)
     * accumulates dt_ms (clamped at 60 s to prevent uint16 overflow) until
     * VCU_L2_PEDAL_DEBOUNCE_MS is reached. */
    if (in->pedal_dual_ch_valid) {
        bool ch1_oor = (!l2_is_finite(in->pedal_ch1_pct)) ||
                       (in->pedal_ch1_pct < VCU_L2_PEDAL_MIN_VALID_PCT) ||
                       (in->pedal_ch1_pct > VCU_L2_PEDAL_MAX_VALID_PCT);
        bool ch2_oor = (!l2_is_finite(in->pedal_ch2_pct)) ||
                       (in->pedal_ch2_pct < VCU_L2_PEDAL_MIN_VALID_PCT) ||
                       (in->pedal_ch2_pct > VCU_L2_PEDAL_MAX_VALID_PCT);
        float diff = vcu_abs_f32(in->pedal_ch1_pct - in->pedal_ch2_pct);

        if (ch1_oor || ch2_oor) {
            ctx->pedal_mismatch_ms = VCU_L2_PEDAL_DEBOUNCE_MS;
        } else if (diff > VCU_L2_PEDAL_DIFF_MAX_PCT) {
            uint32_t next_ms = (uint32_t)ctx->pedal_mismatch_ms + (uint32_t)in->dt_ms;
            ctx->pedal_mismatch_ms = (next_ms > 60000U) ? 60000U : (uint16_t)next_ms;
        } else {
            ctx->pedal_mismatch_ms = 0U;
        }

        if (ctx->pedal_mismatch_ms >= VCU_L2_PEDAL_DEBOUNCE_MS) {
            allowed_drive = 0.0f;
            if (drive_in > VCU_L2_ZERO_TRQ_EPS_NM) {
                viol |= VCU_L2_VIOL_PEDAL_PLAUS;
            }
        }
    } else {
        ctx->pedal_mismatch_ms = 0U;
    }

    /* ---- 2. Unconditional brake-override supervision [REQ-SAFE-002] ----
     * Brake active is OR'd across discrete switch and EBS analog pedal (>2%).
     * Closes the Gen 1 blind spot where simultaneous pedal + brake at highway
     * speed was not unconditionally cut. */
    brake_active = in->brake_sw_active || (in->brake_pedal_pct >= VCU_L2_BOA_BRAKE_PEDAL_PCT);
    if (brake_active) {
        if ((in->pedal_pct > VCU_L2_BOA_PEDAL_THRESH_PCT) ||
            (in->veh_speed_kmh >= VCU_L2_BOA_CREEP_SPEED_MAX_KMH)) {
            allowed_drive = 0.0f;
            if (drive_in > VCU_L2_ZERO_TRQ_EPS_NM) {
                viol |= VCU_L2_VIOL_BRAKE_OVERRIDE;
            }
        } else {
            /* Below 5 km/h with pedal released: allow bounded hill-hold creep handover only */
            if (allowed_drive > VCU_L2_BOA_CREEP_MAX_WHEEL_NM) {
                allowed_drive = VCU_L2_BOA_CREEP_MAX_WHEEL_NM;
            }
            if (drive_in > VCU_L2_BOA_CREEP_MAX_WHEEL_NM) {
                viol |= VCU_L2_VIOL_BRAKE_OVERRIDE;
            }
        }
    }

    /* ---- 3. HV / Interlock / Gear / Speed / Physical Envelope [REQ-SAFE-003] ----
     * Enforces UN R100 / GB 18384 plug-in immobilization (chg_gun_connected),
     * HVIL open cut, Neutral zero-torque, and UN R89 / ADR 65 speed ceiling
     * plus reverse speed cap with small hysteresis margin for Level 1 ramp-out. */
    if ((!in->hv_ready) || (!in->hvil_closed) || in->chg_gun_connected) {
        allowed_drive = 0.0f;
        if ((drive_in > VCU_L2_ZERO_TRQ_EPS_NM) || (regen_in > VCU_L2_ZERO_TRQ_EPS_NM)) {
            viol |= VCU_L2_VIOL_HV_INTERLOCK;
        }
    }

    if (in->logic_gear == VCU_GEAR_N) {
        allowed_drive = 0.0f;
        if ((drive_in > VCU_L2_ZERO_TRQ_EPS_NM) || (regen_in > VCU_L2_ZERO_TRQ_EPS_NM)) {
            viol |= VCU_L2_VIOL_GEAR_N_TRQ;
        }
    } else if (in->logic_gear == VCU_GEAR_R) {
        float rev_cap = VCU_REV_SPEED_CAP_KMH + VCU_L2_REV_OVERSPEED_MARGIN_KMH;
        if (in->veh_speed_kmh > rev_cap) {
            allowed_drive = 0.0f;
            if (drive_in > VCU_L2_ZERO_TRQ_EPS_NM) {
                viol |= VCU_L2_VIOL_SPEED_ENV;
            }
        }
    } else {
        /* VCU_GEAR_D: default 90 km/h (UN R89) if configured limit is uninitialized */
        float vmax = (in->max_speed_limit_kmh > 1.0f) ? in->max_speed_limit_kmh : 90.0f;
        if (in->veh_speed_kmh > (vmax + VCU_L2_FWD_OVERSPEED_MARGIN_KMH)) {
            allowed_drive = 0.0f;
            if (drive_in > VCU_L2_ZERO_TRQ_EPS_NM) {
                viol |= VCU_L2_VIOL_SPEED_ENV;
            }
        }
    }

    /* Absolute physical wheel torque bounds (rejects negative drive or runaway Nm) */
    if ((drive_in < -VCU_L2_ZERO_TRQ_EPS_NM) ||
        (drive_in > VCU_L2_ABS_MAX_WHEEL_TRQ_NM) ||
        (regen_in < -VCU_L2_ZERO_TRQ_EPS_NM) ||
        (regen_in > VCU_L2_ABS_MAX_REGEN_WHEEL_NM)) {
        viol |= VCU_L2_VIOL_TRQ_ENV;
    }

    /* ---- 4. Single-motor fault derating & zero-torque cut [REQ-SAFE-004] ----
     * Counts EOL-active motors (2-motor 0x09 or 4-motor 0x0F) vs. currently
     * online & fault-free motors. Linearly derates allowed_drive by
     * (healthy_cnt / active_cnt) so a single inverter trip cannot overload
     * remaining axles or cause yaw instability. */
    if (in->motor_status_valid) {
        uint8_t active_cnt = 0U;
        uint8_t healthy_cnt = 0U;
        uint32_t i;
        for (i = 0U; i < VCU_MCU_COUNT; i++) {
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
                if (drive_in > VCU_L2_ZERO_TRQ_EPS_NM) {
                    viol |= VCU_L2_VIOL_MOTOR_DERATE;
                }
            } else if (healthy_cnt < active_cnt) {
                float derated_cap = VCU_L2_ABS_MAX_WHEEL_TRQ_NM *
                                    ((float)healthy_cnt / (float)active_cnt);
                if (allowed_drive > derated_cap) {
                    allowed_drive = derated_cap;
                }
                if (drive_in > derated_cap) {
                    if (in->cut_on_derate_violation) {
                        viol |= VCU_L2_VIOL_MOTOR_DERATE;
                    } else {
                        out->derate_clamped = true;
                    }
                }
            }
        }
    }

    /* ---- 5. Arbitrate final Level 2 safe output ----
     * Fail-safe rule: any violation bit set triggers immediate 0 Nm output in
     * the same 10 ms tick; otherwise drive torque is clamped to allowed_drive. */
    out->allowed_max_drive_nm = allowed_drive;
    out->violation_mask       = viol;

    if (viol != VCU_L2_VIOL_NONE) {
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

/**
 * @brief   Verify post-allocation sum of positive per-motor wheel torques.
 * @details Cross-checks the final per-motor allocation against the Level 2
 *          allowed_max_nm envelope (+10 Nm rounding tolerance for 4-way float
 *          division / CAN quantization). Rejects any NaN/Inf motor command.
 *          Traceability: [REQ-SAFE-004]
 * @param   allowed_max_nm  Level 2 maximum permitted aggregate drive torque (Nm).
 * @param   motor_wheel_nm  Array of per-motor wheel-side torque commands (Nm).
 * @param   motor_count     Number of motors in motor_wheel_nm (typically 4).
 * @return  true if all motor commands are finite and their positive sum is
 *          within allowed_max_nm + 10.0 Nm.
 */
/* [REQ-SAFE-004] */
bool vcu_l2_mon_verify_motor_sum(float allowed_max_nm,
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
