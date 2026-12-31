/**
 * @file    vcu_shift_tcu.c
 * @brief   Logical Gear Selector (D/N/R) & 2-Speed TCU Shift Torque-Cut Coordinator
 * @details Execution cadence: 10 ms shift state machine
 *          Validates driver D/N/R requests against vehicle speed and brake interlocks, and
 *          coordinates 2-speed e-axle TCU gear shifts with synchronized torque-cut phases.
 *          Safety rationale: blocks D<->R reversal above standstill speed threshold and forces
 *          zero torque during mechanical dog-clutch engagement.
 *          Requirements: [REQ-TRQ-006]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_shift_tcu.c
 * @brief   TCU / Gearbox Shift-in-Motion, 2-Gear Sync & Torque-Fill State Machine
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements verified Windrose shift rules + seamless 2-gear torque-fill coordination:
 * - N -> D/R requires HV Ready, brake pressed, speed <= 0.5 km/h.
 * - Without Ready, ChangeGearSts = 4 and logic gear stays N.
 * - Ready drop in D/R at low speed returns logic gear to N.
 * - Return to N requires only KEYON.
 * - Physical shift hold >= 200 ms.
 * - 2-gear shift: TORQUE_CUT -> NEUTRAL -> SPEED_SYNC -> ENGAGE -> TORQUE_RESTORE,
 *   signaling fixed-ratio motors to fill the torque deficit seamlessly.
 */
#include "vcu_shift_tcu.h"
#include "vcu_config.h"

#define VCU_WHEEL_CIRC_M             (2.0f * 3.14159265f * VCU_TIRE_ROLL_RADIUS_M) /* v2026.12.31.11: 3.1101767 m, unified with 0.495 m tire radius */
#define VCU_SYNC_RPM_TOLERANCE       (80.0f)
#define VCU_SHIFT_RESTORE_MS         (100U)

static vcu_shift_ctx_t g_default_shift_ctx;

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_sync_motor_rpm.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-006]
 * @param   veh_speed_kmh    Vehicle speed in km/h.
 * @param   target_2gear     Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_sync_motor_rpm(float veh_speed_kmh, uint8_t target_2gear)
{
    float speed_m_per_min;
    float wheel_rpm;
    float ratio;

    speed_m_per_min = vcu_clamp_f32(veh_speed_kmh, 0.0f, 120.0f) * (1000.0f / 60.0f);
    wheel_rpm       = vcu_safe_div_f32(speed_m_per_min, VCU_WHEEL_CIRC_M, 0.0f);
    ratio           = (target_2gear == 1U) ? VCU_GEAR_RATIO_2SPD_LOW : VCU_GEAR_RATIO_2SPD_HIGH;
    return wheel_rpm * ratio;
}

/* Slope-dependent shift-speed branch (pending bench/vehicle calibration):
 * Raises upshift/downshift thresholds on uphill grades, inhibits 1->2 on >=10% climbs,
 * and raises downshift speed on downhill grades for stronger regen/braking authority. */
static void calc_slope_shift_speeds(float grade_pct, bool grade_valid,
                                    float *up_kmh, float *down_kmh,
                                    bool *slope_active, bool *inhibit_up)
{
    float up = VCU_SHIFT_UP_SPEED_KMH;
    float dn = VCU_SHIFT_DOWN_SPEED_KMH;
    bool  act = false;
    bool  inh = false;

    if (grade_valid && vcu_is_finite_f32(grade_pct)) {
        if (grade_pct >= 10.0f) {
            dn  = VCU_SHIFT_DOWN_SPEED_KMH + 10.0f;
            up  = dn + 12.0f;
            act = true;
            inh = true;
        } else if (grade_pct >= 6.0f) {
            up  = VCU_SHIFT_UP_SPEED_KMH + 12.0f;
            dn  = VCU_SHIFT_DOWN_SPEED_KMH + 8.0f;
            act = true;
        } else if (grade_pct >= 2.0f) {
            up  = VCU_SHIFT_UP_SPEED_KMH + 6.0f;
            dn  = VCU_SHIFT_DOWN_SPEED_KMH + 4.0f;
            act = true;
        } else if (grade_pct <= -3.0f) {
            up  = VCU_SHIFT_UP_SPEED_KMH + 4.0f;
            dn  = VCU_SHIFT_DOWN_SPEED_KMH + 3.0f;
            act = true;
        }
        /* Maintain minimum 6 km/h hysteresis to prevent shift hunting */
        if (up < (dn + 6.0f)) {
            up = dn + 6.0f;
        }
    }

    *up_kmh       = up;
    *down_kmh     = dn;
    *slope_active = act;
    *inhibit_up   = inh;
}

/**
 * @brief   Execute sat_add_u16 operation within Logical Gear Selector (D/N/R) & 2-Speed TCU Shift Torque-Cut Coordinator.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-006]
 * @param   a                Validated input/state parameter.
 * @param   b                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint16_t sat_add_u16(uint16_t a, uint16_t b)
{
    uint32_t s = (uint32_t)a + (uint32_t)b;
    return (s > 60000UL) ? 60000U : (uint16_t)s;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_shift_ctx_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-TRQ-006]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vcu_shift_ctx_init(vcu_shift_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->logic_gear       = VCU_GEAR_N;
    ctx->target_2gear     = 1U;
    ctx->phase            = VCU_2G_PHASE_IDLE;
    ctx->hold_ms          = 0U;
    ctx->phase_ms         = 0U;
    ctx->pending_gear_req = VCU_GEAR_N;
    ctx->retry_block_ms   = 0U;
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms shift state machine) in vcu_shift_ctx_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-TRQ-006]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_shift_ctx_step_10ms(vcu_shift_ctx_t *ctx, const vcu_shift_in_t *in, vcu_shift_out_t *out)
{
    float spd;
    bool  shift_allowed;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    spd = vcu_clamp_f32(in->veh_speed_kmh, 0.0f, 140.0f);

    out->change_gear_sts     = 0U;
    out->shift_denied        = false;
    out->shift_in_progress   = false;
    out->two_gear_torque_cut = false;
    out->target_sync_rpm     = 0.0f;
    calc_slope_shift_speeds(in->grade_pct, in->grade_valid,
                            &out->active_up_speed_kmh, &out->active_down_speed_kmh,
                            &out->slope_shift_active, &out->upshift_inhibited_steep);

    /* 1. Ready drop in D/R at low speed returns logic gear to N */
    if (!in->hv_ready) {
        if ((ctx->logic_gear != VCU_GEAR_N) && (spd <= VCU_SHIFT_READY_DROP_SPEED_KMH)) {
            ctx->logic_gear = VCU_GEAR_N;
            ctx->phase      = VCU_2G_PHASE_IDLE;
            ctx->phase_ms   = 0U;
        }
    }

    /* 2. Logic gear N / D / R state transitions with 200 ms physical shift hold */
    if (in->driver_gear_req == ctx->logic_gear) {
        ctx->pending_gear_req = ctx->logic_gear;
        ctx->hold_ms          = 0U;
    } else if (in->driver_gear_req == VCU_GEAR_N) {
        /* Return to N allowed at KEYON (no Ready required) */
        if (in->key_on) {
            ctx->logic_gear = VCU_GEAR_N;
            ctx->phase      = VCU_2G_PHASE_IDLE;
            ctx->phase_ms   = 0U;
            ctx->hold_ms    = 0U;
        } else {
            out->shift_denied = true;
        }
    } else {
        /* Transition into D or R */
        if (!in->hv_ready) {
            out->change_gear_sts = 4U; /* Factory verified: ChangeGearSts = 4 when not Ready */
            out->shift_denied    = true;
            ctx->hold_ms         = 0U;
        } else {
            shift_allowed = in->brake_valid && vcu_is_finite_f32(in->veh_speed_kmh) &&
                            (spd <= VCU_SHIFT_MAX_ENGAGE_SPEED_KMH);
            if (!shift_allowed) {
                out->shift_denied = true;
                ctx->hold_ms      = 0U;
            } else {
                if (ctx->pending_gear_req != in->driver_gear_req) {
                    ctx->pending_gear_req = in->driver_gear_req;
                    ctx->hold_ms          = VCU_DT_10MS_U16;
                } else {
                    ctx->hold_ms = sat_add_u16(ctx->hold_ms, VCU_DT_10MS_U16);
                }
                if (ctx->hold_ms >= VCU_SHIFT_REQ_HOLD_MS) {
                    ctx->logic_gear   = in->driver_gear_req;
                    ctx->target_2gear = 1U;
                    ctx->hold_ms      = 0U;
                }
            }
        }
    }

    /* 3. 2-gear TCU shift coordination & seamless torque fill by fixed-ratio motors
     *    Respects motor_active_mask: MCU1(bit0)<->TCU1, MCU4(bit3)<->TCU2.
     *    - If neither 2-gear motor is active (e.g. fixed-ratio only), skip 2-gear shift.
     *    - If MCU1 is disabled and MCU4 is active, follow TCU2 gear feedback so shifting does not stall.
     *    - If MCU2 & MCU3 are disabled (2-motor 0x09 MCU1+MCU4), shifting completes cleanly without
     *      waiting for fixed-ratio torque-fill motors. */
    {
        uint8_t active_mask = (in->motor_active_mask != 0U) ? (uint8_t)(in->motor_active_mask & 0x0FU) : 0x0FU;
        bool m1_active = ((active_mask & (1U << 0U)) != 0U);
        bool m4_active = ((active_mask & (1U << 3U)) != 0U);
        uint8_t primary_tcu_gear = m1_active ? in->tcu_actual_gear : in->tcu2_actual_gear;

    if ((ctx->logic_gear == VCU_GEAR_D) && in->hv_ready && (m1_active || m4_active)) {
        if (ctx->retry_block_ms > 0U) {
            /* Timeout released the cut request; keep it released while the MCU ctrl
             * restore ramp brings the 2-gear share back, then allow a new attempt. */
            ctx->retry_block_ms = (ctx->retry_block_ms > VCU_DT_10MS_U16)
                                      ? (uint16_t)(ctx->retry_block_ms - VCU_DT_10MS_U16) : 0U;
        } else if (ctx->phase == VCU_2G_PHASE_IDLE) {
            /* Upshift 1 -> 2 / downshift 2 -> 1 using Gen 1 normal-mode speeds.
             * Only active 2-gear TCUs are considered. TCU2 counts when MCU4 is active
             * (and either TCU2 gear frame seen, or MCU1 is disabled so TCU2 is primary). */
            bool tcu2_use  = m4_active && (in->tcu2_gear_valid || !m1_active);
            bool any_gear1 = (m1_active && (in->tcu_actual_gear == 1U)) ||
                             (tcu2_use && (in->tcu2_actual_gear == 1U));
            bool any_gear2 = (m1_active && (in->tcu_actual_gear == 2U)) ||
                             (tcu2_use && (in->tcu2_actual_gear == 2U));
            if (any_gear2 && (spd <= out->active_down_speed_kmh)) {
                ctx->target_2gear = 1U;
                ctx->phase        = VCU_2G_PHASE_TORQUE_CUT;
                ctx->phase_ms     = 0U;
            } else if (any_gear1 && !out->upshift_inhibited_steep && (spd >= out->active_up_speed_kmh)) {
                ctx->target_2gear = 2U;
                ctx->phase        = VCU_2G_PHASE_TORQUE_CUT;
                ctx->phase_ms     = 0U;
            } else if (in->tcu_torque_cut_req) {
                ctx->phase    = VCU_2G_PHASE_TORQUE_CUT;
                ctx->phase_ms = 0U;
            }
        } else {
            ctx->phase_ms = sat_add_u16(ctx->phase_ms, VCU_DT_10MS_U16);
            out->shift_in_progress = true;
            out->target_sync_rpm   = calc_sync_motor_rpm(spd, ctx->target_2gear);

            /* Timeout recovery back to IDLE. The cut request is released here, and
             * MCU ctrl ends the cut through the restore ramp (no step). */
            if (ctx->phase_ms >= VCU_SHIFT_PHASE_TIMEOUT_MS) {
                ctx->phase    = VCU_2G_PHASE_IDLE;
                ctx->phase_ms = 0U;
                out->shift_in_progress = false;
                ctx->retry_block_ms = VCU_SHIFT_TIMEOUT_RETRY_BLOCK_MS;
            } else {
                switch (ctx->phase) {
                    case VCU_2G_PHASE_TORQUE_CUT:
                        out->two_gear_torque_cut = true;
                        if (ctx->phase_ms >= 50U) {
                            ctx->phase    = VCU_2G_PHASE_NEUTRAL;
                            ctx->phase_ms = 0U;
                        }
                        break;

                    case VCU_2G_PHASE_NEUTRAL:
                        out->two_gear_torque_cut = true;
                        if (primary_tcu_gear == 0U) {
                            ctx->phase    = VCU_2G_PHASE_SPEED_SYNC;
                            ctx->phase_ms = 0U;
                        }
                        break;

                    case VCU_2G_PHASE_SPEED_SYNC:
                        out->two_gear_torque_cut = true;
                        if (vcu_abs_f32(in->motor_2g_speed_rpm - out->target_sync_rpm) <= VCU_SYNC_RPM_TOLERANCE) {
                            ctx->phase    = VCU_2G_PHASE_ENGAGE;
                            ctx->phase_ms = 0U;
                        }
                        break;

                    case VCU_2G_PHASE_ENGAGE:
                        out->two_gear_torque_cut = true;
                        if (primary_tcu_gear == ctx->target_2gear) {
                            ctx->phase    = VCU_2G_PHASE_TORQUE_RESTORE;
                            ctx->phase_ms = 0U;
                        }
                        break;

                    case VCU_2G_PHASE_TORQUE_RESTORE:
                        /* Cut request released; MCU ctrl restores the 2-gear share by ramp */
                        out->two_gear_torque_cut = false;
                        if (ctx->phase_ms >= VCU_SHIFT_RESTORE_MS) {
                            ctx->phase    = VCU_2G_PHASE_IDLE;
                            ctx->phase_ms = 0U;
                        }
                        break;

                    case VCU_2G_PHASE_IDLE:
                    default:
                        ctx->phase = VCU_2G_PHASE_IDLE;
                        break;
                }
            }
        }
    } else {
        ctx->phase    = VCU_2G_PHASE_IDLE;
        ctx->phase_ms = 0U;
    }
    }

    out->shift_restore_hold  = (ctx->retry_block_ms > 0U);
    out->logic_gear          = ctx->logic_gear;
    out->tcu_target_gear_cmd = (ctx->logic_gear == VCU_GEAR_N) ? 0U :
                               ((ctx->phase == VCU_2G_PHASE_NEUTRAL) ? 0U : ctx->target_2gear);
    out->phase               = ctx->phase;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_shift_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-TRQ-006]
 */
void vcu_shift_init(void)
{
    vcu_shift_ctx_init(&g_default_shift_ctx);
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms shift state machine) in vcu_shift_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-TRQ-006]
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_shift_step_10ms(const vcu_shift_in_t *in, vcu_shift_out_t *out)
{
    vcu_shift_ctx_step_10ms(&g_default_shift_ctx, in, out);
}
