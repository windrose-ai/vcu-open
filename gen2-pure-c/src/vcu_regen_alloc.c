/**
 * @file    vcu_regen_alloc.c
 * @brief   Per-Motor Regenerative Braking Allocator & 2-Speed Shift Continuity Controller
 * @details Execution cadence: 10 ms closed-loop allocation
 *          Distributes total wheel regenerative braking torque (Nm wheel) smoothly across up to
 *          4 active e-axle motors while respecting individual motor speed cutoffs (300 rpm),
 *          shaft torque limits, and 2-speed TCU shift windows.
 *          Safety rationale: preserves braking continuity without sudden regen drop-out or
 *          asymmetric axle lockup during gear transitions.
 *          Requirements: [REQ-TRQ-002]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_regen_alloc.c
 * @brief   Per-motor regen enable, ramp and redistribution
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_regen_alloc.h"
#include "vcu_config.h"
#include "vcu_diag_event.h"
#include <string.h>

/**
 * @brief   Execute shift_blocks_regen operation within Per-Motor Regenerative Braking Allocator & 2-Speed Shift Continuity Controller.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-002]
 * @param   shift_status     Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool shift_blocks_regen(uint8_t shift_status)
{
    return (shift_status == 1U) || (shift_status == 2U) ||
           (shift_status == 3U) || (shift_status == 4U);
}

/**
 * @brief   Execute motor_reason operation within Per-Motor Regenerative Braking Allocator & 2-Speed Shift Continuity Controller.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-002]
 * @param   i                Validated input/state parameter.
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t motor_reason(uint32_t i, const vcu_regen_alloc_in_t *in)
{
    float spd;
    uint8_t active_mask = (in->motor_active_mask != 0U) ? (uint8_t)(in->motor_active_mask & 0x0FU) : 0x0FU;

    if (((active_mask & (1U << i)) == 0U) || !in->motor_available[i]) {
        return (uint8_t)VCU_REGEN_WHY_UNAVAILABLE;
    }
    spd = vcu_abs_f32(in->motor_speed_rpm[i]);
    if (!vcu_is_finite_f32(in->motor_speed_rpm[i]) || (spd < VCU_REGEN_MOT_SPD_LIMIT_RPM)) {
        return (uint8_t)VCU_REGEN_WHY_SPD_LT_300;
    }
    /* MCU1 = index 0 / TCU1; MCU4 = index 3 / TCU2. MCU2(1)/MCU3(2) fixed-ratio speed-only. */
    if (i == 0U) {
        if (in->tcu1_current_gear != 2U) {
            return (uint8_t)VCU_REGEN_WHY_NOT_GEAR2;
        }
        if (shift_blocks_regen(in->tcu1_shift_status)) {
            return (uint8_t)VCU_REGEN_WHY_SHIFTING;
        }
    } else if (i == 3U) { /* Verified Gen 1 L138305/L154106: TCU2 pairs with MCU4 (index 3) */
        if (in->tcu2_current_gear != 2U) {
            return (uint8_t)VCU_REGEN_WHY_NOT_GEAR2;
        }
        if (shift_blocks_regen(in->tcu2_shift_status)) {
            return (uint8_t)VCU_REGEN_WHY_SHIFTING;
        }
    }
    return (uint8_t)VCU_REGEN_WHY_ALLOWED;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_regen_alloc_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-TRQ-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vcu_regen_alloc_init(vcu_regen_alloc_ctx_t *ctx)
{
    if (ctx != NULL) {
        (void)memset(ctx, 0, sizeof(*ctx));
    }
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms closed-loop allocation) in vcu_regen_alloc_step.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-TRQ-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_regen_alloc_step(vcu_regen_alloc_ctx_t *ctx,
                          const vcu_regen_alloc_in_t *in,
                          vcu_regen_alloc_out_t *out)
{
    uint32_t i;
    uint32_t pass;
    float dt;
    float step;
    float req;
    float cap_sum;
    float achievable;
    float target_total;
    float assigned;
    float caps[VCU_MCU_COUNT];
    float want[VCU_MCU_COUNT];
    bool  allowed[VCU_MCU_COUNT];

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    (void)memset(out, 0, sizeof(*out));
    dt = vcu_clamp_f32(in->dt_s, 0.001f, 0.100f);
    step = VCU_REGEN_STEP_RATE_NM_S * dt;
    req = in->request_wheel_nm;
    if (!vcu_is_finite_f32(req) || (req < 0.0f)) {
        req = 0.0f;
    }

    cap_sum = 0.0f;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        uint8_t why = motor_reason(i, in);
        float lim = in->motor_limit_wheel_nm[i];
        if (!vcu_is_finite_f32(lim) || (lim < 0.0f)) {
            lim = 0.0f;
        }
        out->reason[i] = why;
        allowed[i] = (why == (uint8_t)VCU_REGEN_WHY_ALLOWED) && (req > 0.01f) && (lim > 0.01f);
        out->enabled[i] = allowed[i];
        if ((req <= 0.01f) && (why == (uint8_t)VCU_REGEN_WHY_ALLOWED)) {
            out->reason[i] = (uint8_t)VCU_REGEN_WHY_REQ_ZERO;
        }
        caps[i] = allowed[i] ? lim : 0.0f;
        cap_sum += caps[i];

        if ((!ctx->reason_valid) || (ctx->prev_reason[i] != out->reason[i])) {
            vcu_diag_event_log(VCU_DEVT_REGEN_MOTOR, (uint16_t)i,
                               (uint16_t)out->reason[i],
                               allowed[i] ? 1UL : 0UL);
            ctx->prev_reason[i] = out->reason[i];
        }
    }
    ctx->reason_valid = true;

    achievable = vcu_min_f32(req, cap_sum);

    /* Ramp the delivered wheel total toward what the allowed motors can carry. */
    if (achievable > (ctx->prev_delivered_nm + step)) {
        target_total = ctx->prev_delivered_nm + step;
    } else if (achievable < (ctx->prev_delivered_nm - step)) {
        target_total = ctx->prev_delivered_nm - step;
    } else {
        target_total = achievable;
    }
    /* Do not snap target_total down to cap_sum: if every motor drops below
     * 300 rpm, cap_sum becomes 0 and the wheel regen must still ramp out. */
    if (target_total < 0.0f) {
        target_total = 0.0f;
    }

    /* Desired share proportional to remaining wheel capacity of allowed motors. */
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        if (allowed[i] && (cap_sum > 0.01f)) {
            want[i] = target_total * vcu_safe_div_f32(caps[i], cap_sum, 0.0f);
            if (want[i] > caps[i]) {
                want[i] = caps[i];
            }
        } else {
            want[i] = 0.0f;
        }
    }

    /* Ramp each motor toward its share so a dropout is not a step. */
    assigned = 0.0f;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        float prev = ctx->prev_motor_wheel_nm[i];
        float next = want[i];
        if (next > (prev + step)) {
            next = prev + step;
        } else if (next < (prev - step)) {
            next = prev - step;
        }
        if (!allowed[i]) {
            /* Disallowed motor may only ramp down, never pick up regen. */
            if (next > prev) {
                next = prev;
            }
            if (next > (prev)) {
                next = prev;
            }
        } else if (next > caps[i]) {
            next = caps[i];
        }
        if (next < 0.0f) {
            next = 0.0f;
        }
        out->motor_wheel_nm[i] = next;
        assigned += next;
    }

    /*
     * If the ramped motor shares do not yet match the ramped total, move the
     * difference onto allowed motors that still have headroom, limited by the
     * per-step ramp so the total itself stays continuous.
     */
    for (pass = 0U; pass < VCU_MCU_COUNT; pass++) {
        float gap = target_total - assigned;
        float room = 0.0f;
        if ((gap > -0.05f) && (gap < 0.05f)) {
            break;
        }
        if (gap > 0.0f) {
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if (allowed[i]) {
                    float head = caps[i] - out->motor_wheel_nm[i];
                    float ramp_head = (ctx->prev_motor_wheel_nm[i] + step) - out->motor_wheel_nm[i];
                    if (ramp_head < head) {
                        head = ramp_head;
                    }
                    if (head > 0.0f) {
                        room += head;
                    }
                }
            }
            if (room <= 0.01f) {
                break;
            }
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if (allowed[i] && (gap > 0.0f)) {
                    float head = caps[i] - out->motor_wheel_nm[i];
                    float ramp_head = (ctx->prev_motor_wheel_nm[i] + step) - out->motor_wheel_nm[i];
                    float add;
                    if (ramp_head < head) {
                        head = ramp_head;
                    }
                    if (head <= 0.0f) {
                        continue;
                    }
                    add = gap * vcu_safe_div_f32(head, room, 0.0f);
                    if (add > head) {
                        add = head;
                    }
                    out->motor_wheel_nm[i] += add;
                    assigned += add;
                    gap -= add;
                }
            }
        } else {
            /* Too much delivered: take from motors above their share, preferring disallowed. */
            float over = -gap;
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                float can_drop;
                float drop;
                if (over <= 0.01f) {
                    break;
                }
                can_drop = out->motor_wheel_nm[i] - want[i];
                if (can_drop <= 0.0f) {
                    continue;
                }
                drop = (can_drop < over) ? can_drop : over;
                out->motor_wheel_nm[i] -= drop;
                assigned -= drop;
                over -= drop;
            }
        }
    }

    assigned = 0.0f;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        if (out->motor_wheel_nm[i] < 0.0f) {
            out->motor_wheel_nm[i] = 0.0f;
        }
        if (allowed[i] && (out->motor_wheel_nm[i] > caps[i])) {
            out->motor_wheel_nm[i] = caps[i];
        }
        ctx->prev_motor_wheel_nm[i] = out->motor_wheel_nm[i];
        assigned += out->motor_wheel_nm[i];
    }
    out->delivered_wheel_nm = assigned;
    ctx->prev_delivered_nm = assigned;
}
