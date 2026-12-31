/**
 * @file    vcu_slip_prot.c
 * @brief   Wheel-Slip Detection & Conservative Torque Recovery Limiter
 * @details Execution cadence: 10 ms closed-loop slip supervision
 *          Detects drive-wheel slip from front/rear wheel speed differentials and caps drive
 *          torque with a conservative Gen 1-bounded recovery ramp (<= 63.85 wheel Nm / 10 ms).
 *          Safety rationale: prevents traction loss and jackknife instability on low-mu surfaces.
 *          Requirements: [REQ-TRQ-005]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_slip_prot.c
 * @brief   Windrose VCU Gen 2 - reduce-only per-motor drive slip protection (v2026.12.31.4)
 *
 * See vcu_slip_prot.h for the background and the Gen 1 source lines.
 *
 * Algorithm (every 10 ms, per motor i):
 *  1. Convert motor speed to wheel-surface speed:
 *       wheel_kmh = |rpm| / ratio_i * 2*pi*r / 60 * 3.6
 *     ratio_i = 63.849 (2-gear motor in 1st), 16.566 (2-gear in 2nd), 14.577 (fixed).
 *  2. Reference speed:
 *       - EBS EBC2 front axle speed if fresh (front axle is not driven -> true vehicle speed),
 *       - otherwise the slowest online active motor (a slipping motor is the faster one),
 *       - with only one active motor and no EBS there is no independent reference:
 *         protection is inactive (reported limitation).
 *  3. Slip if reference < 25 km/h (Gen 1 SlipStop_VehSpd_flg_val) AND
 *       wheel_kmh - reference >= 5 km/h (Gen 1 MidBridge_slip_Veh_val).
 *  4. On slip, the motor's drive command is set to 0 (Gen 1 intended action is torque zero,
 *     lines 146229 ff.). The flag stays set at least 1.2 s (Gen 1 MidCtrl_time_val) and while
 *     the slip condition persists.
 *  5. After release, recovery is limited to the Gen 1 minimum rise rate of 1 Nm shaft per
 *     10 ms = 100 Nm/s shaft, converted with this motor's ratio (never faster than Gen 1).
 *  6. While the flag is active the command magnitude can never increase.
 *
 * Reduce-only guarantee: the output magnitude is always <= the incoming magnitude and has
 * the same sign. Regen commands (opposite to the driving direction) are passed unchanged.
 */
#include "vcu_slip_prot.h"
#include "vcu_config.h"
#include <string.h>
#include <math.h>

/* Gen 1 MidBridge_slip_Veh_val = 5.0 km/h (V01.01.03L line 3901). */
#define SLIP_DIFF_KMH            (5.0f)
/* Gen 1 SlipStop_VehSpd_flg_val = 25.0 km/h (line 4090): slip function only below 25 km/h. */
#define SLIP_ENABLE_BELOW_KMH    (25.0f)
/* Gen 1 MidCtrl_time_val = 1.2 s (line 3902). */
#define SLIP_HOLD_MS             (1200U)
/* Gen 1 torque rise table rtCP_pooled_MLk1Uh7ccGQz starts at 1.0 Nm shaft per 10 ms
 * (const_params.c line 437) = 100 Nm/s shaft. Recovery uses this minimum -> never faster than Gen 1. */
#define SLIP_RECOVER_SHAFT_NM_S  (100.0f)
/* Low-speed relative criterion constants (new, pending Wen confirmation; see step comment). */
#define SLIP_REL_MIN_EXCESS_KMH  (1.5f)
#define SLIP_REL_RATIO           (1.8f)
#define SLIP_REL_REF_FLOOR_KMH   (1.0f)

/**
 * @brief   Execute motor_ratio operation within Wheel-Slip Detection & Conservative Torque Recovery Limiter.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-005]
 * @param   i                Validated input/state parameter.
 * @param   gear             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float motor_ratio(uint32_t i, uint8_t gear)
{
    if ((i == 1U) || (i == 2U)) {
        return VCU_GEAR_RATIO_FIXED;
    }
    return (gear == 2U) ? VCU_GEAR_RATIO_2SPD_HIGH : VCU_GEAR_RATIO_2SPD_LOW;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_slip_prot_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-TRQ-005]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vcu_slip_prot_init(vcu_slip_prot_ctx_t *ctx)
{
    if (ctx != NULL) {
        (void)memset(ctx, 0, sizeof(*ctx));
    }
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms closed-loop slip supervision) in vcu_slip_prot_step.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-TRQ-005]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   cmd              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_slip_prot_step(vcu_slip_prot_ctx_t *ctx,
                           const vcu_slip_prot_in_t *in,
                           vcu_mcu_cmd_t cmd[VCU_MCU_COUNT])
{
    float wheel_kmh[VCU_MCU_COUNT];
    bool  usable[VCU_MCU_COUNT];
    float ref = 0.0f;
    bool  ref_ok = false;
    uint8_t mask_out = 0U;
    uint32_t i;
    uint32_t n_usable = 0U;
    float r = 0.495f;
    float dt;
    float dir; /* +1 in D, -1 in R: sign of a drive command */

    if ((ctx == NULL) || (in == NULL) || (cmd == NULL)) {
        return 0U;
    }
    dt = (in->dt_s > 0.0f) ? in->dt_s : 0.01f;
    if (in->tire_radius_m > 0.1f) {
        r = in->tire_radius_m;
    }
    dir = (in->gear == VCU_GEAR_R) ? -1.0f : 1.0f;

    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        float ratio = motor_ratio(i, in->motor_gear[i]);
        usable[i] = ((in->motor_active_mask & (1U << i)) != 0U) && in->motor_online[i] &&
                    vcu_is_finite_f32(in->motor_speed_rpm[i]);
        wheel_kmh[i] = fabsf(in->motor_speed_rpm[i]) / ratio * (2.0f * 3.14159265f * r / 60.0f) * 3.6f;
        if (usable[i]) {
            n_usable++;
        }
    }

    if (in->ebs_fresh && vcu_is_finite_f32(in->ebs_front_kmh) && (in->ebs_front_kmh >= 0.0f)) {
        ref = in->ebs_front_kmh;
        ref_ok = true;
        ctx->ref_from_ebs = true;
    } else {
        /* Slowest online active motor. Needs at least two motors, otherwise the only
         * motor would be its own reference and slip could never be seen. */
        ctx->ref_from_ebs = false;
        if (n_usable >= 2U) {
            bool first = true;
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if (usable[i] && (first || (wheel_kmh[i] < ref))) {
                    ref = wheel_kmh[i];
                    first = false;
                }
            }
            ref_ok = true;
        }
    }
    ctx->ref_kmh = ref_ok ? ref : -1.0f;

    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        float ratio = motor_ratio(i, in->motor_gear[i]);
        float w = cmd[i].wheel_trq_share_nm;
        float mag;
        bool  is_drive;
        float excess = 0.0f;
        bool  slip_now = false;
        uint32_t dt_ms = (uint32_t)(dt * 1000.0f + 0.5f);

        if (!vcu_is_finite_f32(w)) {
            continue;
        }
        mag = fabsf(w);
        /* Drive = command in the driving direction. Regen (opposite sign) is untouched. */
        is_drive = ((in->gear == VCU_GEAR_D) || (in->gear == VCU_GEAR_R)) && ((w * dir) > 0.0f);

        /* During a 2-gear shift the motor is decoupled and its speed is synchronised to the
         * target gear; the resulting speed difference is not wheel slip. Do not newly detect
         * slip while the shift is in progress (an already active flag keeps its hold). */
        if (usable[i] && ref_ok && (ref < SLIP_ENABLE_BELOW_KMH) && !in->shift_in_progress) {
            excess = wheel_kmh[i] - ref;
            slip_now = (excess >= SLIP_DIFF_KMH);
            /* Low-speed relative criterion (NEW in v2026.12.31.4, NOT a Gen 1 value).
             * Justification: in the 23580 trace the slipping rear motor reached 1,239.5 rpm
             * while MCU1 was 448 rpm; in 1st gear that is only ~3.6 vs ~1.3 km/h wheel speed,
             * an excess of ~2.3 km/h, below the Gen 1 absolute 5 km/h. Without a relative
             * criterion the recorded event would not be detected.
             * Rule: excess >= 1.5 km/h (noise floor) AND wheel speed >= 1.8 x reference
             * (reference floored at 1 km/h). 提高了之前的要求 - needs Wen confirmation. */
            if (!slip_now && (excess >= SLIP_REL_MIN_EXCESS_KMH)) {
                float ref_floor = (ref > SLIP_REL_REF_FLOOR_KMH) ? ref : SLIP_REL_REF_FLOOR_KMH;
                if (wheel_kmh[i] >= (SLIP_REL_RATIO * ref_floor)) {
                    slip_now = true;
                }
            }
        }
        ctx->slip_excess_kmh[i] = excess;

        if (slip_now) {
            if (!ctx->active[i]) {
                ctx->active[i] = true;
                ctx->hold_ms[i] = 0U;
            }
            ctx->recovering[i] = false;
        } else if (ctx->active[i]) {
            uint32_t next = (uint32_t)ctx->hold_ms[i] + dt_ms;
            ctx->hold_ms[i] = (uint16_t)((next > 60000U) ? 60000U : next);
            if (ctx->hold_ms[i] >= SLIP_HOLD_MS) {
                /* Hold finished and slip gone: start recovery from the current output. */
                ctx->active[i] = false;
                ctx->recovering[i] = true;
                ctx->limit_wheel_nm[i] = ctx->prev_drive_wheel_nm[i];
            }
        }

        if (!is_drive) {
            /* Not a drive command: leave regen / zero untouched, remember no drive. */
            if (!ctx->active[i]) {
                ctx->prev_drive_wheel_nm[i] = 0.0f;
            }
            continue;
        }

        if (ctx->active[i]) {
            /* Cut to 0 while the slip flag (including hold) is active. */
            mag = 0.0f;
        } else if (ctx->recovering[i]) {
            float step = SLIP_RECOVER_SHAFT_NM_S * ratio * dt; /* wheel Nm per step */
            ctx->limit_wheel_nm[i] += step;
            if (mag > ctx->limit_wheel_nm[i]) {
                mag = ctx->limit_wheel_nm[i];
            } else {
                ctx->recovering[i] = false; /* command is back below the ceiling */
            }
        }

        /* Never increase relative to the incoming command (reduce-only). */
        if (mag > fabsf(w)) {
            mag = fabsf(w);
        }
        cmd[i].wheel_trq_share_nm = dir * mag;
        cmd[i].torque_cmd_nm = (dir * mag) / ratio;
        ctx->prev_drive_wheel_nm[i] = mag;
        if (ctx->active[i]) {
            mask_out |= (uint8_t)(1U << i);
        }
    }
    return mask_out;
}
