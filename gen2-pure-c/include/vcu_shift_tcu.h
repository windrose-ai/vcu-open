/**
 * @file    vcu_shift_tcu.h
 * @brief   TCU / Gearbox Shift-in-Motion, 2-Gear Sync & Torque-Fill State Machine
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Enforces verified Windrose rules:
 * - N -> D/R requires HV Ready, brake pressed, and speed <= 0.5 km/h.
 * - Without Ready, ChangeGearSts = 4 and logic gear stays N.
 * - Ready drop in D/R at low speed returns logic gear to N.
 * - Return to N allowed at KEYON; physical shift hold >= 200 ms.
 * - 2-gear shift coordinates torque cut -> neutral -> speed sync -> engage while
 *   fixed-ratio motors provide seamless torque fill.
 */
#ifndef VCU_SHIFT_TCU_H
#define VCU_SHIFT_TCU_H

#include "vcu_types.h"

#define VCU_SHIFT_MAX_ENGAGE_SPEED_KMH (0.5f) /* Maximum speed to engage D or R from N, km/h */
#define VCU_SHIFT_READY_DROP_SPEED_KMH (2.0f) /* Speed below which loss of Ready returns D/R to N, km/h */
#define VCU_SHIFT_REQ_HOLD_MS          (200U) /* Minimum physical shift request hold time, ms */
/* Gen 2 shift speeds aligned to Gen 1 normal-mode calibration (Gen 1 source
 * WH11_12_15_VDC_V1_1_03L_GLB_BW.c lines 3587 and 3590):
 *   C_SC_VehShfSpd_T1to2_Norm = 12 km/h, C_SC_VehShfSpd_T2to1_Norm = 5 km/h.
 * Gen 1 slope-mode values (T1to2_Slope = 25, T2to1_Slope = 8, lines 3588/3591) are
 * wired into calc_slope_shift_speeds() via grade_est_pct (pending vehicle calibration). */
#define VCU_SHIFT_UP_SPEED_KMH         (12.0f)
#define VCU_SHIFT_DOWN_SPEED_KMH       (5.0f) /* Normal-mode 2->1 downshift speed, km/h (Gen 1) */
#define VCU_SHIFT_UP_SPEED_SLOPE_KMH   (25.0f) /* Gen 1 slope value, pending vehicle cal */
#define VCU_SHIFT_DOWN_SPEED_SLOPE_KMH (8.0f)  /* Gen 1 slope value, pending vehicle cal */
#define VCU_SHIFT_PHASE_TIMEOUT_MS     (1500U) /* Timeout for one 2-gear shift phase, ms */
#define VCU_SHIFT_TIMEOUT_RETRY_BLOCK_MS (200U) /* Lets the 2-gear restore ramp (~40 ms) finish */

typedef enum {
    VCU_2G_PHASE_IDLE = 0U,
    VCU_2G_PHASE_TORQUE_CUT,
    VCU_2G_PHASE_NEUTRAL,
    VCU_2G_PHASE_SPEED_SYNC,
    VCU_2G_PHASE_ENGAGE,
    VCU_2G_PHASE_TORQUE_RESTORE
} vcu_2gear_phase_t;

typedef struct {
    bool       key_on;
    bool       hv_ready;
    bool       brake_valid;
    float      veh_speed_kmh;
    float      demanded_wheel_trq_nm;
    float      motor_2g_speed_rpm;
    vcu_gear_t driver_gear_req;
    uint8_t    tcu_actual_gear;     /* TCU1: 0=N, 1=Low(63.849), 2=High(16.566) */
    uint8_t    tcu2_actual_gear;    /* TCU2: same coding; both TCUs drive up/down decisions */
    bool       tcu2_gear_valid;     /* False until a TCU2 gear frame was received: use TCU1 only */
    bool       tcu_torque_cut_req;
    float      grade_pct;           /* Road grade % (+ uphill, - downhill); active when grade_valid */
    bool       grade_valid;
    uint8_t    motor_active_mask; /* Bitmask bit0=M1..bit3=M4 (0 -> 0x0F default) */
} vcu_shift_in_t;

typedef struct {
    vcu_gear_t        logic_gear;
    uint8_t           tcu_target_gear_cmd;
    uint8_t           change_gear_sts;       /* 0=OK, 4=NotReady */
    bool              shift_in_progress;
    bool              shift_denied;
    bool              two_gear_torque_cut;   /* Cut request; MCU ctrl ramps the 2-gear share out/in */
    /* torque_fill_req_nm removed: it was never consumed. The fill is computed by
     * vcu_mcu_ctrl from the ramped per-motor 2-gear share, within motor limits. */
    float             target_sync_rpm;
    vcu_2gear_phase_t phase;
    bool              shift_restore_hold;    /* Retry block after a stage timeout: 2-gear restore ramp running */
    float             active_up_speed_kmh;   /* Slope-adjusted 1->2 upshift speed threshold */
    float             active_down_speed_kmh; /* Slope-adjusted 2->1 downshift speed threshold */
    bool              slope_shift_active;    /* True when slope-dependent shift schedule is active */
    bool              upshift_inhibited_steep; /* True when steep uphill (>=10%) inhibits 1->2 upshift */
} vcu_shift_out_t;

typedef struct {
    vcu_gear_t        logic_gear;
    uint8_t           target_2gear;
    vcu_2gear_phase_t phase;
    uint16_t          hold_ms;
    uint16_t          phase_ms;
    vcu_gear_t        pending_gear_req;
    uint16_t          retry_block_ms;   /* After a stage timeout, hold off restarting the shift */
} vcu_shift_ctx_t;

/**
 * @brief Initialise a shift context: logical gear N, target 2-speed gear 1, idle phase, timers cleared.
 * @param ctx  Shift context (NULL ignored).
 */
void vcu_shift_ctx_init(vcu_shift_ctx_t *ctx);
/**
 * @brief 10 ms gear and shift logic: Ready drop returns to N at low speed; N/D/R requests are accepted
 *        after the 200 ms hold and only when conditions allow (reports change-gear status); 2-speed TCU
 *        shift coordination with slope-dependent shift speeds, torque cut during shift and restore.
 * @param ctx  Shift context.
 * @param in  Gear request, speed, brake, Ready, TCU feedback, grade.
 * @param out  Logical gear, TCU target gear, phase, torque-cut request.
 */
void vcu_shift_ctx_step_10ms(vcu_shift_ctx_t *ctx, const vcu_shift_in_t *in, vcu_shift_out_t *out);

/**
 * @brief Initialise the default shift context.
 */
void vcu_shift_init(void);
/**
 * @brief Run the 10 ms shift logic on the default shift context.
 * @param in  Shift inputs.
 * @param out  Shift outputs.
 */
void vcu_shift_step_10ms(const vcu_shift_in_t *in, vcu_shift_out_t *out);

#endif /* VCU_SHIFT_TCU_H */
