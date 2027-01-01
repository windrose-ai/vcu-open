/**
 * @file    vcu_safety_monitor.h
 * @brief   Independent EGAS Level 2 Torque Safety Monitor for Windrose Gen 2 VCU
 *
 * @details Implements an independent Level 2 functional-safety monitoring layer
 *          following the European heavy-duty commercial vehicle EGAS 3-layer
 *          architecture (ISO 26262-6 / ASIL-C/D design pattern):
 *            - Level 1 (Function): vcu_torque_arb + vcu_safety_mon + vcu_mcu_ctrl
 *            - Level 2 (Monitor):  vcu_safety_monitor (this module, separate state)
 *            - Level 3 (HW WDT):   TC297B hardware watchdog & lockstep core monitor
 *
 *          Requirements implemented:
 *            - REQ-SAFE-001: Independent dual-channel accelerator pedal plausibility
 *            - REQ-SAFE-002: Unconditional brake-override (BOA) supervision
 *            - REQ-SAFE-003: Speed / gear / direction / HV physical torque envelope
 *            - REQ-SAFE-004: Single-motor fault derating & 1-cycle (10 ms) zero-torque cut
 *
 *          All normal valid driving requests pass unmodified (zero change to
 *          Gen 1 / v2026.12.31.8 SIL torque curves). Any injected or latent
 *          Level 1 violation is caught and clamped to safe 0 Nm within 1 cycle (10 ms).
 *
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
 */
#ifndef VCU_SAFETY_MONITOR_H
#define VCU_SAFETY_MONITOR_H

#include "vcu_types.h"
#include "vcu_config.h"
#include "vcu_brand_cfg.h"

/* ---- Level 2 independent physical safety envelope thresholds ---- */
/** Maximum allowable dual-channel pedal cross-channel divergence (%) [REQ-SAFE-001] */
#define VCU_L2_PEDAL_DIFF_MAX_PCT          (12.0f)
/** Pedal out-of-range lower bound (%) [REQ-SAFE-001] */
#define VCU_L2_PEDAL_MIN_VALID_PCT         (-2.0f)
/** Pedal out-of-range upper bound (%) [REQ-SAFE-001] */
#define VCU_L2_PEDAL_MAX_VALID_PCT         (105.0f)
/** Dual-channel mismatch debounce time (ms) [REQ-SAFE-001] */
#define VCU_L2_PEDAL_DEBOUNCE_MS           (30U)

/** Brake-override accelerator threshold (%) [REQ-SAFE-002] */
#define VCU_L2_BOA_PEDAL_THRESH_PCT        (2.0f)
/** Brake pedal analog threshold (%) [REQ-SAFE-002] */
#define VCU_L2_BOA_BRAKE_PEDAL_PCT         (5.0f)
/** Speed above which any positive drive torque under brake is illegal (km/h) [REQ-SAFE-002] */
#define VCU_L2_BOA_CREEP_SPEED_MAX_KMH     (5.0f)
/** Max creep handover torque permitted below 5 km/h with pedal released (Nm wheel) [REQ-SAFE-002] */
#define VCU_L2_BOA_CREEP_MAX_WHEEL_NM      (VCU_CREEP_ABS_MAX_WHEEL_NM + 500.0f)

/** Absolute physical 4-motor wheel drive torque ceiling (Nm wheel) [REQ-SAFE-003] */
#define VCU_L2_ABS_MAX_WHEEL_TRQ_NM        (36000.0f)
/** Absolute physical wheel regen torque ceiling (Nm wheel) [REQ-SAFE-003] */
#define VCU_L2_ABS_MAX_REGEN_WHEEL_NM      (VCU_REGEN_MAX_TRQ_WHEEL_NM + 1000.0f)
/** Reverse speed overspeed margin above nominal cap (km/h) [REQ-SAFE-003] */
#define VCU_L2_REV_OVERSPEED_MARGIN_KMH    (3.0f)
/** Forward speed overspeed margin above configured Vmax (km/h) [REQ-SAFE-003] */
#define VCU_L2_FWD_OVERSPEED_MARGIN_KMH    (5.0f)
/** Zero-torque tolerance (Nm wheel) for floating-point rounding [REQ-SAFE-003] */
#define VCU_L2_ZERO_TRQ_EPS_NM             (0.5f)

/* ---- Level 2 violation bitmask flags ---- */
#define VCU_L2_VIOL_NONE                   (0x0000U)
#define VCU_L2_VIOL_PEDAL_PLAUS            (0x0001U) /**< REQ-SAFE-001: Dual-channel pedal fault */
#define VCU_L2_VIOL_BRAKE_OVERRIDE         (0x0002U) /**< REQ-SAFE-002: Positive drive under brake */
#define VCU_L2_VIOL_GEAR_N_TRQ             (0x0004U) /**< REQ-SAFE-003: Non-zero torque in Neutral */
#define VCU_L2_VIOL_SPEED_ENV              (0x0008U) /**< REQ-SAFE-003: Overspeed torque request */
#define VCU_L2_VIOL_TRQ_ENV                (0x0010U) /**< REQ-SAFE-003: Physical torque envelope exceeded */
#define VCU_L2_VIOL_HV_INTERLOCK           (0x0020U) /**< REQ-SAFE-003: Torque without HV/HVIL or gun plugged */
#define VCU_L2_VIOL_MOTOR_DERATE           (0x0040U) /**< REQ-SAFE-004: Exceeds healthy-motor derated ceiling */
#define VCU_L2_VIOL_NAN_INF                (0x0080U) /**< REQ-SAFE-003: NaN or Inf in L1 torque output */

/** Independent Level 2 monitor inputs (sampled each 10 ms cycle). */
typedef struct {
    /* Level 1 proposed torque outputs */
    float      l1_drive_trq_nm;       /**< Proposed L1 wheel drive torque (Nm wheel) */
    float      l1_regen_trq_nm;       /**< Proposed L1 wheel regen torque magnitude (Nm wheel) */

    /* Independent driver & sensor inputs */
    bool       pedal_dual_ch_valid;   /**< True when raw dual-channel pedal % inputs are valid */
    float      pedal_ch1_pct;         /**< Raw accelerator channel 1 (%) */
    float      pedal_ch2_pct;         /**< Raw accelerator channel 2 (%) */
    float      pedal_pct;             /**< Validated accelerator demand (%) */
    bool       brake_sw_active;       /**< Digital brake switch or EBS brake active */
    float      brake_pedal_pct;       /**< Analog EBS brake pedal (%) */

    /* Independent vehicle state inputs */
    vcu_gear_t logic_gear;            /**< Active logical gear (N/D/R) */
    float      veh_speed_kmh;         /**< Vehicle speed magnitude (km/h) */
    float      max_speed_limit_kmh;   /**< Configured forward Vmax (km/h, 0 = default 90 km/h) */
    bool       hv_ready;              /**< HV bus precharged and ready */
    bool       hvil_closed;           /**< High-voltage interlock loop closed */
    bool       chg_gun_connected;     /**< Charging gun plugged in (drive-away interlock) */

    /* Independent motor health inputs (REQ-SAFE-004) */
    bool       motor_status_valid;    /**< True when motor online/fault arrays are populated */
    uint8_t    motor_active_mask;     /**< Configured active motor bitmask (bits 0..3) */
    bool       motor_online[VCU_MCU_COUNT];
    bool       motor_fault[VCU_MCU_COUNT];
    bool       cut_on_derate_violation; /**< True: zero-cut if L1 exceeds derated cap; False: clamp */

    uint16_t   dt_ms;                 /**< Cycle period (ms, nominally 10 ms) */
} vcu_l2_mon_in_t;

/** Independent Level 2 monitor outputs. */
typedef struct {
    float      safe_drive_trq_nm;     /**< Supervised safe wheel drive torque (Nm wheel) */
    float      safe_regen_trq_nm;     /**< Supervised safe wheel regen torque (Nm wheel) */
    float      allowed_max_drive_nm;  /**< Computed L2 physical wheel drive ceiling (Nm wheel) */
    uint16_t   violation_mask;        /**< Active VCU_L2_VIOL_* bitmask this cycle */
    uint8_t    healthy_motor_count;   /**< Healthy online motors counted by L2 */
    uint8_t    active_motor_count;    /**< Configured active motors counted by L2 */
    bool       l2_fault_active;       /**< True if any L2 violation triggered this cycle */
    bool       force_zero_torque;     /**< True when L2 commands immediate 0 Nm cut */
    bool       derate_clamped;        /**< True when L2 clamped torque to healthy-motor ceiling */
} vcu_l2_mon_out_t;

/** Independent Level 2 monitor persistent state (separate from L1 contexts). */
typedef struct {
    uint16_t   pedal_mismatch_ms;     /**< Debounce accumulator for dual-channel divergence */
    uint16_t   last_violation_mask;   /**< Most recent non-zero violation bitmask */
    uint32_t   total_violation_count; /**< Cumulative count of L2 intervention cycles */
    uint32_t   step_count;            /**< Total 10 ms supervision cycles executed */
} vcu_l2_mon_ctx_t;

/**
 * @brief Initialize the independent EGAS Level 2 torque safety monitor.
 * @param ctx  Pointer to L2 monitor persistent context.
 */
void vcu_l2_mon_init(vcu_l2_mon_ctx_t *ctx);

/**
 * @brief 10 ms independent EGAS Level 2 torque monitor: NaN/Inf guard, independent pedal plausibility,
 *        brake override, speed/gear/HV envelopes and torque limits; on violation cuts drive and regen
 *        torque to 0 within the same 10 ms cycle.
 * @param ctx  L2 context.
 * @param in  L2 inputs (Level 1 outputs and vehicle state).
 * @param out  Supervised torque outputs and violation flags.
 */
void vcu_l2_mon_step_10ms(vcu_l2_mon_ctx_t *ctx,
                          const vcu_l2_mon_in_t *in,
                          vcu_l2_mon_out_t *out);

/**
 * @brief Post-allocation verification that summed per-motor wheel torque commands
 *        respect the Level 2 physical ceiling (REQ-SAFE-004 defense in depth).
 * @param allowed_max_nm   L2 allowed wheel drive torque ceiling (Nm wheel).
 * @param motor_wheel_nm   Array of per-motor commanded wheel torques (Nm wheel).
 * @param motor_count      Number of motors (VCU_MCU_COUNT).
 * @return true if within L2 envelope; false if violated (caller must cut to 0 Nm).
 */
bool vcu_l2_mon_verify_motor_sum(float allowed_max_nm,
                                 const float *motor_wheel_nm,
                                 uint32_t motor_count);

#endif /* VCU_SAFETY_MONITOR_H */
