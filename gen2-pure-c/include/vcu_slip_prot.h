/**
 * @file    vcu_slip_prot.h
 * @brief   Windrose VCU Gen 2 - reduce-only per-motor drive slip protection (v2026.12.31.4)
 *
 * Why this module exists
 * ----------------------
 * Tire-wear analysis of real CAN data (truck 皖A23580D, WH11-EP2-5, dual-motor, mid-axle
 * MCU1 HVIL fault) showed that all drive torque went to the rear motor MCU4, the rear axle
 * really slipped (MCU1 333 -> 448 rpm while MCU4 335 -> 1,239.5 rpm) and the VCU kept
 * ramping torque 292 -> 485 Nm during the slip.
 *
 * Gen 1 V01.01.03L does have an inter-axle slip torque-zero function, but it is masked:
 *   - slip detect: |mid-axle speed - rear speed| >= MidBridge_slip_Veh_val = 5.0 km/h
 *     (WH11_12_15_VDC_V1_1_03L_GLB_BW.c line 3901, comparison line 145883)
 *   - only below SlipStop_VehSpd_flg_val = 25 km/h (line 4090, check line 145825)
 *   - held MidCtrl_time_val = 1.2 s (line 3902, state machine lines 145884-145905)
 *   - output forced to 0 when the flag is set (lines 146229 ff.)
 *   - BUT bridge_Zeroflag = 1 (line 6289) forces the flag to 0 (lines 146229/146376/146495),
 *     so Gen 1 never actually cuts torque on inter-axle slip; it relies on EBS ASR
 *     (ASR_Accpedal_Limt = 5 %, line 5855).
 *
 * Gen 2 therefore adds its own REDUCE-ONLY protection, using the Gen 1 thresholds:
 *   - Only a slipping motor's own drive command is reduced. No other motor is ever
 *     increased, so no motor can exceed its existing <= Gen 1 limit.
 *   - Only drive torque (command in the selected driving direction) is touched.
 *     Regen, braking and ABS are not modified.
 */
#ifndef VCU_SLIP_PROT_H
#define VCU_SLIP_PROT_H

#include "vcu_types.h"
#include "vcu_mcu_ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Per-motor slip protection state (one instance per vehicle, lives in vcu_main). */
typedef struct {
    bool     active[VCU_MCU_COUNT];        /**< Slip flag (incl. hold) per motor */
    uint16_t hold_ms[VCU_MCU_COUNT];       /**< Time since slip flag was set (ms) */
    bool     recovering[VCU_MCU_COUNT];    /**< True while ramping back after the hold */
    float    limit_wheel_nm[VCU_MCU_COUNT];/**< Magnitude ceiling during recovery (wheel Nm) */
    float    prev_drive_wheel_nm[VCU_MCU_COUNT]; /**< Last applied drive magnitude (wheel Nm) */
    float    slip_excess_kmh[VCU_MCU_COUNT];     /**< Last measured excess over reference (km/h) */
    float    ref_kmh;                      /**< Last reference speed (km/h) */
    bool     ref_from_ebs;                 /**< True when reference is EBS front axle speed */
} vcu_slip_prot_ctx_t;

/** Inputs for one 10 ms step. */
typedef struct {
    vcu_gear_t gear;                       /**< Logic gear: only D and R are protected */
    float    motor_speed_rpm[VCU_MCU_COUNT]; /**< Signed MCU feedback speed */
    uint8_t  motor_gear[VCU_MCU_COUNT];    /**< 2-gear motors: 1 = low, 2 = high */
    bool     motor_online[VCU_MCU_COUNT];  /**< MCU feedback online */
    uint8_t  motor_active_mask;            /**< Configured / healthy active motors */
    float    ebs_front_kmh;                /**< EBS EBC2 front axle speed (km/h, magnitude) */
    bool     ebs_fresh;                    /**< EBS EBC2 received recently */
    float    tire_radius_m;                /**< Dynamic tire radius */
    bool     shift_in_progress;            /**< 2-gear shift active: motor speed sync is not wheel slip */
    float    dt_s;                         /**< Step time (s), normally 0.01 */
} vcu_slip_prot_in_t;

/**
 * @brief Clear the per-motor slip protection context.
 * @param ctx  Context (NULL ignored).
 */
void vcu_slip_prot_init(vcu_slip_prot_ctx_t *ctx);

/**
 * @brief 10 ms reduce-only per-motor drive slip protection: wheel speed from motor rpm and ratio;
 *        reference = fresh EBS front axle speed, else slowest of at least two online motors. Slip if
 *        reference < 25 km/h and excess >= 5 km/h, or relative criterion (excess >= 1.5 km/h and wheel
 *        >= 1.8 x reference). Slipping motor drive command set to 0 for at least 1.2 s, then recovers
 *        at 100 Nm/s shaft. Regen is not changed. Not newly detected during a 2-speed shift.
 * @param ctx  Context.
 * @param in  Motor speeds, gears, EBS speed, gear, mask.
 * @param cmd  Per-motor commands, modified in place.
 * @return Bitmask of motors with active slip flag.
 */
uint8_t vcu_slip_prot_step(vcu_slip_prot_ctx_t *ctx,
                           const vcu_slip_prot_in_t *in,
                           vcu_mcu_cmd_t cmd[VCU_MCU_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* VCU_SLIP_PROT_H */
