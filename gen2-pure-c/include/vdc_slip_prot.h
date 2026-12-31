/**
 * @file    vdc_slip_prot.h
 * @brief   Windrose VDC Gen 2 - reduce-only per-motor drive slip protection (v2026.12.31.4)
 *
 * Why this module exists
 * ----------------------
 * Tire-wear analysis of real CAN data (truck 皖A23580D, WH11-EP2-5, dual-motor, mid-axle
 * MCU1 HVIL fault) showed that all drive torque went to the rear motor MCU4, the rear axle
 * really slipped (MCU1 333 -> 448 rpm while MCU4 335 -> 1,239.5 rpm) and the VDC kept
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
#ifndef VDC_SLIP_PROT_H
#define VDC_SLIP_PROT_H

#include "vdc_types.h"
#include "vdc_mcu_ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Per-motor slip protection state (one instance per vehicle, lives in vdc_main). */
typedef struct {
    bool     active[VDC_MCU_COUNT];        /**< Slip flag (incl. hold) per motor */
    uint16_t hold_ms[VDC_MCU_COUNT];       /**< Time since slip flag was set (ms) */
    bool     recovering[VDC_MCU_COUNT];    /**< True while ramping back after the hold */
    float    limit_wheel_nm[VDC_MCU_COUNT];/**< Magnitude ceiling during recovery (wheel Nm) */
    float    prev_drive_wheel_nm[VDC_MCU_COUNT]; /**< Last applied drive magnitude (wheel Nm) */
    float    slip_excess_kmh[VDC_MCU_COUNT];     /**< Last measured excess over reference (km/h) */
    float    ref_kmh;                      /**< Last reference speed (km/h) */
    bool     ref_from_ebs;                 /**< True when reference is EBS front axle speed */
} vdc_slip_prot_ctx_t;

/** Inputs for one 10 ms step. */
typedef struct {
    vdc_gear_t gear;                       /**< Logic gear: only D and R are protected */
    float    motor_speed_rpm[VDC_MCU_COUNT]; /**< Signed MCU feedback speed */
    uint8_t  motor_gear[VDC_MCU_COUNT];    /**< 2-gear motors: 1 = low, 2 = high */
    bool     motor_online[VDC_MCU_COUNT];  /**< MCU feedback online */
    uint8_t  motor_active_mask;            /**< Configured / healthy active motors */
    float    ebs_front_kmh;                /**< EBS EBC2 front axle speed (km/h, magnitude) */
    bool     ebs_fresh;                    /**< EBS EBC2 received recently */
    float    tire_radius_m;                /**< Dynamic tire radius */
    bool     shift_in_progress;            /**< 2-gear shift active: motor speed sync is not wheel slip */
    float    dt_s;                         /**< Step time (s), normally 0.01 */
} vdc_slip_prot_in_t;

void vdc_slip_prot_init(vdc_slip_prot_ctx_t *ctx);

/**
 * @brief Apply reduce-only slip protection to the final per-motor commands.
 * @param cmd  Per-motor commands (wheel_trq_share_nm and torque_cmd_nm are reduced in place).
 * @return bitmask of motors whose slip flag is active after this step.
 */
uint8_t vdc_slip_prot_step(vdc_slip_prot_ctx_t *ctx,
                           const vdc_slip_prot_in_t *in,
                           vdc_mcu_cmd_t cmd[VDC_MCU_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* VDC_SLIP_PROT_H */
