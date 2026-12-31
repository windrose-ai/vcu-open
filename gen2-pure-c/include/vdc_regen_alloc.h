/**
 * @file    vdc_regen_alloc.h
 * @brief   Per-motor regen enable, ramp and redistribution (wheel-regen continuity)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Factory GLB gate (ASW ~148968-149155):
 * - MCU1 regen only if rxTCU1_CurrentGear == 2, rxTCU1_ShiftStatus not 1/2/3/4,
 *   and |motor speed| >= Renrecovery_Mot_Spd_limit_val (300 rpm).
 * - MCU4 same, gated by rxTCU2_CurrentGear / rxTCU2_ShiftStatus.
 * - MCU2 / MCU3 only |motor speed| >= 300 rpm.
 *
 * Rewrite: when a two-gear motor leaves or enters gear 2, ramp that motor and
 * redistribute the wheel regen onto motors still allowed, without exceeding
 * each motor's wheel-side limit. Inputs are decoded TCU gear, TCU shift status
 * and MCU motor speed only.
 */
#ifndef VDC_REGEN_ALLOC_H
#define VDC_REGEN_ALLOC_H

#include "vdc_types.h"
#include "vdc_mcu_ctrl.h"

#define VDC_REGEN_MOT_SPD_LIMIT_RPM (300.0f)

typedef enum {
    VDC_REGEN_WHY_ALLOWED = 0U,
    VDC_REGEN_WHY_NOT_GEAR2 = 1U,
    VDC_REGEN_WHY_SHIFTING = 2U,
    VDC_REGEN_WHY_SPD_LT_300 = 3U,
    VDC_REGEN_WHY_UNAVAILABLE = 4U,
    VDC_REGEN_WHY_REQ_ZERO = 5U
} vdc_regen_why_t;

typedef struct {
    uint8_t tcu1_current_gear;
    uint8_t tcu2_current_gear;
    uint8_t tcu1_shift_status;
    uint8_t tcu2_shift_status;
    float   motor_speed_rpm[VDC_MCU_COUNT];
    bool    motor_available[VDC_MCU_COUNT];
    float   motor_limit_wheel_nm[VDC_MCU_COUNT];
    float   request_wheel_nm; /* magnitude >= 0 */
    float   dt_s;
    uint8_t motor_active_mask; /* Bitmask bit0=M1..bit3=M4 (0 -> 0x0F default) */
} vdc_regen_alloc_in_t;

typedef struct {
    float   motor_wheel_nm[VDC_MCU_COUNT]; /* magnitude >= 0 */
    float   delivered_wheel_nm;
    bool    enabled[VDC_MCU_COUNT];
    uint8_t reason[VDC_MCU_COUNT];
} vdc_regen_alloc_out_t;

typedef struct {
    float   prev_motor_wheel_nm[VDC_MCU_COUNT];
    float   prev_delivered_nm;
    uint8_t prev_reason[VDC_MCU_COUNT];
    bool    reason_valid;
} vdc_regen_alloc_ctx_t;

void vdc_regen_alloc_init(vdc_regen_alloc_ctx_t *ctx);
void vdc_regen_alloc_step(vdc_regen_alloc_ctx_t *ctx,
                          const vdc_regen_alloc_in_t *in,
                          vdc_regen_alloc_out_t *out);

#endif /* VDC_REGEN_ALLOC_H */
