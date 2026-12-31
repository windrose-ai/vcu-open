/**
 * @file    vcu_safety_mon.h
 * @brief   Windrose VCU Gen 2 Safety Monitor (Pedal, BOA, CAN WDG, 5-Level Faults)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Unmasked safety-critical diagnostics closing factory audit hazards H1-H5.
 */
#ifndef VCU_SAFETY_MON_H
#define VCU_SAFETY_MON_H

#include "vcu_types.h"
#include "vcu_config.h"

/* Fault bitmask flags (unmaskable in production build) */
#define VCU_FLT_PEDAL_AD1_OOR      (1UL << 0U)
#define VCU_FLT_PEDAL_AD2_OOR      (1UL << 1U)
#define VCU_FLT_PEDAL_PLAUS_DIFF   (1UL << 2U)
#define VCU_FLT_PEDAL_BOTH_FAIL    (1UL << 3U)
#define VCU_FLT_BOA_ACTIVE         (1UL << 4U)
#define VCU_FLT_CAN_BMS_TIMEOUT    (1UL << 5U)
#define VCU_FLT_CAN_MCU_TIMEOUT    (1UL << 6U)
#define VCU_FLT_CAN_EBS_TIMEOUT    (1UL << 7U)
#define VCU_FLT_CAN_TCU_TIMEOUT    (1UL << 8U)
#define VCU_FLT_HVIL_OPEN          (1UL << 9U)
#define VCU_FLT_ISOLATION_LV3      (1UL << 10U)
#define VCU_FLT_AIR_BRAKE_LOW      (1UL << 11U)
#define VCU_FLT_BMS_CRITICAL       (1UL << 12U)
#define VCU_FLT_MCU_OVERTEMP       (1UL << 13U)

typedef struct {
    float    pedal_ad1_mv;
    float    pedal_ad2_mv;
    bool     brake_sw1;
    bool     brake_sw2;
    bool     ebs_brake_active;
    bool     bms_rx_fresh;
    bool     mcu_rx_fresh;
    bool     ebs_rx_fresh;
    bool     tcu_rx_fresh;
    bool     hvil_closed;
    bool     isolation_lv3_fault;
    bool     bms_critical_fault;
    float    air_brake_front_kpa;
    float    air_brake_rear_kpa;
    float    mcu_max_temp_c;
    vcu_mcu_variant_t mcu_variant;
    bool     use_per_motor_array;
    uint8_t  motor_active_mask;
    float    per_motor_temp_c[4];
    vcu_mcu_brand_t per_motor_brand[4];
} vcu_safety_in_t;

typedef struct {
    float             validated_pedal_pct; /* 0..100, forced 0 on pedal fault or BOA */
    bool              brake_valid;
    bool              boa_latched;
    uint32_t          fault_mask;
    vcu_fault_level_t fault_level;
    float             torque_derate_factor; /* 0.0 .. 1.0 */
    bool              force_zero_torque;
    bool              request_emerg_hv_off;
} vcu_safety_out_t;

typedef struct {
    uint16_t pedal_diff_ms;
    uint16_t boa_ms;
    uint16_t bms_wdg_ms;
    uint16_t mcu_wdg_ms;
    uint16_t ebs_wdg_ms;
    uint16_t tcu_wdg_ms;
    bool     boa_latched;
    bool     pedal_fault_latched;
    float    derate_applied;        /* Rate-limited fault derate factor (Gen 2 smoothness) */
} vcu_safety_state_t;

void vcu_safety_init(vcu_safety_state_t *st);
void vcu_safety_step(vcu_safety_state_t *st, const vcu_safety_in_t *in,
                     uint16_t dt_ms, vcu_safety_out_t *out);

#endif /* VCU_SAFETY_MON_H */
