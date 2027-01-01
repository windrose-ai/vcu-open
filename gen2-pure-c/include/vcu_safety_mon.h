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
#define VCU_FLT_PEDAL_AD2_OOR      (1UL << 1U) /* Fault bit: accelerator sensor 2 out of range */
#define VCU_FLT_PEDAL_PLAUS_DIFF   (1UL << 2U) /* Fault bit: accelerator sensors disagree */
#define VCU_FLT_PEDAL_BOTH_FAIL    (1UL << 3U) /* Fault bit: both accelerator sensors failed */
#define VCU_FLT_BOA_ACTIVE         (1UL << 4U) /* Fault bit: brake override accelerator active */
#define VCU_FLT_CAN_BMS_TIMEOUT    (1UL << 5U) /* Fault bit: BMS CAN timeout */
#define VCU_FLT_CAN_MCU_TIMEOUT    (1UL << 6U) /* Fault bit: MCU CAN timeout */
#define VCU_FLT_CAN_EBS_TIMEOUT    (1UL << 7U) /* Fault bit: EBS CAN timeout */
#define VCU_FLT_CAN_TCU_TIMEOUT    (1UL << 8U) /* Fault bit: TCU CAN timeout */
#define VCU_FLT_HVIL_OPEN          (1UL << 9U) /* Fault bit: HVIL open */
#define VCU_FLT_ISOLATION_LV3      (1UL << 10U) /* Fault bit: HV isolation level 3 */
#define VCU_FLT_AIR_BRAKE_LOW      (1UL << 11U) /* Fault bit: air brake pressure low */
#define VCU_FLT_BMS_CRITICAL       (1UL << 12U) /* Fault bit: BMS critical fault */
#define VCU_FLT_MCU_OVERTEMP       (1UL << 13U) /* Fault bit: MCU over-temperature */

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

/**
 * @brief Initialise the Level 1 safety state: debounce timers cleared, BOA and pedal fault not latched,
 *        applied derate factor 1.0.
 * @param st  Safety state (NULL ignored).
 */
void vcu_safety_init(vcu_safety_state_t *st);
/**
 * @brief 10 ms Level 1 safety monitor: dual pedal range and plausibility (both failed or mismatch for
 *        the debounce time = L4, single channel = L3), brake override accelerator latch, CAN timeout
 *        watchdogs (BMS/MCU/EBS = L4, TCU = L3), HVIL open / isolation L3 / BMS critical = L5, low
 *        brake air pressure = L4, MCU over-temperature; maps the fault level to derate factor and
 *        force-zero, and rate-limits the applied derate (down 1.5/s, up 0.5/s).
 * @param st  Safety state.
 * @param in  Safety inputs.
 * @param dt_ms  Step in ms.
 * @param out  Validated pedal, fault level, derate and flags.
 */
void vcu_safety_step(vcu_safety_state_t *st, const vcu_safety_in_t *in,
                     uint16_t dt_ms, vcu_safety_out_t *out);

#endif /* VCU_SAFETY_MON_H */
