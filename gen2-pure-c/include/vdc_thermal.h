/**
 * @file    vdc_thermal.h
 * @brief   Per-MCU-Brand, Battery, E-Axle & Cabin Thermal Management
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#ifndef VDC_THERMAL_H
#define VDC_THERMAL_H

#include "vdc_types.h"
#include "vdc_config.h"

#define VDC_THERMAL_MCU_COUNT (4U)

typedef struct {
    vdc_mcu_variant_t mcu_variant;                         /* Fallback single-variant field */
    vdc_mcu_brand_t   per_motor_brand[VDC_THERMAL_MCU_COUNT];
    float             per_motor_temp_c[VDC_THERMAL_MCU_COUNT];
    bool              use_per_motor_array;
    float             mcu_max_temp_c;
    float             bat_max_temp_c;
    float             bat_min_temp_c;
    float             ambient_temp_c;
    bool              hv_ready;
    bool              charging_active;
    uint8_t           motor_active_mask; /* Bitmask bit0=M1..bit3=M4 (0 -> 0x0F default) */
} vdc_thermal_in_t;

typedef struct {
    uint8_t mcu_pump_pwm_pct;
    uint8_t per_motor_pump_pwm[VDC_THERMAL_MCU_COUNT];
    uint8_t bat_pump_pwm_pct;
    uint8_t rad_fan_pwm_pct;
    bool    wptc_enable;
    bool    chiller_enable;
} vdc_thermal_out_t;

void vdc_thermal_init(void);
void vdc_thermal_step_100ms(const vdc_thermal_in_t *in, vdc_thermal_out_t *out);

#endif /* VDC_THERMAL_H */
