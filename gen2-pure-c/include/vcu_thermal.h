/**
 * @file    vcu_thermal.h
 * @brief   Per-MCU-Brand, Battery, E-Axle & Cabin Thermal Management
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#ifndef VCU_THERMAL_H
#define VCU_THERMAL_H

#include "vcu_types.h"
#include "vcu_config.h"

#define VCU_THERMAL_MCU_COUNT (4U) /* Number of MCU thermal channels */

typedef struct {
    vcu_mcu_variant_t mcu_variant;                         /* Fallback single-variant field */
    vcu_mcu_brand_t   per_motor_brand[VCU_THERMAL_MCU_COUNT];
    float             per_motor_temp_c[VCU_THERMAL_MCU_COUNT];
    bool              use_per_motor_array;
    float             mcu_max_temp_c;
    float             bat_max_temp_c;
    float             bat_min_temp_c;
    float             ambient_temp_c;
    bool              hv_ready;
    bool              charging_active;
    uint8_t           motor_active_mask; /* Bitmask bit0=M1..bit3=M4 (0 -> 0x0F default) */
} vcu_thermal_in_t;

typedef struct {
    uint8_t mcu_pump_pwm_pct;
    uint8_t per_motor_pump_pwm[VCU_THERMAL_MCU_COUNT];
    uint8_t bat_pump_pwm_pct;
    uint8_t rad_fan_pwm_pct;
    bool    wptc_enable;
    bool    chiller_enable;
} vcu_thermal_out_t;

/**
 * @brief Clear the WPTC heating and chiller cooling latches.
 */
void vcu_thermal_init(void);
/**
 * @brief 100 ms thermal control: per-motor MCU pump PWM (maximum over active motors, output only when
 *        HV ready or charging); battery chiller on at max cell >= 35 degC, off <= 30 degC; WPTC heating
 *        on at min cell <= 5 degC while not cooling, off >= 12 degC; battery pump 40..100 % when cooling,
 *        55 % when heating, else 20 %; radiator fan from max MCU temperature (45..80 degC), at least
 *        60 % while cooling. All off when neither HV ready nor charging.
 * @param in  Temperatures, HV/charging state, brands.
 * @param out  Pump, fan, WPTC and chiller outputs.
 */
void vcu_thermal_step_100ms(const vcu_thermal_in_t *in, vcu_thermal_out_t *out);

#endif /* VCU_THERMAL_H */
