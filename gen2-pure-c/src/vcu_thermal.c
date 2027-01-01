/**
 * @file    vcu_thermal.c
 * @brief   Battery, Inverter (MCU), and Cabin WPTC Thermal Management Controller
 * @details Execution cadence: 100 ms closed-loop thermal control
 *          Computes cooling pump PWM duty, radiator fan requests, compressor/chiller setpoints,
 *          and WPTC cabin/battery heater enablement based on CMU cell and MCU coolant temperatures.
 *          Safety rationale: fails safe to maximum cooling pump/fan duty on sensor out-of-range.
 *          Requirements: [REQ-SAFE-006]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_thermal.c
 * @brief   Per-MCU-Brand, Battery & WPTC/Pump/Fan Thermal Management
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements Grebo-only per-motor pump PWM (non-Grebo uses the UNKNOWN fail-safe envelope),
 * battery chiller/cooling hysteresis, WPTC heating hysteresis, and radiator fan PWM.
 */
#include "vcu_thermal.h"

static bool g_wptc_latched    = false;
static bool g_chiller_latched = false;

/**
 * @brief Compute one motor's cooling pump PWM (%) from temperature and brand: Esprin legacy 60 % below
 *        40 degC and 90 % from 40 degC; other brands minimum below 35 degC, linear to maximum at
 *        pump_full_temp_c; non-finite temperature gives the maximum (fail-safe cooling).
 * @param temp_c  Temperature in degC.
 * @param brand  MCU brand.
 * @return Pump PWM in %.
 */
static uint8_t calc_brand_pump_pwm(float temp_c, vcu_mcu_brand_t brand)
{
    vcu_mcu_profile_t prof = vcu_get_mcu_profile(brand);
    float frac;
    float pwm;

    if (brand == VCU_MCU_BRAND_ESPRIN_LEGACY_HD) {
        if (!vcu_is_finite_f32(temp_c)) {
            return 90U;
        }
        return (temp_c >= 40.0f) ? 90U : 60U;
    }
    if (!vcu_is_finite_f32(temp_c)) {
        return prof.pump_pwm_max_pct;
    }
    if (temp_c <= 35.0f) {
        return prof.pump_pwm_min_pct;
    }
    if (temp_c >= prof.pump_full_temp_c) {
        return prof.pump_pwm_max_pct;
    }
    frac = vcu_safe_div_f32(temp_c - 35.0f, prof.pump_full_temp_c - 35.0f, 1.0f);
    pwm  = (float)prof.pump_pwm_min_pct +
           frac * (float)(prof.pump_pwm_max_pct - prof.pump_pwm_min_pct);
    return (uint8_t)vcu_clamp_f32(pwm, (float)prof.pump_pwm_min_pct, (float)prof.pump_pwm_max_pct);
}

/**
 * @brief Clear the WPTC heating and chiller cooling latches.
 */
void vcu_thermal_init(void)
{
    g_wptc_latched    = false;
    g_chiller_latched = false;
}

/**
 * @brief 100 ms thermal control: per-motor MCU pump PWM (maximum over active motors, output only when
 *        HV ready or charging); battery chiller on at max cell >= 35 degC, off <= 30 degC; WPTC heating
 *        on at min cell <= 5 degC while not cooling, off >= 12 degC; battery pump 40..100 % when cooling,
 *        55 % when heating, else 20 %; radiator fan from max MCU temperature (45..80 degC), at least
 *        60 % while cooling. All off when neither HV ready nor charging.
 * @param in  Temperatures, HV/charging state, brands.
 * @param out  Pump, fan, WPTC and chiller outputs.
 */
void vcu_thermal_step_100ms(const vcu_thermal_in_t *in, vcu_thermal_out_t *out)
{
    uint32_t i;
    uint8_t  max_mcu_pump = 0U;
    float    max_mcu_temp = -40.0f;
    float    bat_max_c;
    float    bat_min_c;
    float    fan_frac;

    if ((in == NULL) || (out == NULL)) {
        return;
    }

    bat_max_c = vcu_clamp_f32(in->bat_max_temp_c, -40.0f, 120.0f);
    bat_min_c = vcu_clamp_f32(in->bat_min_temp_c, -40.0f, 120.0f);

    /* 1. Per-MCU-brand cooling pump arbitration (respects motor_active_mask) */
    if (in->use_per_motor_array) {
        uint8_t active_mask = (in->motor_active_mask != 0U) ? (uint8_t)(in->motor_active_mask & 0x0FU) : 0x0FU;
        for (i = 0U; i < VCU_THERMAL_MCU_COUNT; i++) {
            uint8_t p;
            if ((active_mask & (1U << i)) == 0U) {
                out->per_motor_pump_pwm[i] = 0U;
                continue;
            }
            p = calc_brand_pump_pwm(in->per_motor_temp_c[i], in->per_motor_brand[i]);
            out->per_motor_pump_pwm[i] = p;
            if (p > max_mcu_pump) {
                max_mcu_pump = p;
            }
            if (vcu_is_finite_f32(in->per_motor_temp_c[i]) && (in->per_motor_temp_c[i] > max_mcu_temp)) {
                max_mcu_temp = in->per_motor_temp_c[i];
            }
        }
    } else {
        max_mcu_pump = calc_brand_pump_pwm(in->mcu_max_temp_c, in->mcu_variant);
        max_mcu_temp = vcu_clamp_f32(in->mcu_max_temp_c, -40.0f, 150.0f);
        for (i = 0U; i < VCU_THERMAL_MCU_COUNT; i++) {
            out->per_motor_pump_pwm[i] = max_mcu_pump;
        }
    }
    out->mcu_pump_pwm_pct = (in->hv_ready || in->charging_active) ? max_mcu_pump : 0U;

    /* 2. Battery cooling (chiller) & heating (WPTC) hysteresis */
    if (!(in->hv_ready || in->charging_active)) {
        g_chiller_latched     = false;
        g_wptc_latched        = false;
        out->bat_pump_pwm_pct = 0U;
        out->chiller_enable   = false;
        out->wptc_enable      = false;
        out->rad_fan_pwm_pct  = 0U;
        return;
    }

    if (bat_max_c >= 35.0f) {
        g_chiller_latched = true;
    } else if (bat_max_c <= 30.0f) {
        g_chiller_latched = false;
    }

    if ((bat_min_c <= 5.0f) && !g_chiller_latched) {
        g_wptc_latched = true;
    } else if (bat_min_c >= 12.0f) {
        g_wptc_latched = false;
    }

    out->chiller_enable = g_chiller_latched;
    out->wptc_enable    = g_wptc_latched;

    /* Battery loop pump PWM */
    if (g_chiller_latched) {
        float c_frac = vcu_safe_div_f32(bat_max_c - 30.0f, 15.0f, 1.0f);
        out->bat_pump_pwm_pct = (uint8_t)vcu_clamp_f32(40.0f + (60.0f * c_frac), 40.0f, 100.0f);
    } else if (g_wptc_latched) {
        out->bat_pump_pwm_pct = 55U;
    } else {
        out->bat_pump_pwm_pct = 20U;
    }

    /* 3. Radiator fan PWM arbitration (max of MCU demand and chiller demand) */
    fan_frac = vcu_safe_div_f32(max_mcu_temp - 45.0f, 35.0f, 0.0f);
    out->rad_fan_pwm_pct = (uint8_t)vcu_clamp_f32(fan_frac * 100.0f, 0.0f, 100.0f);
    if (g_chiller_latched && (out->rad_fan_pwm_pct < 60U)) {
        out->rad_fan_pwm_pct = 60U;
    }
}
