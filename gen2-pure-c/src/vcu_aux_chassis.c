/**
 * @file    vcu_aux_chassis.c
 * @brief   24V Low-Voltage Supervision, EPB, Air-Compressor & Chassis Auxiliary Control
 * @details Execution cadence: 50 ms auxiliary control loop
 *          Monitors K30 24V auxiliary battery voltage (warning/critical undervoltage thresholds)
 *          and arbitrates air-compressor, EHPS steering pump, and DC/DC converter enable requests.
 *          Safety rationale: preserves brake air pressure and steering assist priority under load.
 *          Requirements: [REQ-SAFE-005]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_aux_chassis.c
 * @brief   Auxiliary & Chassis Subsystem (DCDC, PDU, APU, EHPS, EPB, ECAS)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Enforces un-maskable dual-circuit brake air pressure guard (closing factory hazard H1).
 */
#include "vcu_aux_chassis.h"

#define VCU_APU_ON_KPA           (820.0f) /* Air compressor (APU) starts below this air pressure, kPa */
#define VCU_APU_OFF_KPA          (950.0f) /* Air compressor (APU) stops at or above this air pressure, kPa */
#define VCU_DCDC_NORM_V          (27.6f) /* DC/DC normal output setpoint, V */
#define VCU_DCDC_BOOST_V         (28.0f) /* DC/DC boost output setpoint, V */
#define VCU_LV_BOOST_THRESH_V    (24.5f) /* Low-voltage level below which DC/DC boost is requested, V */
#define VCU_ECAS_LOCK_SPEED_KMH  (20.0f) /* ECAS level adjustment allowed only at or below this speed, km/h */

static bool g_apu_latched = false;
static bool g_uv_warn = false;
static bool g_uv_severe = false;

/**
 * @brief Reset the auxiliary/chassis module latches: air-compressor (APU) request off, 24 V
 *        undervoltage warning and severe flags cleared.
 */
void vcu_aux_init(void)
{
    g_apu_latched = false;
    g_uv_warn = false;
    g_uv_severe = false;
}

/**
 * @brief 50 ms auxiliary step: un-maskable dual-circuit brake air-pressure guard (< VCU_AIR_BRAKE_MIN_KPA
 *        or non-finite = critical), 24 V undervoltage warning (< 23.5 V, clear >= 24.0 V) and severe
 *        (< 23.0 V, clear >= 23.5 V), DC/DC enable and boost to 28.0 V when LV < 24.5 V and boost is
 *        allowed (HVIL closed, no isolation/BMS/DC-DC fault, SOC >= 15%), APU hysteresis (on < 820 kPa,
 *        off >= 950 kPa), EHPS steering-pump speed map (1800 rpm below 5 km/h down to 1100 rpm above
 *        40 km/h), EPB drive-away release and ECAS levelling allowed only at <= 20 km/h.
 * @param in  Speed, air pressures, LV voltage, HV/HVIL/fault states (must be non-NULL).
 * @param out  Auxiliary enable and status outputs (must be non-NULL).
 */
void vcu_aux_step_50ms(const vcu_aux_in_t *in, vcu_aux_out_t *out)
{
    float min_air;
    float spd;
    float lv_v;

    if ((in == NULL) || (out == NULL)) {
        return;
    }

    spd     = vcu_clamp_f32(in->veh_speed_kmh, 0.0f, 140.0f);
    lv_v    = vcu_clamp_f32(in->lv_bat_volt_v, 0.0f, 36.0f);
    min_air = vcu_min_f32(vcu_clamp_f32(in->air_front_kpa, 0.0f, 1400.0f),
                          vcu_clamp_f32(in->air_rear_kpa, 0.0f, 1400.0f));

    /* 1. Un-maskable dual-circuit brake air pressure guard (never suppressed in production) */
    out->air_pressure_critical = (!vcu_is_finite_f32(in->air_front_kpa)) ||
                                 (!vcu_is_finite_f32(in->air_rear_kpa)) ||
                                 (min_air < VCU_AIR_BRAKE_MIN_KPA);

    /* 2. DCDC & PDU auxiliary HV power */
    if (lv_v < 23.5f) {
        g_uv_warn = true;
    } else if (lv_v >= 24.0f) {
        g_uv_warn = false;
    }
    if (lv_v < 23.0f) {
        g_uv_severe = true;
    } else if (lv_v >= 23.5f) {
        g_uv_severe = false;
    }
    out->lv_uv_warn = g_uv_warn;
    out->lv_uv_severe = g_uv_severe;

    out->dcdc_enable    = in->hv_ready && !in->dcdc_fault;
    out->pdu_aux_enable = in->hv_ready;
    {
        bool want_boost = in->hv_ready && ((lv_v < VCU_LV_BOOST_THRESH_V) || g_uv_warn);
        bool boost_ok = in->hv_ready && in->hvil_closed && !in->isolation_lv3_fault &&
                        !in->bms_critical_fault && !in->dcdc_fault && (in->bms_soc_pct >= 15.0f);
        out->dcdc_boost_active = want_boost && boost_ok;
        out->dcdc_boost_inhibited = want_boost && !boost_ok;
        out->dcdc_target_v = out->dcdc_boost_active ? VCU_DCDC_BOOST_V : VCU_DCDC_NORM_V;
    }

    /* 3. APU air compressor hysteresis */
    if (!in->hv_ready) {
        g_apu_latched = false;
    } else if (min_air < VCU_APU_ON_KPA) {
        g_apu_latched = true;
    } else if (min_air >= VCU_APU_OFF_KPA) {
        g_apu_latched = false;
    }
    out->apu_enable = g_apu_latched;

    /* 4. EHPS electro-hydraulic steering pump speed-dependent RPM map */
    out->ehps_enable = in->hv_ready;
    if (!in->hv_ready) {
        out->ehps_target_rpm = 0.0f;
    } else if (spd < 5.0f) {
        out->ehps_target_rpm = 1800.0f; /* Full low-speed maneuvering assist */
    } else if (spd < 40.0f) {
        float frac = vcu_safe_div_f32(spd - 5.0f, 35.0f, 0.0f);
        out->ehps_target_rpm = 1800.0f - (700.0f * vcu_clamp_f32(frac, 0.0f, 1.0f));
    } else {
        out->ehps_target_rpm = 1100.0f; /* Stable highway feel + energy saving */
    }

    /* 5. EPB drive-away release & ECAS level-lock */
    out->epb_release_allowed = in->hv_ready && (!out->air_pressure_critical) && in->driver_drive_req;
    out->ecas_level_allowed  = in->hv_ready && in->ecas_level_req && (spd <= VCU_ECAS_LOCK_SPEED_KMH);
}
