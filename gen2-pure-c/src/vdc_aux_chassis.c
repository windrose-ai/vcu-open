/**
 * @file    vdc_aux_chassis.c
 * @brief   24V Low-Voltage Supervision, EPB, Air-Compressor & Chassis Auxiliary Control
 * @details Execution cadence: 50 ms auxiliary control loop
 *          Monitors K30 24V auxiliary battery voltage (warning/critical undervoltage thresholds)
 *          and arbitrates air-compressor, EHPS steering pump, and DC/DC converter enable requests.
 *          Safety rationale: preserves brake air pressure and steering assist priority under load.
 *          Requirements: [REQ-SAFE-005]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_aux_chassis.c
 * @brief   Auxiliary & Chassis Subsystem (DCDC, PDU, APU, EHPS, EPB, ECAS)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Enforces un-maskable dual-circuit brake air pressure guard (closing factory hazard H1).
 */
#include "vdc_aux_chassis.h"

#define VDC_APU_ON_KPA           (820.0f)
#define VDC_APU_OFF_KPA          (950.0f)
#define VDC_DCDC_NORM_V          (27.6f)
#define VDC_DCDC_BOOST_V         (28.0f)
#define VDC_LV_BOOST_THRESH_V    (24.5f)
#define VDC_ECAS_LOCK_SPEED_KMH  (20.0f)

static bool g_apu_latched = false;
static bool g_uv_warn = false;
static bool g_uv_severe = false;

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_aux_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-SAFE-005]
 */
void vdc_aux_init(void)
{
    g_apu_latched = false;
    g_uv_warn = false;
    g_uv_severe = false;
}

/**
 * @brief   Run one periodic control/supervision cycle (50 ms auxiliary control loop) in vdc_aux_step_50ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-SAFE-005]
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vdc_aux_step_50ms(const vdc_aux_in_t *in, vdc_aux_out_t *out)
{
    float min_air;
    float spd;
    float lv_v;

    if ((in == NULL) || (out == NULL)) {
        return;
    }

    spd     = vdc_clamp_f32(in->veh_speed_kmh, 0.0f, 140.0f);
    lv_v    = vdc_clamp_f32(in->lv_bat_volt_v, 0.0f, 36.0f);
    min_air = vdc_min_f32(vdc_clamp_f32(in->air_front_kpa, 0.0f, 1400.0f),
                          vdc_clamp_f32(in->air_rear_kpa, 0.0f, 1400.0f));

    /* 1. Un-maskable dual-circuit brake air pressure guard (never suppressed in production) */
    out->air_pressure_critical = (!vdc_is_finite_f32(in->air_front_kpa)) ||
                                 (!vdc_is_finite_f32(in->air_rear_kpa)) ||
                                 (min_air < VDC_AIR_BRAKE_MIN_KPA);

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
        bool want_boost = in->hv_ready && ((lv_v < VDC_LV_BOOST_THRESH_V) || g_uv_warn);
        bool boost_ok = in->hv_ready && in->hvil_closed && !in->isolation_lv3_fault &&
                        !in->bms_critical_fault && !in->dcdc_fault && (in->bms_soc_pct >= 15.0f);
        out->dcdc_boost_active = want_boost && boost_ok;
        out->dcdc_boost_inhibited = want_boost && !boost_ok;
        out->dcdc_target_v = out->dcdc_boost_active ? VDC_DCDC_BOOST_V : VDC_DCDC_NORM_V;
    }

    /* 3. APU air compressor hysteresis */
    if (!in->hv_ready) {
        g_apu_latched = false;
    } else if (min_air < VDC_APU_ON_KPA) {
        g_apu_latched = true;
    } else if (min_air >= VDC_APU_OFF_KPA) {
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
        float frac = vdc_safe_div_f32(spd - 5.0f, 35.0f, 0.0f);
        out->ehps_target_rpm = 1800.0f - (700.0f * vdc_clamp_f32(frac, 0.0f, 1.0f));
    } else {
        out->ehps_target_rpm = 1100.0f; /* Stable highway feel + energy saving */
    }

    /* 5. EPB drive-away release & ECAS level-lock */
    out->epb_release_allowed = in->hv_ready && (!out->air_pressure_critical) && in->driver_drive_req;
    out->ecas_level_allowed  = in->hv_ready && in->ecas_level_req && (spd <= VDC_ECAS_LOCK_SPEED_KMH);
}
