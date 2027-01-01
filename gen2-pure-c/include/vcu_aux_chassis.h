/**
 * @file    vcu_aux_chassis.h
 * @brief   Auxiliary & Chassis Subsystem (DCDC, PDU, APU, EHPS, EPB, ECAS)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#ifndef VCU_AUX_CHASSIS_H
#define VCU_AUX_CHASSIS_H

#include "vcu_types.h"
#include "vcu_config.h"

typedef struct {
    bool  hv_ready;
    float veh_speed_kmh;
    float lv_bat_volt_v;
    float air_front_kpa;
    float air_rear_kpa;
    bool  epb_applied;
    bool  driver_drive_req;
    bool  ecas_level_req;
    bool  hvil_closed;
    bool  isolation_lv3_fault;
    bool  bms_critical_fault;
    bool  dcdc_fault;
    float bms_soc_pct;
} vcu_aux_in_t;

typedef struct {
    bool  dcdc_enable;
    float dcdc_target_v;
    bool  pdu_aux_enable;
    bool  apu_enable;
    bool  ehps_enable;
    float ehps_target_rpm;
    bool  epb_release_allowed;
    bool  ecas_level_allowed;
    bool  air_pressure_critical; /* Un-maskable dual-circuit brake air guard */
    bool  lv_uv_warn;
    bool  lv_uv_severe;
    bool  dcdc_boost_active;
    bool  dcdc_boost_inhibited;
} vcu_aux_out_t;

/**
 * @brief Reset the auxiliary/chassis module latches: air-compressor (APU) request off, 24 V
 *        undervoltage warning and severe flags cleared.
 */
void vcu_aux_init(void);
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
void vcu_aux_step_50ms(const vcu_aux_in_t *in, vcu_aux_out_t *out);

#endif /* VCU_AUX_CHASSIS_H */
