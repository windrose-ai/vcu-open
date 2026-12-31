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

void vcu_aux_init(void);
void vcu_aux_step_50ms(const vcu_aux_in_t *in, vcu_aux_out_t *out);

#endif /* VCU_AUX_CHASSIS_H */
