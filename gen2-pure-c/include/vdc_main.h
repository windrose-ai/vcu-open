/**
 * @file    vdc_main.h
 * @brief   Windrose VDC Gen 2 Top-Level 13-Task End-to-End ASW Integration Header
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#ifndef VDC_MAIN_H
#define VDC_MAIN_H

#include "vdc_types.h"
#include "vdc_sched.h"
#include "vdc_safety_mon.h"
#include "vdc_safety_monitor.h"
#include "vdc_power_hv.h"
#include "vdc_shift_tcu.h"
#include "vdc_torque_arb.h"
#include "vdc_mcu_ctrl.h"
#include "vdc_regen_alloc.h"
#include "vdc_brand_cfg.h"
#include "vdc_thermal.h"
#include "vdc_aux_chassis.h"
#include "vdc_diag_uds.h"
#include "vdc_charge_gun_detect.h"
#include "vdc_hal_io.h"
#include "vdc_can_if.h"
#include "vdc_can_codec.h"
#include "vdc_dc_charge.h"
#include "vdc_nvm_eeprom.h"
#include "vdc_adaptive_cfg.h"

typedef struct {
    vdc_sched_t        sched;
    vdc_can_rx_state_t can_rx;
    vdc_safety_state_t safety_st;
    vdc_safety_out_t   safety_out;
    vdc_l2_mon_ctx_t   l2_mon_ctx;
    vdc_l2_mon_out_t   l2_mon_out;
    vdc_hv_ctx_t       hv_ctx;
    vdc_hv_out_t       hv_out;
    vdc_shift_ctx_t    shift_ctx;
    vdc_shift_out_t    shift_out;
    vdc_torque_ctx_t   torque_ctx;
    vdc_torque_out_t   torque_out;
    vdc_mcu_ctrl_ctx_t mcu_ctx;
    vdc_brand_cfg_t    brand_cfg;
    vdc_f010_cfg_t     f010_cfg;
    vdc_spd_xchk_ctx_t spd_xchk_ctx;
    vdc_spd_xchk_out_t spd_xchk_out;
    vdc_qcm_compare_ctx_t qcm_ctx;
    vdc_qcm_compare_out_t qcm_out;
    vdc_supp_detect_ctx_t supp_ctx;
    vdc_supp_detect_out_t supp_out;
    vdc_mcu_cmd_t      mcu_cmd[VDC_MCU_COUNT];
    vdc_regen_alloc_ctx_t regen_alloc_ctx;
    vdc_regen_alloc_out_t regen_alloc_out;
    vdc_mcu_sys_out_t  mcu_sys_out;
    vdc_thermal_out_t  thermal_out;
    vdc_aux_out_t      aux_out;
    ChgGun_Out         chg_gun_out;
    vdc_dc_charge_sys_t dc_charge;
    vdc_hal_in_t       hal_in;
    vdc_hal_out_t      hal_out;
    bool               key_on;
    float              k30_volt_v;
    bool               hvil_closed;
} vdc_asw_runtime_t;

void vdc_main_init(const vdc_mcu_brand_t per_motor_cfg[VDC_MCU_COUNT]);
void vdc_main_dispatch_task(vdc_task_id_t task_id);
const vdc_asw_runtime_t *vdc_main_get_runtime(void);

#endif /* VDC_MAIN_H */
