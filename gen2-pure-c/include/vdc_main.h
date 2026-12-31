/**
 * @file    vdc_main.h
 * @brief   Windrose VDC Gen 2 Top-Level 13-Task End-to-End ASW Integration Header
 * @details Declares the single statically allocated ASW runtime aggregate
 *          (@ref vdc_asw_runtime_t) and the 3 lifecycle entry points invoked by
 *          the TC297B BSW glue layer (bsw_link/vdc_bsw_glue.c) and host tests.
 *          All physical units follow SI / automotive conventions: voltage in V,
 *          torque in wheel-side Nm (or motor-shaft Nm inside MCU command structs),
 *          pressure in kPa, speed in km/h, temperatures in degC, timers in ms.
 *          Requirements: [REQ-PWR-002] [REQ-PWR-003] [REQ-SAFE-004] [REQ-WDT-002]
 * @note    MISRA C:2012 aligned ISO C99: zero dynamic memory, zero recursion.
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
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

/**
 * @brief Complete statically allocated runtime state of the Gen 2 VDC ASW.
 * @details Held as a single file-scope instance in vdc_main.c (zero heap).
 *          Updated deterministically across 1/5/10/20/50/100 ms cooperative tasks
 *          and exposed read-only via @ref vdc_main_get_runtime for diagnostics,
 *          UDS live-data snapshots (DIDs 0xF025-0xF028), and SIL/HIL inspection.
 */
typedef struct {
    vdc_sched_t           sched;           /**< Cooperative 1/5/10/20/50/100 ms scheduler state */
    vdc_can_rx_state_t    can_rx;          /**< Decoded CAN/CAN-FD RX signals & freshness timers */
    vdc_safety_state_t    safety_st;       /**< EGAS Level 1 safety monitor persistent state */
    vdc_safety_out_t      safety_out;      /**< EGAS Level 1 safety verdict & fault bitmask */
    vdc_l2_mon_ctx_t      l2_mon_ctx;      /**< Independent EGAS Level 2 torque monitor context */
    vdc_l2_mon_out_t      l2_mon_out;      /**< Independent EGAS Level 2 safe torque & violation mask */
    vdc_hv_ctx_t          hv_ctx;          /**< HV contactor & precharge state machine context */
    vdc_hv_out_t          hv_out;          /**< HV relay commands (main+/main-/precharge/DCDC) */
    vdc_shift_ctx_t       shift_ctx;       /**< 2-speed TCU shift coordinator persistent state */
    vdc_shift_out_t       shift_out;       /**< Target gear, torque-cut request & clutch command */
    vdc_torque_ctx_t      torque_ctx;      /**< Level 1 drive/creep/S-curve torque arbiter context */
    vdc_torque_out_t      torque_out;      /**< Arbitrated wheel-side drive/regen demand (Nm) */
    vdc_mcu_ctrl_ctx_t    mcu_ctx;         /**< Per-motor (1..4) MCU enable & torque allocation state */
    vdc_brand_cfg_t       brand_cfg;       /**< Per-slot MCU supplier config (Grebo / Esprin) */
    vdc_f010_cfg_t        f010_cfg;        /**< Decoded EOL DID 0xF010 vehicle & motor mask config */
    vdc_spd_xchk_ctx_t    spd_xchk_ctx;    /**< EBS vs. motor-speed cross-check filter state */
    vdc_spd_xchk_out_t    spd_xchk_out;    /**< Arbitrated vehicle speed (km/h) & plausibility flag */
    vdc_qcm_compare_ctx_t qcm_ctx;         /**< Multi-pack HV voltage-spread monitor context */
    vdc_qcm_compare_out_t qcm_out;         /**< Pack voltage spread verdict (V) for charge/HV gate */
    vdc_supp_detect_ctx_t supp_ctx;        /**< Runtime supplier auto-detection debounce state */
    vdc_supp_detect_out_t supp_out;        /**< Detected MCU/BMS supplier status */
    vdc_mcu_cmd_t         mcu_cmd[VDC_MCU_COUNT]; /**< Per-motor (0..3) commanded mode & torque (Nm) */
    vdc_regen_alloc_ctx_t regen_alloc_ctx; /**< Regenerative braking distribution & fade context */
    vdc_regen_alloc_out_t regen_alloc_out; /**< Per-axle regen torque split (Nm) & brake-lamp flag */
    vdc_mcu_sys_out_t     mcu_sys_out;     /**< Aggregate MCU system status & HV shutdown request */
    vdc_thermal_out_t     thermal_out;     /**< Battery/inverter cooling pump, fan & WPTC commands */
    vdc_aux_out_t         aux_out;         /**< Chassis auxiliaries: air compressor, EHPS, DCDC */
    ChgGun_Out            chg_gun_out;     /**< GB/T & CCS charge-gun plug/lock detection output */
    vdc_dc_charge_sys_t   dc_charge;       /**< Dual-gun DC fast-charging handshake state machine */
    vdc_hal_in_t          hal_in;          /**< Raw BSW HAL inputs (24 ADC, 16 DI, 4 IPWM) */
    vdc_hal_out_t         hal_out;         /**< BSW HAL outputs (8 HLSO, 8 OPWM, 4 PWR) */
    bool                  key_on;          /**< Debounced KL15 ignition / WAKE1 status (true = ON) */
    float                 k30_volt_v;      /**< Measured 24V K30 auxiliary battery bus voltage (V) */
    bool                  hvil_closed;     /**< Debounced (200 ms) HVIL interlock loop state */
} vdc_asw_runtime_t;

/**
 * @brief   Initialize all Gen 2 VDC ASW modules, NVM defaults, and runtime state.
 * @details Must be called once at ECU cold boot before the first scheduler tick.
 *          Loads validated EEPROM configuration (rejecting blank 0xFF/0x00 images),
 *          binds per-motor supplier profiles, and sets all HV/torque outputs to 0.
 * @param   per_motor_cfg  Optional 4-element MCU brand override array; pass NULL
 *                         to use the EOL DID 0xF010 configuration.
 */
void vdc_main_init(const vdc_mcu_brand_t per_motor_cfg[VDC_MCU_COUNT]);

/**
 * @brief   Execute one deterministic cooperative scheduler task slot.
 * @details Invoked by the BSW OS task hooks (1 ms, 5 ms, 10 ms, 20 ms, 50 ms,
 *          100 ms) in bounded O(1) time with zero dynamic memory allocation.
 * @param   task_id  Task slot identifier from @ref vdc_task_id_t.
 */
void vdc_main_dispatch_task(vdc_task_id_t task_id);

/**
 * @brief   Obtain a read-only pointer to the active ASW runtime snapshot.
 * @return  Non-NULL pointer to the statically allocated @ref vdc_asw_runtime_t.
 */
const vdc_asw_runtime_t *vdc_main_get_runtime(void);

#endif /* VDC_MAIN_H */
