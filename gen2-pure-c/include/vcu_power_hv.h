/**
 * @file    vcu_power_hv.h
 * @brief   Windrose VCU Gen 2 HV Power-On & Contactor State Machine
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * States: OFF -> LV_WAKE -> PRECHARGE -> HV_READY -> LIMP -> EMERG_OFF
 * Protections: HVIL, isolation Lv3, precharge timeout, contactor stick/weld guard.
 */
#ifndef VCU_POWER_HV_H
#define VCU_POWER_HV_H

#include "vcu_types.h"
#include "vcu_config.h"

typedef enum {
    VCU_HV_OFF       = 0U,
    VCU_HV_LV_WAKE   = 1U,
    VCU_HV_PRECHARGE = 2U,
    VCU_HV_READY     = 3U,
    VCU_HV_LIMP      = 4U,
    VCU_HV_EMERG_OFF = 5U
} vcu_hv_state_t;

typedef struct {
    bool              key_on;
    bool              start_req;
    bool              hvil_closed;
    bool              isolation_lv3_fault;
    bool              emerg_hv_off_req;
    vcu_fault_level_t fault_level;
    float             pack_volt_v;
    float             dc_bus_volt_v;
    bool              main_pos_fb_closed;
    bool              main_neg_fb_closed;
    bool              prechg_fb_closed;
} vcu_hv_in_t;

typedef struct {
    vcu_hv_state_t state;
    bool           cmd_main_pos_close;
    bool           cmd_main_neg_close;
    bool           cmd_prechg_close;
    bool           hv_ready;
    bool           precharge_timeout_fault;
    bool           contactor_weld_fault;
} vcu_hv_out_t;

typedef struct {
    vcu_hv_state_t state;
    uint16_t       precharge_elapsed_ms;
    uint16_t       weld_detect_ms;
    bool           precharge_timeout_latched;
    bool           contactor_weld_latched;
} vcu_hv_ctx_t;

/**
 * @brief Initialise the HV context: state OFF, timers cleared, precharge-timeout and weld latches cleared.
 * @param ctx  HV context (NULL ignored).
 */
void vcu_hv_init(vcu_hv_ctx_t *ctx);
/**
 * @brief 10 ms HV state machine: OFF, LV_WAKE, PRECHARGE, READY, LIMP, EMERG_OFF. HVIL open, isolation
 *        level 3, emergency request or L5 fault force EMERG_OFF; contactor feedback closed while
 *        commanded open for VCU_HV_WELD_DETECT_MS latches a weld fault; precharge timeout
 *        VCU_HV_PRECHARGE_TIMEOUT_MS latches and goes to EMERG_OFF. Outputs contactor commands.
 * @param ctx  HV context.
 * @param in  HV inputs.
 * @param dt_ms  Step in ms.
 * @param out  Contactor commands and state.
 */
void vcu_hv_step(vcu_hv_ctx_t *ctx, const vcu_hv_in_t *in,
                 uint16_t dt_ms, vcu_hv_out_t *out);

#endif /* VCU_POWER_HV_H */
