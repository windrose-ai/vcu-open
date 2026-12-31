/**
 * @file    vdc_power_hv.h
 * @brief   Windrose VDC Gen 2 HV Power-On & Contactor State Machine
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * States: OFF -> LV_WAKE -> PRECHARGE -> HV_READY -> LIMP -> EMERG_OFF
 * Protections: HVIL, isolation Lv3, precharge timeout, contactor stick/weld guard.
 */
#ifndef VDC_POWER_HV_H
#define VDC_POWER_HV_H

#include "vdc_types.h"
#include "vdc_config.h"

typedef enum {
    VDC_HV_OFF       = 0U,
    VDC_HV_LV_WAKE   = 1U,
    VDC_HV_PRECHARGE = 2U,
    VDC_HV_READY     = 3U,
    VDC_HV_LIMP      = 4U,
    VDC_HV_EMERG_OFF = 5U
} vdc_hv_state_t;

typedef struct {
    bool              key_on;
    bool              start_req;
    bool              hvil_closed;
    bool              isolation_lv3_fault;
    bool              emerg_hv_off_req;
    vdc_fault_level_t fault_level;
    float             pack_volt_v;
    float             dc_bus_volt_v;
    bool              main_pos_fb_closed;
    bool              main_neg_fb_closed;
    bool              prechg_fb_closed;
} vdc_hv_in_t;

typedef struct {
    vdc_hv_state_t state;
    bool           cmd_main_pos_close;
    bool           cmd_main_neg_close;
    bool           cmd_prechg_close;
    bool           hv_ready;
    bool           precharge_timeout_fault;
    bool           contactor_weld_fault;
} vdc_hv_out_t;

typedef struct {
    vdc_hv_state_t state;
    uint16_t       precharge_elapsed_ms;
    uint16_t       weld_detect_ms;
    bool           precharge_timeout_latched;
    bool           contactor_weld_latched;
} vdc_hv_ctx_t;

void vdc_hv_init(vdc_hv_ctx_t *ctx);
void vdc_hv_step(vdc_hv_ctx_t *ctx, const vdc_hv_in_t *in,
                 uint16_t dt_ms, vdc_hv_out_t *out);

#endif /* VDC_POWER_HV_H */
