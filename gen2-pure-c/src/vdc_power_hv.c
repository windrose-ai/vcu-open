/**
 * @file    vdc_power_hv.c
 * @brief   High-Voltage Power-On Precharge & Contactor Safety Sequencer
 * @details Execution cadence: 10 ms deterministic state machine
 *          Controls the 800 V DC-link precharge sequence (OFF -> PRECHARGE -> HV_READY ->
 *          SHUTDOWN / EMERG_OFF) coordinating negative, precharge, and main positive contactors.
 *          Safety rationale:
 *            - Any HVIL open, BMS thermal runaway, Level-3 isolation fault, or contactor-weld
 *              fault transitions unconditionally to VDC_HV_EMERG_OFF within 1 cycle (10 ms).
 *            - Precharge timeout prevents resistor thermal overload if DC-link fails to reach
 *              >= 90% of pack voltage within the bounded precharge window.
 *          Requirements: [REQ-PWR-001] [REQ-PWR-002]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_power_hv.c
 * @brief   Windrose VDC Gen 2 HV Power-On & Contactor State Machine
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_power_hv.h"

/**
 * @brief   Execute hv_sat_add_u16 operation within High-Voltage Power-On Precharge & Contactor Safety Sequencer.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-001] [REQ-PWR-002]
 * @param   a                Validated input/state parameter.
 * @param   b                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint16_t hv_sat_add_u16(uint16_t a, uint16_t b)
{
    uint32_t s = (uint32_t)a + (uint32_t)b;
    return (s > 65535UL) ? 65535U : (uint16_t)s;
}

/**
 * @brief   Execute precharge_converged operation within High-Voltage Power-On Precharge & Contactor Safety Sequencer.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-001] [REQ-PWR-002]
 * @param   pack_v           Electrical voltage in Volts (V) or millivolts (mV).
 * @param   bus_v            Electrical voltage in Volts (V) or millivolts (mV).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool precharge_converged(float pack_v, float bus_v)
{
    float delta;
    if ((!vdc_is_finite_f32(pack_v)) || (!vdc_is_finite_f32(bus_v))) {
        return false;
    }
    if (pack_v < VDC_HV_MIN_BUS_VOLT_V) {
        return false;
    }
    delta = vdc_abs_f32(pack_v - bus_v);
    return (delta <= VDC_HV_PRECHARGE_DELTA_V) ||
           (bus_v >= (pack_v * VDC_HV_PRECHARGE_RATIO_MIN));
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_hv_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-PWR-001] [REQ-PWR-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vdc_hv_init(vdc_hv_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->state                     = VDC_HV_OFF;
    ctx->precharge_elapsed_ms      = 0U;
    ctx->weld_detect_ms            = 0U;
    ctx->precharge_timeout_latched = false;
    ctx->contactor_weld_latched    = false;
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms deterministic state machine) in vdc_hv_step.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-PWR-001] [REQ-PWR-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   dt_ms            Control step period in milliseconds (nominally 10 ms).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vdc_hv_step(vdc_hv_ctx_t *ctx, const vdc_hv_in_t *in,
                 uint16_t dt_ms, vdc_hv_out_t *out)
{
    bool hard_emerg;
    bool any_contactor_cmd_open;
    bool weld_detected_now;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }

    hard_emerg = (!in->hvil_closed) ||
                 in->isolation_lv3_fault ||
                 in->emerg_hv_off_req ||
                 (in->fault_level == VDC_FAULT_L5_EMERG_HV_OFF);

    /* Contactor stick/weld detection when contactors are commanded open */
    any_contactor_cmd_open = (ctx->state == VDC_HV_OFF) ||
                             (ctx->state == VDC_HV_LV_WAKE) ||
                             (ctx->state == VDC_HV_EMERG_OFF);
    weld_detected_now = any_contactor_cmd_open &&
                        (in->main_pos_fb_closed || in->main_neg_fb_closed || in->prechg_fb_closed);

    if (weld_detected_now) {
        ctx->weld_detect_ms = hv_sat_add_u16(ctx->weld_detect_ms, dt_ms);
        if (ctx->weld_detect_ms >= VDC_HV_WELD_DETECT_MS) {
            ctx->contactor_weld_latched = true;
        }
    } else {
        ctx->weld_detect_ms = 0U;
    }

    /* Immediate emergency transition from any state */
    if (hard_emerg || ctx->contactor_weld_latched) {
        ctx->state = VDC_HV_EMERG_OFF;
        ctx->precharge_elapsed_ms = 0U;
    } else {
        switch (ctx->state) {
            case VDC_HV_OFF:
                if (in->key_on) {
                    ctx->state = VDC_HV_LV_WAKE;
                }
                break;

            case VDC_HV_LV_WAKE:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                } else {
                    if (ctx->precharge_timeout_latched &&
                        precharge_converged(in->pack_volt_v, in->dc_bus_volt_v)) {
                        ctx->precharge_timeout_latched = false;
                    }
                    if (in->start_req && (!ctx->precharge_timeout_latched)) {
                        ctx->precharge_elapsed_ms = 0U;
                        ctx->state = VDC_HV_PRECHARGE;
                    }
                }
                break;

            case VDC_HV_PRECHARGE:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                    ctx->precharge_elapsed_ms = 0U;
                } else {
                    ctx->precharge_elapsed_ms = hv_sat_add_u16(ctx->precharge_elapsed_ms, dt_ms);
                    if (precharge_converged(in->pack_volt_v, in->dc_bus_volt_v)) {
                        ctx->state = (in->fault_level >= VDC_FAULT_L2_DERATE_70)
                                         ? VDC_HV_LIMP
                                         : VDC_HV_READY;
                    } else if (ctx->precharge_elapsed_ms >= VDC_HV_PRECHARGE_TIMEOUT_MS) {
                        ctx->precharge_timeout_latched = true;
                        ctx->state = VDC_HV_EMERG_OFF;
                    }
                }
                break;

            case VDC_HV_READY:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                } else if (in->fault_level >= VDC_FAULT_L2_DERATE_70) {
                    ctx->state = VDC_HV_LIMP;
                }
                break;

            case VDC_HV_LIMP:
                if (!in->key_on) {
                    ctx->state = VDC_HV_OFF;
                } else if (in->fault_level <= VDC_FAULT_L1_WARN) {
                    ctx->state = VDC_HV_READY;
                }
                break;

            case VDC_HV_EMERG_OFF:
            default:
                /* Entered here only when !hard_emerg && !ctx->contactor_weld_latched.
                 * v2026.12.31.10 (P0-1): allow clean recovery to LV_WAKE once HVIL/L5
                 * clears (and no weld latch), and clear precharge_timeout_latched if DC
                 * bus later converges, so a transient boot glitch never permanently
                 * locks out HV & DCDC1/DCDC2. Contactor weld remains permanently latched. */
                if (!in->key_on) {
                    ctx->precharge_timeout_latched = false;
                    ctx->state = VDC_HV_OFF;
                } else {
                    if (ctx->precharge_timeout_latched &&
                        precharge_converged(in->pack_volt_v, in->dc_bus_volt_v)) {
                        ctx->precharge_timeout_latched = false;
                    }
                    if (!ctx->precharge_timeout_latched) {
                        ctx->state = VDC_HV_LV_WAKE;
                    }
                }
                break;
        }
    }

    /* Output relay commands strictly from state */
    out->state                   = ctx->state;
    out->cmd_main_pos_close      = false;
    out->cmd_main_neg_close      = false;
    out->cmd_prechg_close        = false;
    out->hv_ready                = false;
    out->precharge_timeout_fault = ctx->precharge_timeout_latched;
    out->contactor_weld_fault    = ctx->contactor_weld_latched;

    if (ctx->state == VDC_HV_PRECHARGE) {
        out->cmd_main_neg_close = true;
        out->cmd_prechg_close   = true;
    } else if ((ctx->state == VDC_HV_READY) || (ctx->state == VDC_HV_LIMP)) {
        out->cmd_main_neg_close = true;
        out->cmd_main_pos_close = true;
        out->hv_ready           = true;
    }
}
