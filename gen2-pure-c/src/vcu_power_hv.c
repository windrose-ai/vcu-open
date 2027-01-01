/**
 * @file    vcu_power_hv.c
 * @brief   High-Voltage Power-On Precharge & Contactor Safety Sequencer
 * @details Execution cadence: 10 ms deterministic state machine
 *          Controls the 800 V DC-link precharge sequence (OFF -> PRECHARGE -> HV_READY ->
 *          SHUTDOWN / EMERG_OFF) coordinating negative, precharge, and main positive contactors.
 *          Safety rationale:
 *            - Any HVIL open, BMS thermal runaway, Level-3 isolation fault, or contactor-weld
 *              fault transitions unconditionally to VCU_HV_EMERG_OFF within 1 cycle (10 ms).
 *            - Precharge timeout prevents resistor thermal overload if DC-link fails to reach
 *              >= 90% of pack voltage within the bounded precharge window.
 *          Requirements: [REQ-PWR-001] [REQ-PWR-002]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_power_hv.c
 * @brief   Windrose VCU Gen 2 HV Power-On & Contactor State Machine
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_power_hv.h"

/**
 * @brief Add two 16-bit millisecond counters and saturate at 65535.
 * @param a  First value.
 * @param b  Second value.
 * @return Saturated sum.
 */
static uint16_t hv_sat_add_u16(uint16_t a, uint16_t b)
{
    uint32_t s = (uint32_t)a + (uint32_t)b;
    return (s > 65535UL) ? 65535U : (uint16_t)s;
}

/**
 * @brief Tell whether precharge is complete: both voltages finite, pack voltage at least
 *        VCU_HV_MIN_BUS_VOLT_V, and DC bus within VCU_HV_PRECHARGE_DELTA_V of the pack or at least
 *        VCU_HV_PRECHARGE_RATIO_MIN of the pack voltage.
 * @param pack_v  Battery pack voltage in V.
 * @param bus_v  DC bus voltage in V.
 * @return true if converged.
 */
static bool precharge_converged(float pack_v, float bus_v)
{
    float delta;
    if ((!vcu_is_finite_f32(pack_v)) || (!vcu_is_finite_f32(bus_v))) {
        return false;
    }
    if (pack_v < VCU_HV_MIN_BUS_VOLT_V) {
        return false;
    }
    delta = vcu_abs_f32(pack_v - bus_v);
    return (delta <= VCU_HV_PRECHARGE_DELTA_V) ||
           (bus_v >= (pack_v * VCU_HV_PRECHARGE_RATIO_MIN));
}

/**
 * @brief Initialise the HV context: state OFF, timers cleared, precharge-timeout and weld latches cleared.
 * @param ctx  HV context (NULL ignored).
 */
void vcu_hv_init(vcu_hv_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->state                     = VCU_HV_OFF;
    ctx->precharge_elapsed_ms      = 0U;
    ctx->weld_detect_ms            = 0U;
    ctx->precharge_timeout_latched = false;
    ctx->contactor_weld_latched    = false;
}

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
                 uint16_t dt_ms, vcu_hv_out_t *out)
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
                 (in->fault_level == VCU_FAULT_L5_EMERG_HV_OFF);

    /* Contactor stick/weld detection when contactors are commanded open */
    any_contactor_cmd_open = (ctx->state == VCU_HV_OFF) ||
                             (ctx->state == VCU_HV_LV_WAKE) ||
                             (ctx->state == VCU_HV_EMERG_OFF);
    weld_detected_now = any_contactor_cmd_open &&
                        (in->main_pos_fb_closed || in->main_neg_fb_closed || in->prechg_fb_closed);

    if (weld_detected_now) {
        ctx->weld_detect_ms = hv_sat_add_u16(ctx->weld_detect_ms, dt_ms);
        if (ctx->weld_detect_ms >= VCU_HV_WELD_DETECT_MS) {
            ctx->contactor_weld_latched = true;
        }
    } else {
        ctx->weld_detect_ms = 0U;
    }

    /* Immediate emergency transition from any state */
    if (hard_emerg || ctx->contactor_weld_latched) {
        ctx->state = VCU_HV_EMERG_OFF;
        ctx->precharge_elapsed_ms = 0U;
    } else {
        switch (ctx->state) {
            case VCU_HV_OFF:
                if (in->key_on) {
                    ctx->state = VCU_HV_LV_WAKE;
                }
                break;

            case VCU_HV_LV_WAKE:
                if (!in->key_on) {
                    ctx->state = VCU_HV_OFF;
                } else {
                    if (ctx->precharge_timeout_latched &&
                        precharge_converged(in->pack_volt_v, in->dc_bus_volt_v)) {
                        ctx->precharge_timeout_latched = false;
                    }
                    if (in->start_req && (!ctx->precharge_timeout_latched)) {
                        ctx->precharge_elapsed_ms = 0U;
                        ctx->state = VCU_HV_PRECHARGE;
                    }
                }
                break;

            case VCU_HV_PRECHARGE:
                if (!in->key_on) {
                    ctx->state = VCU_HV_OFF;
                    ctx->precharge_elapsed_ms = 0U;
                } else {
                    ctx->precharge_elapsed_ms = hv_sat_add_u16(ctx->precharge_elapsed_ms, dt_ms);
                    if (precharge_converged(in->pack_volt_v, in->dc_bus_volt_v)) {
                        ctx->state = (in->fault_level >= VCU_FAULT_L2_DERATE_70)
                                         ? VCU_HV_LIMP
                                         : VCU_HV_READY;
                    } else if (ctx->precharge_elapsed_ms >= VCU_HV_PRECHARGE_TIMEOUT_MS) {
                        ctx->precharge_timeout_latched = true;
                        ctx->state = VCU_HV_EMERG_OFF;
                    }
                }
                break;

            case VCU_HV_READY:
                if (!in->key_on) {
                    ctx->state = VCU_HV_OFF;
                } else if (in->fault_level >= VCU_FAULT_L2_DERATE_70) {
                    ctx->state = VCU_HV_LIMP;
                }
                break;

            case VCU_HV_LIMP:
                if (!in->key_on) {
                    ctx->state = VCU_HV_OFF;
                } else if (in->fault_level <= VCU_FAULT_L1_WARN) {
                    ctx->state = VCU_HV_READY;
                }
                break;

            case VCU_HV_EMERG_OFF:
            default:
                /* Entered here only when !hard_emerg && !ctx->contactor_weld_latched.
                 * v2026.12.31.10 (P0-1): allow clean recovery to LV_WAKE once HVIL/L5
                 * clears (and no weld latch), and clear precharge_timeout_latched if DC
                 * bus later converges, so a transient boot glitch never permanently
                 * locks out HV & DCDC1/DCDC2. Contactor weld remains permanently latched. */
                if (!in->key_on) {
                    ctx->precharge_timeout_latched = false;
                    ctx->state = VCU_HV_OFF;
                } else {
                    if (ctx->precharge_timeout_latched &&
                        precharge_converged(in->pack_volt_v, in->dc_bus_volt_v)) {
                        ctx->precharge_timeout_latched = false;
                    }
                    if (!ctx->precharge_timeout_latched) {
                        ctx->state = VCU_HV_LV_WAKE;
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

    if (ctx->state == VCU_HV_PRECHARGE) {
        out->cmd_main_neg_close = true;
        out->cmd_prechg_close   = true;
    } else if ((ctx->state == VCU_HV_READY) || (ctx->state == VCU_HV_LIMP)) {
        out->cmd_main_neg_close = true;
        out->cmd_main_pos_close = true;
        out->hv_ready           = true;
    }
}
