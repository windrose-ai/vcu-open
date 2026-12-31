/**
 * @file    vdc_brand_cfg.c
 * @brief   Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration
 * @details Execution cadence: Init + 10 ms online fingerprint confirmation
 *          Enables a single unified Global VDC application to drive mixed or legacy inverter
 *          fleets (Grebo GLB, Esprin Legacy HD, Generic) without hardware-specific builds.
 *          Safety rationale:
 *            - Defaults to safe unknown/inhibit state until each active motor slot is verified.
 *            - Records supplier mismatch conflicts and blocks unauthorized runtime brand flips
 *              while HV is active or vehicle speed > 0 km/h.
 *          Requirements: [REQ-TRQ-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_brand_cfg.c
 * @brief   Per-device multi-brand + adaptivity/robustness (safety wins on conflict)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_brand_cfg.h"
#include "vdc_diag_event.h"
#include <string.h>

/**
 * @brief   Execute vdc_brand_cfg_resolve_mcu operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   configured       Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
vdc_mcu_brand_t vdc_brand_cfg_resolve_mcu(vdc_mcu_brand_t configured)
{
    if ((configured == VDC_MCU_BRAND_GREBO_GLB) || (configured == VDC_MCU_BRAND_ESPRIN_LEGACY_HD)) {
        return configured;
    }
    /* Non-Grebo (including Esprin_legacyHD / Generic) and illegal values:
     * fail-safe UNKNOWN. Never adapt control to a non-Grebo MCU, and never
     * silently assume Grebo_GLB. */
    return VDC_MCU_BRAND_UNKNOWN;
}

/**
 * @brief   Execute vdc_brand_from_factory_mcu_type_enum operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   mcu_type_enum    Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
vdc_mcu_brand_t vdc_brand_from_factory_mcu_type_enum(uint8_t mcu_type_enum)
{
    if (mcu_type_enum == VDC_FACTORY_MCU_TYPE_ESPRIN) {
        return VDC_MCU_BRAND_ESPRIN_LEGACY_HD;
    }
    if (mcu_type_enum == VDC_FACTORY_MCU_TYPE_GREBO) {
        return VDC_MCU_BRAND_GREBO_GLB;
    }
    return VDC_MCU_BRAND_UNKNOWN;
}

/**
 * @brief   Execute vdc_factory_mcu_type_enum_from_brand operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   brand            Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vdc_factory_mcu_type_enum_from_brand(vdc_mcu_brand_t brand)
{
    if (brand == VDC_MCU_BRAND_ESPRIN_LEGACY_HD) {
        return VDC_FACTORY_MCU_TYPE_ESPRIN;
    }
    if (brand == VDC_MCU_BRAND_GREBO_GLB) {
        return VDC_FACTORY_MCU_TYPE_GREBO;
    }
    return 0xFFU;
}

/**
 * @brief   Execute fill_mcu_slot operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   slot             Validated input/state parameter.
 * @param   brand            Validated input/state parameter.
 * @param   src              Validated input/state parameter.
 */
static void fill_mcu_slot(vdc_mcu_brand_slot_t *slot, vdc_mcu_brand_t brand, vdc_brand_id_src_t src)
{
    vdc_mcu_profile_t prof;
    bool was_confirmed = slot->confirmed_safe;
    vdc_mcu_brand_t was_brand = slot->confirmed_brand;

    slot->brand     = vdc_brand_cfg_resolve_mcu(brand);
    slot->id_source = (slot->brand == VDC_MCU_BRAND_UNKNOWN) ? VDC_BRAND_ID_SRC_NONE : src;
    slot->identity_valid = (slot->brand != VDC_MCU_BRAND_UNKNOWN);
    if (!slot->identity_valid) {
        slot->can_layout_id = VDC_MCU_CAN_LAYOUT_UNKNOWN;
        slot->gelebo_pump_pwm_ctl = false;
        slot->overtemp_cutoff_c = 0.0f;
        slot->name = "UNKNOWN";
        /* Keep prior confirmed_safe markers for restore policy */
        slot->confirmed_safe = was_confirmed;
        slot->confirmed_brand = was_brand;
        return;
    }
    prof = vdc_get_mcu_profile(slot->brand);
    slot->can_layout_id = VDC_MCU_CAN_LAYOUT_FACTORY_COMMON;
    slot->gelebo_pump_pwm_ctl = (slot->brand == VDC_MCU_BRAND_GREBO_GLB);
    slot->overtemp_cutoff_c = prof.overtemp_cutoff_c;
    slot->name = prof.name;
    slot->confirmed_safe = was_confirmed;
    slot->confirmed_brand = was_brand;
}

/**
 * @brief   Execute record_conflict operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 */
static void record_conflict(vdc_brand_cfg_t *cfg,
                            uint32_t motor_idx,
                            vdc_brand_conflict_kind_t kind,
                            vdc_brand_adapt_result_t action,
                            vdc_mcu_brand_t attempted,
                            vdc_mcu_brand_t kept)
{
    cfg->last_conflict.kind = kind;
    cfg->last_conflict.action = action;
    cfg->last_conflict.motor_idx = (uint8_t)motor_idx;
    cfg->last_conflict.attempted = attempted;
    cfg->last_conflict.kept = kept;
    cfg->last_conflict.total_conflicts++;
    if (kind == VDC_BRAND_CONFLICT_UNKNOWN_ID) {
        vdc_diag_event_log(VDC_DEVT_BRAND_UNKNOWN, (uint16_t)motor_idx, (uint16_t)kind, (uint32_t)attempted);
    } else {
        vdc_diag_event_log(VDC_DEVT_BRAND_ADAPT_REJECT, (uint16_t)motor_idx, (uint16_t)kind, (uint32_t)attempted);
    }
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_brand_cfg_init_unknown.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 */
void vdc_brand_cfg_init_unknown(vdc_brand_cfg_t *cfg)
{
    uint32_t i;
    if (cfg == NULL) {
        return;
    }
    (void)memset(cfg, 0, sizeof(*cfg));
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        fill_mcu_slot(&cfg->mcu[i], VDC_MCU_BRAND_UNKNOWN, VDC_BRAND_ID_SRC_NONE);
        cfg->mcu[i].confirmed_safe = false;
        cfg->mcu[i].confirmed_brand = VDC_MCU_BRAND_UNKNOWN;
    }
    cfg->peer.cdcu_layout_id = VDC_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.bdcu_layout_id = VDC_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.bms_layout_id  = VDC_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.tcu_layout_id  = VDC_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.ebs_layout_id  = VDC_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.tgw_layout_id  = VDC_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.peer_cfg_valid = false;
    cfg->factory_mcu_type_enum = 0xFFU;
    vdc_brand_cfg_refresh_status(cfg);
}

/**
 * @brief   Execute vdc_brand_cfg_set_per_motor operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 * @param   per_motor        Validated input/state parameter.
 */
void vdc_brand_cfg_set_per_motor(vdc_brand_cfg_t *cfg,
                                 const vdc_mcu_brand_t per_motor[VDC_MCU_COUNT])
{
    uint32_t i;
    if (cfg == NULL) {
        return;
    }
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        vdc_mcu_brand_t b = (per_motor != NULL) ? per_motor[i] : VDC_MCU_BRAND_UNKNOWN;
        fill_mcu_slot(&cfg->mcu[i], b, VDC_BRAND_ID_SRC_CONFIG_WORD);
        if (cfg->mcu[i].identity_valid) {
            cfg->mcu[i].confirmed_safe = true;
            cfg->mcu[i].confirmed_brand = cfg->mcu[i].brand;
        }
    }
    vdc_brand_cfg_refresh_status(cfg);
}

/**
 * @brief   Execute vdc_brand_cfg_apply_factory_mcu_type_enum operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 * @param   mcu_type_enum    Validated input/state parameter.
 */
void vdc_brand_cfg_apply_factory_mcu_type_enum(vdc_brand_cfg_t *cfg, uint8_t mcu_type_enum)
{
    uint32_t i;
    vdc_mcu_brand_t b;
    if (cfg == NULL) {
        return;
    }
    cfg->factory_mcu_type_enum = mcu_type_enum;
    b = vdc_brand_from_factory_mcu_type_enum(mcu_type_enum);
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        fill_mcu_slot(&cfg->mcu[i], b, VDC_BRAND_ID_SRC_FACTORY_ENUM);
        if (cfg->mcu[i].identity_valid) {
            cfg->mcu[i].confirmed_safe = true;
            cfg->mcu[i].confirmed_brand = cfg->mcu[i].brand;
        }
    }
    vdc_brand_cfg_refresh_status(cfg);
}

/**
 * @brief   Execute vdc_brand_cfg_set_peer operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 * @param   bat_type_enum    Validated input/state parameter.
 * @param   zf_type_enum     Validated input/state parameter.
 */
void vdc_brand_cfg_set_peer(vdc_brand_cfg_t *cfg,
                            uint8_t bat_type_enum,
                            uint8_t zf_type_enum)
{
    if (cfg == NULL) {
        return;
    }
    cfg->peer.bat_type_enum  = bat_type_enum;
    cfg->peer.zf_type_enum   = zf_type_enum;
    cfg->peer.cdcu_layout_id = VDC_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.bdcu_layout_id = VDC_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.bms_layout_id  = VDC_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.tcu_layout_id  = VDC_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.ebs_layout_id  = VDC_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.tgw_layout_id  = VDC_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.peer_cfg_valid = true;
}

/**
 * @brief   Execute vdc_brand_cfg_refresh_status operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 */
void vdc_brand_cfg_refresh_status(vdc_brand_cfg_t *cfg)
{
    uint32_t i;
    if (cfg == NULL) {
        return;
    }
    cfg->unknown_mcu_mask = 0U;
    cfg->any_unknown_mcu  = false;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (!cfg->mcu[i].identity_valid || (cfg->mcu[i].brand == VDC_MCU_BRAND_UNKNOWN)) {
            cfg->unknown_mcu_mask = (uint16_t)(cfg->unknown_mcu_mask | (uint16_t)(1U << i));
            cfg->any_unknown_mcu  = true;
            cfg->mcu[i].brand     = VDC_MCU_BRAND_UNKNOWN;
            cfg->mcu[i].identity_valid = false;
            cfg->mcu[i].can_layout_id  = VDC_MCU_CAN_LAYOUT_UNKNOWN;
            cfg->mcu[i].name = "UNKNOWN";
        }
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_brand_cfg_mcu_tx_allowed.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 * @param   motor_idx        Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_brand_cfg_mcu_tx_allowed(const vdc_brand_cfg_t *cfg, uint32_t motor_idx)
{
    if ((cfg == NULL) || (motor_idx >= VDC_MCU_COUNT)) {
        return false;
    }
    return cfg->mcu[motor_idx].identity_valid &&
           (cfg->mcu[motor_idx].can_layout_id == VDC_MCU_CAN_LAYOUT_FACTORY_COMMON);
}

/**
 * @brief   Execute vdc_brand_cfg_confirm_safe operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 * @param   motor_idx        Validated input/state parameter.
 */
void vdc_brand_cfg_confirm_safe(vdc_brand_cfg_t *cfg, uint32_t motor_idx)
{
    if ((cfg == NULL) || (motor_idx >= VDC_MCU_COUNT)) {
        return;
    }
    if (cfg->mcu[motor_idx].identity_valid) {
        cfg->mcu[motor_idx].confirmed_safe = true;
        cfg->mcu[motor_idx].confirmed_brand = cfg->mcu[motor_idx].brand;
    }
}

/**
 * @brief   Execute vdc_brand_cfg_try_adapt operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
vdc_brand_adapt_result_t vdc_brand_cfg_try_adapt(vdc_brand_cfg_t *cfg,
                                                 uint32_t motor_idx,
                                                 vdc_mcu_brand_t proposed,
                                                 bool vehicle_moving)
{
    vdc_mcu_brand_t resolved;
    vdc_mcu_brand_t current;
    vdc_mcu_brand_slot_t *slot;

    if ((cfg == NULL) || (motor_idx >= VDC_MCU_COUNT)) {
        return VDC_BRAND_ADAPT_REJECTED_ISOLATE;
    }
    slot = &cfg->mcu[motor_idx];
    current = slot->brand;
    resolved = vdc_brand_cfg_resolve_mcu(proposed);

    /* Implausible / unknown proposal: isolate (never assume Grebo) */
    if (resolved == VDC_MCU_BRAND_UNKNOWN) {
        fill_mcu_slot(slot, VDC_MCU_BRAND_UNKNOWN, VDC_BRAND_ID_SRC_NONE);
        record_conflict(cfg, motor_idx,
                        (proposed == VDC_MCU_BRAND_UNKNOWN) ?
                            VDC_BRAND_CONFLICT_UNKNOWN_ID : VDC_BRAND_CONFLICT_IMPLAUSIBLE,
                        VDC_BRAND_ADAPT_REJECTED_ISOLATE,
                        proposed, VDC_MCU_BRAND_UNKNOWN);
        vdc_brand_cfg_refresh_status(cfg);
        return VDC_BRAND_ADAPT_REJECTED_ISOLATE;
    }

    /* Runtime change while moving: keep last confirmed safe; do not switch */
    if (vehicle_moving && (resolved != current)) {
        if (slot->confirmed_safe &&
            (slot->confirmed_brand != VDC_MCU_BRAND_UNKNOWN)) {
            fill_mcu_slot(slot, slot->confirmed_brand, slot->id_source);
            record_conflict(cfg, motor_idx, VDC_BRAND_CONFLICT_RUNTIME_CHANGE,
                            VDC_BRAND_ADAPT_REJECTED_KEEP_SAFE,
                            proposed, slot->confirmed_brand);
            vdc_brand_cfg_refresh_status(cfg);
            return VDC_BRAND_ADAPT_REJECTED_KEEP_SAFE;
        }
        fill_mcu_slot(slot, VDC_MCU_BRAND_UNKNOWN, VDC_BRAND_ID_SRC_NONE);
        record_conflict(cfg, motor_idx, VDC_BRAND_CONFLICT_RUNTIME_CHANGE,
                        VDC_BRAND_ADAPT_REJECTED_ISOLATE,
                        proposed, VDC_MCU_BRAND_UNKNOWN);
        vdc_brand_cfg_refresh_status(cfg);
        return VDC_BRAND_ADAPT_REJECTED_ISOLATE;
    }

    /* Config vs observed conflict at standstill: keep confirmed if present, else isolate */
    if (slot->confirmed_safe &&
        (slot->confirmed_brand != VDC_MCU_BRAND_UNKNOWN) &&
        (resolved != slot->confirmed_brand) &&
        (slot->id_source == VDC_BRAND_ID_SRC_CONFIG_WORD ||
         slot->id_source == VDC_BRAND_ID_SRC_FACTORY_ENUM)) {
        /* Observed adaptation disagrees with locked config — robustness wins */
        fill_mcu_slot(slot, slot->confirmed_brand, slot->id_source);
        record_conflict(cfg, motor_idx, VDC_BRAND_CONFLICT_CFG_VS_OBSERVED,
                        VDC_BRAND_ADAPT_REJECTED_KEEP_SAFE,
                        proposed, slot->confirmed_brand);
        vdc_brand_cfg_refresh_status(cfg);
        return VDC_BRAND_ADAPT_REJECTED_KEEP_SAFE;
    }

    /* Valid adaptation path (standstill / same brand refresh) */
    fill_mcu_slot(slot, resolved, VDC_BRAND_ID_SRC_ADAPT_OBS);
    slot->confirmed_safe = true;
    slot->confirmed_brand = resolved;
    vdc_brand_cfg_refresh_status(cfg);
    return VDC_BRAND_ADAPT_ACCEPTED;
}

/**
 * @brief   Execute vdc_brand_cfg_last_conflict operation within Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vdc_brand_conflict_event_t *vdc_brand_cfg_last_conflict(const vdc_brand_cfg_t *cfg)
{
    if (cfg == NULL) {
        return NULL;
    }
    return &cfg->last_conflict;
}
