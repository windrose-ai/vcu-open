/**
 * @file    vcu_brand_cfg.c
 * @brief   Multi-Brand Per-Motor MCU Supplier Configuration & Conflict Arbitration
 * @details Execution cadence: Init + 10 ms online fingerprint confirmation
 *          Enables a single unified Global VCU application to drive mixed or legacy inverter
 *          fleets (Grebo GLB, Esprin Legacy HD, Generic) without hardware-specific builds.
 *          Safety rationale:
 *            - Defaults to safe unknown/inhibit state until each active motor slot is verified.
 *            - Records supplier mismatch conflicts and blocks unauthorized runtime brand flips
 *              while HV is active or vehicle speed > 0 km/h.
 *          Requirements: [REQ-TRQ-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_brand_cfg.c
 * @brief   Per-device multi-brand + adaptivity/robustness (safety wins on conflict)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_brand_cfg.h"
#include "vcu_diag_event.h"
#include <string.h>

/**
 * @brief Validate a configured MCU brand. Grebo and Esprin (legacy) are returned unchanged; Generic
 *        and illegal values resolve to UNKNOWN so the motor is isolated instead of silently assumed.
 * @param configured  Configured brand.
 * @return Resolved brand or VCU_MCU_BRAND_UNKNOWN.
 */
vcu_mcu_brand_t vcu_brand_cfg_resolve_mcu(vcu_mcu_brand_t configured)
{
    if ((configured == VCU_MCU_BRAND_GREBO_GLB) || (configured == VCU_MCU_BRAND_ESPRIN_LEGACY_HD)) {
        return configured;
    }
    /* Non-Grebo (including Esprin_legacyHD / Generic) and illegal values:
     * fail-safe UNKNOWN. Never adapt control to a non-Grebo MCU, and never
     * silently assume Grebo_GLB. */
    return VCU_MCU_BRAND_UNKNOWN;
}

/**
 * @brief Convert the factory MCU-type enumeration to the MCU brand (Esprin legacy or Grebo);
 *        unknown values give UNKNOWN.
 * @param mcu_type_enum  Factory MCU type enumeration.
 * @return MCU brand.
 */
vcu_mcu_brand_t vcu_brand_from_factory_mcu_type_enum(uint8_t mcu_type_enum)
{
    if (mcu_type_enum == VCU_FACTORY_MCU_TYPE_ESPRIN) {
        return VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    }
    if (mcu_type_enum == VCU_FACTORY_MCU_TYPE_GREBO) {
        return VCU_MCU_BRAND_GREBO_GLB;
    }
    return VCU_MCU_BRAND_UNKNOWN;
}

/**
 * @brief Convert an MCU brand back to the factory MCU-type enumeration.
 * @param brand  MCU brand.
 * @return Factory enumeration, or 0xFF for UNKNOWN/unsupported brands.
 */
uint8_t vcu_factory_mcu_type_enum_from_brand(vcu_mcu_brand_t brand)
{
    if (brand == VCU_MCU_BRAND_ESPRIN_LEGACY_HD) {
        return VCU_FACTORY_MCU_TYPE_ESPRIN;
    }
    if (brand == VCU_MCU_BRAND_GREBO_GLB) {
        return VCU_FACTORY_MCU_TYPE_GREBO;
    }
    return 0xFFU;
}

/**
 * @brief Fill one motor's brand slot from a brand and its identity source: resolves the brand, sets
 *        identity validity, CAN layout, pump-control flag, over-temperature cutoff and name. An
 *        UNKNOWN brand marks the layout unknown. Previous confirmed-safe markers are preserved.
 * @param slot  Motor brand slot to fill.
 * @param brand  Proposed brand.
 * @param src  Identity source (configuration word, factory enum, observed adaptation).
 */
static void fill_mcu_slot(vcu_mcu_brand_slot_t *slot, vcu_mcu_brand_t brand, vcu_brand_id_src_t src)
{
    vcu_mcu_profile_t prof;
    bool was_confirmed = slot->confirmed_safe;
    vcu_mcu_brand_t was_brand = slot->confirmed_brand;

    slot->brand     = vcu_brand_cfg_resolve_mcu(brand);
    slot->id_source = (slot->brand == VCU_MCU_BRAND_UNKNOWN) ? VCU_BRAND_ID_SRC_NONE : src;
    slot->identity_valid = (slot->brand != VCU_MCU_BRAND_UNKNOWN);
    if (!slot->identity_valid) {
        slot->can_layout_id = VCU_MCU_CAN_LAYOUT_UNKNOWN;
        slot->gelebo_pump_pwm_ctl = false;
        slot->overtemp_cutoff_c = 0.0f;
        slot->name = "UNKNOWN";
        /* Keep prior confirmed_safe markers for restore policy */
        slot->confirmed_safe = was_confirmed;
        slot->confirmed_brand = was_brand;
        return;
    }
    prof = vcu_get_mcu_profile(slot->brand);
    slot->can_layout_id = VCU_MCU_CAN_LAYOUT_FACTORY_COMMON;
    slot->gelebo_pump_pwm_ctl = (slot->brand == VCU_MCU_BRAND_GREBO_GLB);
    slot->overtemp_cutoff_c = prof.overtemp_cutoff_c;
    slot->name = prof.name;
    slot->confirmed_safe = was_confirmed;
    slot->confirmed_brand = was_brand;
}

/**
 * @brief Record the latest brand conflict (kind, action, motor, attempted and kept brand), increment
 *        the conflict counter and log a diagnostic event (unknown brand or rejected adaptation).
 * @param cfg  Brand configuration holding last_conflict.
 * @param motor_idx  Motor index 0..3.
 * @param kind  Conflict kind.
 * @param action  Action taken.
 * @param attempted  Brand that was proposed.
 * @param kept  Brand kept after the decision.
 */
static void record_conflict(vcu_brand_cfg_t *cfg,
                            uint32_t motor_idx,
                            vcu_brand_conflict_kind_t kind,
                            vcu_brand_adapt_result_t action,
                            vcu_mcu_brand_t attempted,
                            vcu_mcu_brand_t kept)
{
    cfg->last_conflict.kind = kind;
    cfg->last_conflict.action = action;
    cfg->last_conflict.motor_idx = (uint8_t)motor_idx;
    cfg->last_conflict.attempted = attempted;
    cfg->last_conflict.kept = kept;
    cfg->last_conflict.total_conflicts++;
    if (kind == VCU_BRAND_CONFLICT_UNKNOWN_ID) {
        vcu_diag_event_log(VCU_DEVT_BRAND_UNKNOWN, (uint16_t)motor_idx, (uint16_t)kind, (uint32_t)attempted);
    } else {
        vcu_diag_event_log(VCU_DEVT_BRAND_ADAPT_REJECT, (uint16_t)motor_idx, (uint16_t)kind, (uint32_t)attempted);
    }
}

/**
 * @brief Initialise the brand configuration with all four motors UNKNOWN (isolated), peer ECU layouts
 *        unspecified and factory MCU type 0xFF, then refresh the unknown-motor status.
 * @param cfg  Brand configuration (NULL ignored).
 */
void vcu_brand_cfg_init_unknown(vcu_brand_cfg_t *cfg)
{
    uint32_t i;
    if (cfg == NULL) {
        return;
    }
    (void)memset(cfg, 0, sizeof(*cfg));
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        fill_mcu_slot(&cfg->mcu[i], VCU_MCU_BRAND_UNKNOWN, VCU_BRAND_ID_SRC_NONE);
        cfg->mcu[i].confirmed_safe = false;
        cfg->mcu[i].confirmed_brand = VCU_MCU_BRAND_UNKNOWN;
    }
    cfg->peer.cdcu_layout_id = VCU_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.bdcu_layout_id = VCU_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.bms_layout_id  = VCU_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.tcu_layout_id  = VCU_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.ebs_layout_id  = VCU_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.tgw_layout_id  = VCU_PEER_LAYOUT_UNSPECIFIED;
    cfg->peer.peer_cfg_valid = false;
    cfg->factory_mcu_type_enum = 0xFFU;
    vcu_brand_cfg_refresh_status(cfg);
}

/**
 * @brief Set each motor's brand from the per-motor configuration (F010[15..18]); valid identities are
 *        marked confirmed safe. A NULL array sets all motors UNKNOWN.
 * @param cfg  Brand configuration (NULL ignored).
 * @param per_motor  Brand per motor, index 0..3.
 */
void vcu_brand_cfg_set_per_motor(vcu_brand_cfg_t *cfg,
                                 const vcu_mcu_brand_t per_motor[VCU_MCU_COUNT])
{
    uint32_t i;
    if (cfg == NULL) {
        return;
    }
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        vcu_mcu_brand_t b = (per_motor != NULL) ? per_motor[i] : VCU_MCU_BRAND_UNKNOWN;
        fill_mcu_slot(&cfg->mcu[i], b, VCU_BRAND_ID_SRC_CONFIG_WORD);
        if (cfg->mcu[i].identity_valid) {
            cfg->mcu[i].confirmed_safe = true;
            cfg->mcu[i].confirmed_brand = cfg->mcu[i].brand;
        }
    }
    vcu_brand_cfg_refresh_status(cfg);
}

/**
 * @brief Apply one factory MCU-type enumeration to all four motors and mark valid identities confirmed.
 * @param cfg  Brand configuration (NULL ignored).
 * @param mcu_type_enum  Factory MCU type enumeration.
 */
void vcu_brand_cfg_apply_factory_mcu_type_enum(vcu_brand_cfg_t *cfg, uint8_t mcu_type_enum)
{
    uint32_t i;
    vcu_mcu_brand_t b;
    if (cfg == NULL) {
        return;
    }
    cfg->factory_mcu_type_enum = mcu_type_enum;
    b = vcu_brand_from_factory_mcu_type_enum(mcu_type_enum);
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        fill_mcu_slot(&cfg->mcu[i], b, VCU_BRAND_ID_SRC_FACTORY_ENUM);
        if (cfg->mcu[i].identity_valid) {
            cfg->mcu[i].confirmed_safe = true;
            cfg->mcu[i].confirmed_brand = cfg->mcu[i].brand;
        }
    }
    vcu_brand_cfg_refresh_status(cfg);
}

/**
 * @brief Store the battery-type and ZF-type enumerations and set all peer ECU layouts (CDCU, BDCU,
 *        BMS, TCU, EBS, TGW) to the factory default layout; marks the peer configuration valid.
 * @param cfg  Brand configuration (NULL ignored).
 * @param bat_type_enum  Battery type enumeration.
 * @param zf_type_enum  ZF type enumeration.
 */
void vcu_brand_cfg_set_peer(vcu_brand_cfg_t *cfg,
                            uint8_t bat_type_enum,
                            uint8_t zf_type_enum)
{
    if (cfg == NULL) {
        return;
    }
    cfg->peer.bat_type_enum  = bat_type_enum;
    cfg->peer.zf_type_enum   = zf_type_enum;
    cfg->peer.cdcu_layout_id = VCU_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.bdcu_layout_id = VCU_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.bms_layout_id  = VCU_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.tcu_layout_id  = VCU_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.ebs_layout_id  = VCU_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.tgw_layout_id  = VCU_PEER_LAYOUT_FACTORY_DEFAULT;
    cfg->peer.peer_cfg_valid = true;
}

/**
 * @brief Recompute unknown_mcu_mask and any_unknown_mcu; motors without a valid identity are forced
 *        to UNKNOWN with unknown CAN layout.
 * @param cfg  Brand configuration (NULL ignored).
 */
void vcu_brand_cfg_refresh_status(vcu_brand_cfg_t *cfg)
{
    uint32_t i;
    if (cfg == NULL) {
        return;
    }
    cfg->unknown_mcu_mask = 0U;
    cfg->any_unknown_mcu  = false;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        if (!cfg->mcu[i].identity_valid || (cfg->mcu[i].brand == VCU_MCU_BRAND_UNKNOWN)) {
            cfg->unknown_mcu_mask = (uint16_t)(cfg->unknown_mcu_mask | (uint16_t)(1U << i));
            cfg->any_unknown_mcu  = true;
            cfg->mcu[i].brand     = VCU_MCU_BRAND_UNKNOWN;
            cfg->mcu[i].identity_valid = false;
            cfg->mcu[i].can_layout_id  = VCU_MCU_CAN_LAYOUT_UNKNOWN;
            cfg->mcu[i].name = "UNKNOWN";
        }
    }
}

/**
 * @brief Tell whether command frames may be sent to a motor: its identity must be valid and use the
 *        factory common CAN layout. UNKNOWN motors are not transmitted to.
 * @param cfg  Brand configuration.
 * @param motor_idx  Motor index 0..3.
 * @return true if transmission is allowed.
 */
bool vcu_brand_cfg_mcu_tx_allowed(const vcu_brand_cfg_t *cfg, uint32_t motor_idx)
{
    if ((cfg == NULL) || (motor_idx >= VCU_MCU_COUNT)) {
        return false;
    }
    return cfg->mcu[motor_idx].identity_valid &&
           (cfg->mcu[motor_idx].can_layout_id == VCU_MCU_CAN_LAYOUT_FACTORY_COMMON);
}

/**
 * @brief Mark a motor's current valid brand as the confirmed safe brand used by the adaptation policy.
 * @param cfg  Brand configuration.
 * @param motor_idx  Motor index 0..3.
 */
void vcu_brand_cfg_confirm_safe(vcu_brand_cfg_t *cfg, uint32_t motor_idx)
{
    if ((cfg == NULL) || (motor_idx >= VCU_MCU_COUNT)) {
        return;
    }
    if (cfg->mcu[motor_idx].identity_valid) {
        cfg->mcu[motor_idx].confirmed_safe = true;
        cfg->mcu[motor_idx].confirmed_brand = cfg->mcu[motor_idx].brand;
    }
}

/**
 * @brief Try to adapt one motor to an observed brand. Unknown proposals isolate the motor; a change
 *        while the vehicle is moving keeps the last confirmed safe brand; at standstill an observation
 *        that disagrees with a locked configuration keeps the confirmed brand; otherwise the
 *        observation is accepted and confirmed.
 * @param cfg  Brand configuration.
 * @param motor_idx  Motor index 0..3.
 * @param proposed  Observed brand.
 * @param vehicle_moving  true if the vehicle is moving.
 * @return Adaptation result (accepted, rejected keep safe, rejected isolate).
 */
vcu_brand_adapt_result_t vcu_brand_cfg_try_adapt(vcu_brand_cfg_t *cfg,
                                                 uint32_t motor_idx,
                                                 vcu_mcu_brand_t proposed,
                                                 bool vehicle_moving)
{
    vcu_mcu_brand_t resolved;
    vcu_mcu_brand_t current;
    vcu_mcu_brand_slot_t *slot;

    if ((cfg == NULL) || (motor_idx >= VCU_MCU_COUNT)) {
        return VCU_BRAND_ADAPT_REJECTED_ISOLATE;
    }
    slot = &cfg->mcu[motor_idx];
    current = slot->brand;
    resolved = vcu_brand_cfg_resolve_mcu(proposed);

    /* Implausible / unknown proposal: isolate (never assume Grebo) */
    if (resolved == VCU_MCU_BRAND_UNKNOWN) {
        fill_mcu_slot(slot, VCU_MCU_BRAND_UNKNOWN, VCU_BRAND_ID_SRC_NONE);
        record_conflict(cfg, motor_idx,
                        (proposed == VCU_MCU_BRAND_UNKNOWN) ?
                            VCU_BRAND_CONFLICT_UNKNOWN_ID : VCU_BRAND_CONFLICT_IMPLAUSIBLE,
                        VCU_BRAND_ADAPT_REJECTED_ISOLATE,
                        proposed, VCU_MCU_BRAND_UNKNOWN);
        vcu_brand_cfg_refresh_status(cfg);
        return VCU_BRAND_ADAPT_REJECTED_ISOLATE;
    }

    /* Runtime change while moving: keep last confirmed safe; do not switch */
    if (vehicle_moving && (resolved != current)) {
        if (slot->confirmed_safe &&
            (slot->confirmed_brand != VCU_MCU_BRAND_UNKNOWN)) {
            fill_mcu_slot(slot, slot->confirmed_brand, slot->id_source);
            record_conflict(cfg, motor_idx, VCU_BRAND_CONFLICT_RUNTIME_CHANGE,
                            VCU_BRAND_ADAPT_REJECTED_KEEP_SAFE,
                            proposed, slot->confirmed_brand);
            vcu_brand_cfg_refresh_status(cfg);
            return VCU_BRAND_ADAPT_REJECTED_KEEP_SAFE;
        }
        fill_mcu_slot(slot, VCU_MCU_BRAND_UNKNOWN, VCU_BRAND_ID_SRC_NONE);
        record_conflict(cfg, motor_idx, VCU_BRAND_CONFLICT_RUNTIME_CHANGE,
                        VCU_BRAND_ADAPT_REJECTED_ISOLATE,
                        proposed, VCU_MCU_BRAND_UNKNOWN);
        vcu_brand_cfg_refresh_status(cfg);
        return VCU_BRAND_ADAPT_REJECTED_ISOLATE;
    }

    /* Config vs observed conflict at standstill: keep confirmed if present, else isolate */
    if (slot->confirmed_safe &&
        (slot->confirmed_brand != VCU_MCU_BRAND_UNKNOWN) &&
        (resolved != slot->confirmed_brand) &&
        (slot->id_source == VCU_BRAND_ID_SRC_CONFIG_WORD ||
         slot->id_source == VCU_BRAND_ID_SRC_FACTORY_ENUM)) {
        /* Observed adaptation disagrees with locked config — robustness wins */
        fill_mcu_slot(slot, slot->confirmed_brand, slot->id_source);
        record_conflict(cfg, motor_idx, VCU_BRAND_CONFLICT_CFG_VS_OBSERVED,
                        VCU_BRAND_ADAPT_REJECTED_KEEP_SAFE,
                        proposed, slot->confirmed_brand);
        vcu_brand_cfg_refresh_status(cfg);
        return VCU_BRAND_ADAPT_REJECTED_KEEP_SAFE;
    }

    /* Valid adaptation path (standstill / same brand refresh) */
    fill_mcu_slot(slot, resolved, VCU_BRAND_ID_SRC_ADAPT_OBS);
    slot->confirmed_safe = true;
    slot->confirmed_brand = resolved;
    vcu_brand_cfg_refresh_status(cfg);
    return VCU_BRAND_ADAPT_ACCEPTED;
}

/**
 * @brief Return the most recent brand conflict record.
 * @param cfg  Brand configuration.
 * @return Pointer to the last conflict, or NULL if cfg is NULL.
 */
const vcu_brand_conflict_event_t *vcu_brand_cfg_last_conflict(const vcu_brand_cfg_t *cfg)
{
    if (cfg == NULL) {
        return NULL;
    }
    return &cfg->last_conflict;
}
