/**
 * @file    vcu_brand_cfg.h
 * @brief   Per-device multi-brand profile + adaptivity/robustness policy
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Factory evidence (WH11_12_15_VDC_V1_1_03L_GLB_BW.c / V02_50_03L_HD_BW.c):
 * - Brand is selected by calibration words, NOT by inventing CAN fingerprints.
 * - C_FD_VehCfg_MCUType_enum: 0 -> Esprin_legacyHD cutoff 78 C; nonzero -> Grebo_GLB cutoff 95 C
 *   (GLB.c L123214-L123218). Factory word is vehicle-level; Gen 2 extends to per-motor.
 * - GeLeBo_pump_pwm_Ctl: 0 Esprin temp-tier pump; 1 Grebo Ready-override pump (GLB.c L75439-L75482).
 * - VehConfig_BatType_eunm / VehConfig_ZFType_eunm differ across Grebo vs Esprin archives.
 * - CDCU/BDCU/EBS/TCU/TGW: no brand-variant CAN layout found between Grebo and Esprin builds.
 * - 0x18042774: data[0]=SW ver, data[1]=HW ver, data[2]=CoolingWaterTemp (GLB.c L32915-L32929).
 *
 * Adaptivity vs robustness (Wen Han 2026-12-29): both required; on conflict, robustness/safety wins.
 */
#ifndef VCU_BRAND_CFG_H
#define VCU_BRAND_CFG_H

#include "vcu_types.h"
#include "vcu_config.h"

#ifndef VCU_MCU_COUNT
#define VCU_MCU_COUNT (4U) /* Number of drive motors / MCUs on the vehicle */
#endif

#define VCU_FACTORY_MCU_TYPE_ESPRIN (0U) /* Factory C_FD_VehCfg_MCUType_enum value 0: Esprin (伊斯普林) */
#define VCU_FACTORY_MCU_TYPE_GREBO  (1U) /* Factory C_FD_VehCfg_MCUType_enum nonzero/1: Grebo (格雷博) */

#define VCU_MCU_CAN_LAYOUT_FACTORY_COMMON (0U) /* MCU CAN layout id: factory common layout */
#define VCU_MCU_CAN_LAYOUT_UNKNOWN        (255U) /* MCU CAN layout id: unknown layout */

#define VCU_PEER_LAYOUT_FACTORY_DEFAULT (0U) /* Peer ECU CAN layout id: factory default */
#define VCU_PEER_LAYOUT_UNSPECIFIED     (255U) /* Peer ECU CAN layout id: unspecified */

typedef enum {
    VCU_BRAND_ID_SRC_NONE         = 0U,
    VCU_BRAND_ID_SRC_CONFIG_WORD  = 1U,
    VCU_BRAND_ID_SRC_FACTORY_ENUM = 2U,
    VCU_BRAND_ID_SRC_ADAPT_OBS    = 3U  /* adapted from observed identity (standstill only) */
} vcu_brand_id_src_t;

typedef enum {
    VCU_BRAND_CONFLICT_NONE            = 0U,
    VCU_BRAND_CONFLICT_CFG_VS_OBSERVED = 1U, /* config word != observed identity */
    VCU_BRAND_CONFLICT_RUNTIME_CHANGE  = 2U, /* brand change requested while moving */
    VCU_BRAND_CONFLICT_IMPLAUSIBLE     = 3U, /* illegal / out-of-range brand value */
    VCU_BRAND_CONFLICT_UNKNOWN_ID      = 4U  /* unknown -> isolate */
} vcu_brand_conflict_kind_t;

typedef enum {
    VCU_BRAND_ADAPT_ACCEPTED           = 0U,
    VCU_BRAND_ADAPT_REJECTED_KEEP_SAFE = 1U,
    VCU_BRAND_ADAPT_REJECTED_ISOLATE   = 2U
} vcu_brand_adapt_result_t;

typedef struct {
    vcu_brand_conflict_kind_t kind;
    vcu_brand_adapt_result_t  action;
    uint8_t                   motor_idx;
    vcu_mcu_brand_t           attempted;
    vcu_mcu_brand_t           kept;
    uint32_t                  total_conflicts;
} vcu_brand_conflict_event_t;

typedef struct {
    vcu_mcu_brand_t    brand;
    vcu_brand_id_src_t id_source;
    uint8_t            can_layout_id;
    bool               identity_valid;
    bool               gelebo_pump_pwm_ctl;
    float              overtemp_cutoff_c;
    const char        *name;
    bool               confirmed_safe;     /* last confirmed safe brand locked */
    vcu_mcu_brand_t    confirmed_brand;    /* used when adaptation is rejected */
} vcu_mcu_brand_slot_t;

typedef struct {
    uint8_t bat_type_enum;
    uint8_t zf_type_enum;
    uint8_t cdcu_layout_id;
    uint8_t bdcu_layout_id;
    uint8_t bms_layout_id;
    uint8_t tcu_layout_id;
    uint8_t ebs_layout_id;
    uint8_t tgw_layout_id;
    bool    peer_cfg_valid;
} vcu_peer_brand_cfg_t;

typedef struct {
    vcu_mcu_brand_slot_t      mcu[VCU_MCU_COUNT];
    vcu_peer_brand_cfg_t      peer;
    uint8_t                   factory_mcu_type_enum;
    uint16_t                  unknown_mcu_mask;
    bool                      any_unknown_mcu;
    vcu_brand_conflict_event_t last_conflict;
} vcu_brand_cfg_t;

/**
 * @brief Initialise the brand configuration with all four motors UNKNOWN (isolated), peer ECU layouts
 *        unspecified and factory MCU type 0xFF, then refresh the unknown-motor status.
 * @param cfg  Brand configuration (NULL ignored).
 */
void vcu_brand_cfg_init_unknown(vcu_brand_cfg_t *cfg);

/**
 * @brief Set each motor's brand from the per-motor configuration (F010[15..18]); valid identities are
 *        marked confirmed safe. A NULL array sets all motors UNKNOWN.
 * @param cfg  Brand configuration (NULL ignored).
 * @param per_motor  Brand per motor, index 0..3.
 */
void vcu_brand_cfg_set_per_motor(vcu_brand_cfg_t *cfg,
                                 const vcu_mcu_brand_t per_motor[VCU_MCU_COUNT]);

/**
 * @brief Apply one factory MCU-type enumeration to all four motors and mark valid identities confirmed.
 * @param cfg  Brand configuration (NULL ignored).
 * @param mcu_type_enum  Factory MCU type enumeration.
 */
void vcu_brand_cfg_apply_factory_mcu_type_enum(vcu_brand_cfg_t *cfg, uint8_t mcu_type_enum);

/**
 * @brief Store the battery-type and ZF-type enumerations and set all peer ECU layouts (CDCU, BDCU,
 *        BMS, TCU, EBS, TGW) to the factory default layout; marks the peer configuration valid.
 * @param cfg  Brand configuration (NULL ignored).
 * @param bat_type_enum  Battery type enumeration.
 * @param zf_type_enum  ZF type enumeration.
 */
void vcu_brand_cfg_set_peer(vcu_brand_cfg_t *cfg,
                            uint8_t bat_type_enum,
                            uint8_t zf_type_enum);

/**
 * @brief Recompute unknown_mcu_mask and any_unknown_mcu; motors without a valid identity are forced
 *        to UNKNOWN with unknown CAN layout.
 * @param cfg  Brand configuration (NULL ignored).
 */
void vcu_brand_cfg_refresh_status(vcu_brand_cfg_t *cfg);

/**
 * @brief Tell whether command frames may be sent to a motor: its identity must be valid and use the
 *        factory common CAN layout. UNKNOWN motors are not transmitted to.
 * @param cfg  Brand configuration.
 * @param motor_idx  Motor index 0..3.
 * @return true if transmission is allowed.
 */
bool vcu_brand_cfg_mcu_tx_allowed(const vcu_brand_cfg_t *cfg, uint32_t motor_idx);

/**
 * @brief Validate a configured MCU brand. Grebo and Esprin (legacy) are returned unchanged; Generic
 *        and illegal values resolve to UNKNOWN so the motor is isolated instead of silently assumed.
 * @param configured  Configured brand.
 * @return Resolved brand or VCU_MCU_BRAND_UNKNOWN.
 */
vcu_mcu_brand_t vcu_brand_cfg_resolve_mcu(vcu_mcu_brand_t configured);

/**
 * @brief Convert the factory MCU-type enumeration to the MCU brand (Esprin legacy or Grebo);
 *        unknown values give UNKNOWN.
 * @param mcu_type_enum  Factory MCU type enumeration.
 * @return MCU brand.
 */
vcu_mcu_brand_t vcu_brand_from_factory_mcu_type_enum(uint8_t mcu_type_enum);
/**
 * @brief Convert an MCU brand back to the factory MCU-type enumeration.
 * @param brand  MCU brand.
 * @return Factory enumeration, or 0xFF for UNKNOWN/unsupported brands.
 */
uint8_t         vcu_factory_mcu_type_enum_from_brand(vcu_mcu_brand_t brand);

/**
 * @brief Mark a motor's current valid brand as the confirmed safe brand used by the adaptation policy.
 * @param cfg  Brand configuration.
 * @param motor_idx  Motor index 0..3.
 */
void vcu_brand_cfg_confirm_safe(vcu_brand_cfg_t *cfg, uint32_t motor_idx);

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
                                                 bool vehicle_moving);

/**
 * @brief Return the most recent brand conflict record.
 * @param cfg  Brand configuration.
 * @return Pointer to the last conflict, or NULL if cfg is NULL.
 */
const vcu_brand_conflict_event_t *vcu_brand_cfg_last_conflict(const vcu_brand_cfg_t *cfg);

#endif /* VCU_BRAND_CFG_H */
