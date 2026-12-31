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
#define VCU_MCU_COUNT (4U)
#endif

#define VCU_FACTORY_MCU_TYPE_ESPRIN (0U)
#define VCU_FACTORY_MCU_TYPE_GREBO  (1U)

#define VCU_MCU_CAN_LAYOUT_FACTORY_COMMON (0U)
#define VCU_MCU_CAN_LAYOUT_UNKNOWN        (255U)

#define VCU_PEER_LAYOUT_FACTORY_DEFAULT (0U)
#define VCU_PEER_LAYOUT_UNSPECIFIED     (255U)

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

void vcu_brand_cfg_init_unknown(vcu_brand_cfg_t *cfg);

void vcu_brand_cfg_set_per_motor(vcu_brand_cfg_t *cfg,
                                 const vcu_mcu_brand_t per_motor[VCU_MCU_COUNT]);

void vcu_brand_cfg_apply_factory_mcu_type_enum(vcu_brand_cfg_t *cfg, uint8_t mcu_type_enum);

void vcu_brand_cfg_set_peer(vcu_brand_cfg_t *cfg,
                            uint8_t bat_type_enum,
                            uint8_t zf_type_enum);

void vcu_brand_cfg_refresh_status(vcu_brand_cfg_t *cfg);

bool vcu_brand_cfg_mcu_tx_allowed(const vcu_brand_cfg_t *cfg, uint32_t motor_idx);

vcu_mcu_brand_t vcu_brand_cfg_resolve_mcu(vcu_mcu_brand_t configured);

vcu_mcu_brand_t vcu_brand_from_factory_mcu_type_enum(uint8_t mcu_type_enum);
uint8_t         vcu_factory_mcu_type_enum_from_brand(vcu_mcu_brand_t brand);

/* Mark current valid brand as confirmed-safe (call after standstill bring-up). */
void vcu_brand_cfg_confirm_safe(vcu_brand_cfg_t *cfg, uint32_t motor_idx);

/**
 * Try to adapt one motor brand from config/observed identity.
 * vehicle_moving: if true, runtime brand changes are rejected (keep confirmed / isolate).
 * Robustness wins over adaptivity on conflict/unknown/implausible.
 */
vcu_brand_adapt_result_t vcu_brand_cfg_try_adapt(vcu_brand_cfg_t *cfg,
                                                 uint32_t motor_idx,
                                                 vcu_mcu_brand_t proposed,
                                                 bool vehicle_moving);

const vcu_brand_conflict_event_t *vcu_brand_cfg_last_conflict(const vcu_brand_cfg_t *cfg);

#endif /* VCU_BRAND_CFG_H */
