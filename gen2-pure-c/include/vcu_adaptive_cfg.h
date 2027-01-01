/**
 * @file    vcu_adaptive_cfg.h
 * @brief   Gen 2 VCU Adaptive Configuration Framework (Grebo-Only, Gen 1-Compatible F010,
 *          Single Global QCM_BatCompareV, Universal EBS-vs-Motor Speed Cross-Check,
 *          Worldwide Single Image (no CN/OS software split), WH11 EP1-3 Fixture)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Key decisions (Wen Han / powertrain HW check 2026-12-29):
 * - Gen 2 is 格雷博 (Grebo) ONLY. MCU supplier auto-detect & Esprin active paths retired
 *   (inert stub retained for API compatibility; safe zero-torque startup until Grebo Ready).
 * - DID 0xF010 uses the EXACT Gen 1 20-byte EEPROM layout (READWRITE) so a reflashed Gen 1
 *   truck keeps its existing EOL config untouched:
 *     [0]  BatType       (1..7)
 *     [1]  MotType       (2=M3+M4, 3=M1+M2+M4 no MCU3, 4=M1..M4, 5=M1+M4)
 *     [2]  EPType
 *     [3]  FcuType
 *     [4]  LCC2Type      (left port:  0=GB, 1=CCS1, 2=CCS2, 3=MCS)
 *     [5]  RCC2Type      (right port: 0=GB, 1=CCS1, 2=CCS2, 3=MCS)
 *     [6]  TCUdbc
 *     [7]  CMUFltCodeVer
 *     [8]  AreaType      (0=GB, 1=US, 2=EU 90km/h, 3=AU 100km/h, 4=Chile 85km/h)
 *     [9]  DoublechgType (0=single, 1=dual)
 *     [10] HWType
 *     [11] TireRadius    (0=Giti 0.520m, 1=Goodyear 0.498m, 2=Michelin 0.495m, 3=Michelin2 0.510m)
 *     [12] ZFType        (0=Kormee brakes, 1=ZF)
 *     [13] unnamed_13    (likely LtSnsr — UNVERIFIED, do not rely on)
 *     [14] unnamed_14    (likely CANThreewv — UNVERIFIED, do not rely on)
 *     [15..19] unused / reserved for genuinely NEW Gen 2-only fields (verified=false)
 * - QCM_BatCompareV: ONE single global threshold for ALL battery types (no CN/OS or LFP/NCM split).
 * - EBS vehicle speed available universally on every truck; cross-checked against motor speed.
 * - Wen Han 2026-12-29: 「没有全球统一，现在可以改，现在就应该改」「全球统一很重要，所有的都应该」
 *   → ONE worldwide software image. AreaType F010[8] only selects legal max-speed limits & labels;
 *     it must NEVER fork control logic, CAN acceptance, torque/regen/QCM calibrations, or F195.
 */
#ifndef VCU_ADAPTIVE_CFG_H
#define VCU_ADAPTIVE_CFG_H

#include "vcu_types.h"
#include "vcu_config.h"
#include "vcu_brand_cfg.h"
#include "vcu_can_if.h"
#include "vcu_charge_gun_detect.h"
#include "vcu_nvm_eeprom.h"

/* ==========================================================================
 * 1. Exact Gen 1 20-Byte F010 EOL Layout (READWRITE EEPROM @ 0x0148)
 *    Verified from WH11_12_15_VDC_V1_1_03L_GLB_BW.c L166046-166080 & 配置字.txt
 * ========================================================================== */
#define VCU_F010_IDX_BAT_TYPE        (0U)
#define VCU_F010_IDX_MOT_TYPE        (1U) /* F010[1]: motor configuration (MotType: 2/3/4 motors and which motors) */
#define VCU_F010_IDX_EP_TYPE         (2U) /* F010[2]: EP type configuration byte */
#define VCU_F010_IDX_FCU_TYPE        (3U) /* F010[3]: FCU type configuration byte */
#define VCU_F010_IDX_LCC2_TYPE       (4U) /* Left charge port standard */
#define VCU_F010_IDX_RCC2_TYPE       (5U) /* Right charge port standard */
#define VCU_F010_IDX_TCU_DBC         (6U) /* F010[6]: TCU DBC/configuration byte */
#define VCU_F010_IDX_CMU_FLT_VER     (7U) /* F010[7]: CMU fault-code version */
#define VCU_F010_IDX_AREA_TYPE       (8U) /* Market + speed limit source */
#define VCU_F010_IDX_DOUBLECHG_TYPE  (9U) /* F010[9]: dual charge gun flag (nonzero = dual gun) */
#define VCU_F010_IDX_HW_TYPE         (10U) /* F010[10]: hardware type configuration byte */
#define VCU_F010_IDX_TIRE_RADIUS     (11U) /* F010[11]: tire rolling radius selection (see vcu_f010_tire_radius_t) */
#define VCU_F010_IDX_ZF_TYPE         (12U) /* F010[12]: brake system type (0 Kormee, 1 ZF) */
#define VCU_F010_IDX_UNNAMED_13      (13U) /* Likely LtSnsr — UNVERIFIED */
#define VCU_F010_IDX_UNNAMED_14      (14U) /* Likely CANThreewv — UNVERIFIED */
#define VCU_F010_IDX_GEN2_RESV_START (15U) /* [15..19] reserved for Gen 2-only fields (verified=false) */

/* F010[15]=MCU1, [16]=MCU2, [17]=MCU3, [18]=MCU4.
 * 0x00/0x01 = Grebo, 0x02 = Esprin, other = UNKNOWN for that motor only. */
#define VCU_F010_IDX_MCU_BRAND       (15U)
#define VCU_F010_MCU_BRAND_GREBO     (0x00U) /* F010[15..18] code 0x00: Grebo (格雷博) MCU */
#define VCU_F010_MCU_BRAND_GREBO_EXPLICIT (0x01U) /* F010[15..18] code 0x01: Grebo (格雷博) MCU, explicit */
#define VCU_F010_MCU_BRAND_ESPRIN    (0x02U) /* F010[15..18] code 0x02: Esprin (伊斯普林) MCU */
#define VCU_F010_MCU_BRAND_UNKNOWN_CODE (0xFFU) /* Reported brand code 0xFF: MCU brand unknown */

/* [0] BatType enum */
typedef enum {
    VCU_BAT_AVIC_LEP_4PACK = 1U,
    VCU_BAT_EVE_NCM_6PACK  = 2U,
    VCU_BAT_AVIC_NCM_6PACK = 3U,
    VCU_BAT_AVIC_NCM_4PACK = 4U,
    VCU_BAT_AVIC_LFP_2PACK = 5U,
    VCU_BAT_E800_LFP_4PACK = 6U,
    VCU_BAT_E800_LFP_2PACK = 7U
} vcu_f010_bat_type_t;

/* [1] MotType enum (1-based motor numbering: M1=idx0, M2=idx1, M3=idx2, M4=idx3) */
typedef enum {
    VCU_MOT_2_M34   = 2U, /* 2 motors: M3 + M4 (indices 2, 3) */
    VCU_MOT_3_M124  = 3U, /* 3 motors: M1 + M2 + M4 (indices 0, 1, 3; NO MCU3) */
    VCU_MOT_4_M1234 = 4U, /* 4 motors: M1 + M2 + M3 + M4 (indices 0, 1, 2, 3) */
    VCU_MOT_2_M14   = 5U  /* 2 motors: M1 + M4 (indices 0, 3) */
} vcu_f010_mot_type_t;

/* [8] AreaType enum — F010 legal speed / limiter mandate ONLY
 * Source: /workspace/hom-47-limiter/limiter-table.csv (homologation 2026-12-29)
 * Wen policy: set limiter ONLY where mandated==yes; mandated==no => NO limiter;
 * mandated==unknown (UAE) => HOLD (no limiter invented, not claimed unlimited).
 * Codes 0..4 keep 配置字.txt numbering for existing trucks; 5..10 are Gen2 extensions. */
typedef enum {
    VCU_AREA_GB       = 0U, /* China general freight: mandated=no => unlimited (GB 7258-2026 §10.5.3) */
    VCU_AREA_US       = 1U, /* US federal & all states: mandated=no => unlimited */
    VCU_AREA_EU       = 2U, /* EU/NO/CH/LI/UK: mandated=yes => 90 km/h */
    VCU_AREA_AU       = 3U, /* Australia: mandated=yes => 100 km/h */
    VCU_AREA_CHILE    = 4U, /* Chile: mandated=no => unlimited */
    VCU_AREA_AR       = 5U, /* Argentina: mandated=yes => 90 km/h (±3% device tol. noted) */
    VCU_AREA_IL       = 6U, /* Israel: mandated=yes => 85 km/h (reg. 364E(b)) */
    VCU_AREA_CA_LIMIT = 7U, /* Canada ON/QC/BC: mandated=yes => 105 km/h */
    VCU_AREA_CN_DG    = 8U, /* China dangerous-goods trucks: mandated=yes => 80 km/h */
    VCU_AREA_NZ       = 9U, /* New Zealand: mandated=no => unlimited */
    VCU_AREA_UAE      = 10U, /* UAE: mandated=unknown (查不到) => HOLD */
    VCU_AREA_COUNT    = 11U
} vcu_f010_area_type_t;

/* [11] TireRadius enum */
typedef enum {
    VCU_TIRE_GITI_0520      = 0U, /* 0.520 m */
    VCU_TIRE_GOODYEAR_0498  = 1U, /* 0.498 m */
    VCU_TIRE_MICHELIN_0495  = 2U, /* 0.495 m */
    VCU_TIRE_MICHELIN2_0510 = 3U  /* 0.510 m */
} vcu_f010_tire_radius_t;

/* [12] ZFType enum */
typedef enum {
    VCU_BRAKE_KORMEE = 0U,
    VCU_BRAKE_ZF     = 1U
} vcu_f010_zf_type_t;

/* Gen 1 calibration override for MotType: applies ONLY when > 0 (default 0) */
extern volatile uint8_t C_FD_VehCfg_MotType_enum_Val;

typedef struct {
    /* Exact 20-byte Gen 1 fields */
    uint8_t              bat_type;        /* [0] */
    uint8_t              mot_type;        /* [1] raw F010 byte */
    uint8_t              eff_mot_type;    /* Effective MotType after C_FD_VehCfg_MotType_enum_Val */
    uint8_t              motor_active_mask;   /* Effective bitmask: bit0=MCU1 .. bit3=MCU4 */
    uint8_t              motor_mask_override; /* Explicit DID 0xF014 mask (0=unset/use F010, 0x01..0x0F=override) */
    uint8_t              motor_count;         /* Active motor count (1..4) */
    uint8_t              ep_type;         /* [2] */
    uint8_t              fcu_type;        /* [3] */
    uint8_t              lcc2_type;       /* [4] left port: CHG_GUN_CFG_* */
    uint8_t              rcc2_type;       /* [5] right port: CHG_GUN_CFG_* */
    uint8_t              tcu_dbc;         /* [6] */
    uint8_t              cmu_flt_code_ver;/* [7] */
    vcu_f010_area_type_t area_type;       /* [8] */
    bool                 double_chg_type; /* [9] */
    uint8_t              hw_type;         /* [10] */
    uint8_t              tire_radius_enum;/* [11] */
    float                tire_radius_m;   /* Decoded rolling radius (m) */
    uint8_t              zf_type;         /* [12] 0=Kormee, 1=ZF */
    uint8_t              unnamed_13;      /* [13] VERIFIED: VehConfig_LtSnsr_eunm (Gen 1 CN L166061, L66305) */
    uint8_t              unnamed_14;      /* [14] VERIFIED: VehConfig_CANThreewv_eunm (Gen 1 CN L166062, L66315) */
    bool                 unnamed_13_14_verified; /* TRUE: verified directly from Gen 1 C source */
    uint8_t              gen2_resv[5];    /* [15..19] UNVERIFIED Gen 2-only reserved */

    /* Derived runtime parameters (from AreaType & LCC2/RCC2) */
    float                max_speed_limit_kmh; /* >0 when limiter_enabled; else 0 (no limiter) */
    bool                 limiter_enabled;     /* false = no road-speed limiter (no-mandate or HOLD) */
    bool                 mandated_unknown;    /* true = UAE HOLD; do not treat as unlimited policy */
    uint8_t              port_chg_std[CHG_GUN_NUM_PORTS];
    bool                 valid;
} vcu_f010_cfg_t;

typedef struct {
    vcu_f010_area_type_t area_type;
    const char          *area_name;
    float                max_speed_limit_kmh; /* >0 only when limiter_enabled */
    bool                 limiter_enabled;     /* Wen 2026-12-29: only where law mandates */
    bool                 mandated_unknown;    /* HOLD row (UAE 查不到) */
} vcu_area_profile_t;

/* ==========================================================================
 * 2. Worldwide Grebo Control Parameters (ONE image, ONE behavior)
 *    Former Gen 1 CN/OS software forks collapsed per Wen 2026-12-29.
 *    Legal AreaType speed limits stay in g_area_table / F010[8] (not here).
 * ========================================================================== */
typedef struct {
    const char *f195_sw_str;                /* Date-based VCU_SW_VERSION — identical worldwide */
    bool        rx_air_susp_18fe582f_en;    /* Always true: accept 0x18FE582F on every truck */
    float       m3_drv_trq_max_limit_init;  /* Single-motor drive ceiling (Nm); Gen1 M1/M2/M3/DrvTrqMax_initial=500 */
    float       m23_drv_trq_max_limit;      /* MCU2/3 final-stage drive ceiling (Nm); Gen1 DrvTrqMax2_Limit=480 */
    float       regen_trq_max_limit;        /* Regen torque ceiling (Nm); Gen1 Ren_TrqMax_Limit=500 */
    float       motor_hw_peak_trq_nm;       /* Motor HW peak (Nm); TZ230XSSW001=550; absolute upper */
    float       ren_max_soc_available_pct;  /* Worldwide regen SOC available threshold (%) */
    float       ren_max_soc_out_delay_pct;  /* Worldwide regen SOC out-delay hysteresis (%) */
    uint8_t     qc_recovery_level_open;     /* Worldwide QC recovery open flag */
    bool        service_can_diff_verified;  /* TRUE: Gen1 Service_CAN CN-vs-OS = only +0x18FE582F */
} vcu_grebo_world_params_t;

/* ==========================================================================
 * 3. Per-Port Charge-Gun CAN Mapping (EVCC SIF 0x1C3FF456)
 *    - WH13/14: Port 1 -> CAN_CTRL_C @ 250k, Port 2 -> CAN_CTRL_B @ 250k (direct, NOT T-GW)
 *    - WH11 (EP1-3): BOTH ports on 充电PCAN1 — marked verified=false for WH11
 * ========================================================================== */
#define VCU_CAN_ID_EVCC_SIF          (0x1C3FF456UL)

typedef struct {
    uint8_t          port_idx;
    vcu_can_ctrl_t   sif_can_ctrl;
    uint32_t         evcc_sif_id;
    vcu_can_ctrl_t   gbt_can_ctrl;
    uint32_t         baud_kbps;
    bool             direct_ctrl_can;
    bool             verified;       /* true for WH13/14; false for WH11 dual-port on PCAN1 */
    const char      *port_label;
} vcu_chg_port_can_map_t;

/* ==========================================================================
 * 4. Grebo-Only Startup Gate (Supplier Auto-Detect Retired — Inert Stub)
 *    Safe startup: ZERO torque until Grebo MCU reports Ready/valid.
 *    Esprin paths & supplier-identification gating are RETIRED per Wen (2026-12-29).
 * ========================================================================== */
typedef enum {
    VCU_SUPP_ST_INIT       = 0U,
    VCU_SUPP_ST_GREBO_WAIT = 1U, /* Waiting for Grebo MCU online/valid */
    VCU_SUPP_ST_READY      = 2U  /* Grebo MCU ready — torque permitted */
} vcu_supp_detect_state_t;

typedef struct {
    bool     mcu_online[VCU_MCU_COUNT];
    uint8_t  motor_active_mask;
} vcu_supp_detect_in_t;

typedef struct {
    vcu_supp_detect_state_t veh_state;
    vcu_mcu_brand_t         motor_brand[VCU_MCU_COUNT]; /* Always GREBO for active motors */
    bool                    torque_inhibit;             /* Safe startup: true until active Grebo MCUs online */
} vcu_supp_detect_out_t;

typedef struct {
    bool initialized;
    bool grebo_ready;
} vcu_supp_detect_ctx_t;

/* ==========================================================================
 * 5. Single Global QCM_BatCompareV (NO CN/OS split, NO LFP/NCM split)
 *    While QCM_ChrMode == 1 or 2, compute max-min of active parallel pack total voltages.
 *    If spread >= single global threshold for 20 consecutive cycles -> QCM_BatCompareVOverflag.
 * ========================================================================== */
#define VCU_QCM_PACK_MAX_COUNT       (6U)
#define VCU_QCM_DEBOUNCE_CYCLES      (20U) /* Consecutive cycles the pack voltage spread must stay >= threshold before QCM_BatCompareVOverflag */

typedef struct {
    float threshold_v;    /* Single global threshold for ALL battery types — TODO(powertrain) */
    bool  verified;       /* FALSE until powertrain confirms exact calibration value */
} vcu_qcm_cal_t;

extern volatile vcu_qcm_cal_t g_vcu_qcm_bat_compare_cal;

typedef struct {
    uint8_t qcm_chr_mode;                       /* 0=idle, 1/2=fast charge active */
    uint8_t pack_count;                         /* Active parallel packs (2..6) */
    float   pack_volt_v[VCU_QCM_PACK_MAX_COUNT];/* Parallel pack total voltages (V) */
    bool    pack_valid[VCU_QCM_PACK_MAX_COUNT];
} vcu_qcm_compare_in_t;

typedef struct {
    float    voltage_spread_v;
    float    active_threshold_v;
    uint16_t consecutive_cnt;
    bool     over_flag; /* QCM_BatCompareVOverflag */
} vcu_qcm_compare_out_t;

typedef struct {
    uint16_t consecutive_cnt;
    bool     over_flag;
} vcu_qcm_compare_ctx_t;

/* ==========================================================================
 * 6. Universal EBS-vs-Motor Vehicle Speed Cross-Check (All Markets)
 *    Replaces Gen 1 domestic-only C_SC_EBSVehSpd_Swt/Val gating.
 * ========================================================================== */
typedef struct {
    float    discrepancy_thresh_kmh; /* TODO(powertrain): confirm plausibility threshold */
    uint16_t debounce_ms;            /* TODO(powertrain): confirm debounce time */
    bool     verified;               /* FALSE until powertrain calibrates */
} vcu_spd_xchk_cal_t;

extern volatile vcu_spd_xchk_cal_t g_vcu_spd_xchk_cal;

typedef struct {
    float    ebs_speed_kmh;
    bool     ebs_speed_valid;
    float    motor_speed_kmh;
    bool     motor_speed_valid;
    uint16_t dt_ms;
} vcu_spd_xchk_in_t;

typedef struct {
    float    fused_speed_kmh;
    float    discrepancy_kmh;
    bool     plausibility_fault;
    bool     ebs_used;
    bool     motor_used;
} vcu_spd_xchk_out_t;

typedef struct {
    uint16_t fault_ms;
    bool     fault_latched;
} vcu_spd_xchk_ctx_t;

/* ==========================================================================
 * 7. Suzhou EP1-3 (WH11) Documented Test Fixture (VIN PENDING / UNCONFIRMED)
 *    HW check found WH11-EP1-3 VIN LJ1ER4DU4R3301121 (plate 皖A01983D), which
 *    CONFLICTS with preflight VIN LJ1ER4DU5R3301080 — do NOT hardcode either as fact.
 * ========================================================================== */
typedef struct {
    const char *truck_label;
    const char *platform;
    const char *vin_status;        /* "PENDING_UNCONFIRMED_CONFLICT_3301121_VS_3301080" */
    bool        vin_confirmed;     /* Always false until Wen confirms */
    uint8_t     f010[VCU_NVM_F010_LEN];
    bool        wh11_chg_map_verified; /* Always false: WH11 has both ports on 充电PCAN1 */
} vcu_truck_fixture_t;

/* Per-port charge-gun adaptive input */
typedef struct {
    ChgGun_PortIn base;
    uint8_t       cp_state;
    bool          cp_state_valid;
} vcu_adaptive_chg_port_in_t;

typedef struct {
    vcu_adaptive_chg_port_in_t port[CHG_GUN_NUM_PORTS];
    vcu_f010_cfg_t             f010_cfg;
} vcu_adaptive_chg_in_t;

/**
 * @brief Return the regional speed-limit profile (legal max speed, limiter mandate) for F010[8] AreaType.
 *        An out-of-range area falls back to the GB (China) profile. AreaType only selects the legal
 *        speed limit; it never forks control, CAN, torque or regen behaviour (one worldwide image).
 * @param area  Decoded F010[8] area type.
 * @return Pointer to the static profile entry (never NULL).
 */
const vcu_area_profile_t *vcu_adaptive_get_area_profile(vcu_f010_area_type_t area);
/**
 * @brief Convert the F010[11] tire-radius enumeration to the rolling radius in metres.
 *        Unknown enumeration values return the 0.495 m default (3.110 m circumference).
 * @param tire_enum  F010[11] tire radius code.
 * @return Rolling radius in m.
 */
float vcu_f010_tire_radius_m(uint8_t tire_enum);
/* Standard 4-bit per-motor enable/disable masks (bit0=MCU1, bit1=MCU2, bit2=MCU3, bit3=MCU4) */
#define VCU_MOTOR_MASK_4MOT_M1234  (0x0FU) /* MCU1 + MCU2 + MCU3 + MCU4 */
#define VCU_MOTOR_MASK_3MOT_NO_M3  (0x0BU) /* MCU1 + MCU2 + MCU4 (Suzhou truck / standard 3-motor) */
#define VCU_MOTOR_MASK_2MOT_M14    (0x09U) /* MCU1 + MCU4 (2-speed pair, 4->2 simplification) */
#define VCU_MOTOR_MASK_3MOT_NO_M1  (0x0EU) /* MCU2 + MCU3 + MCU4 */
#define VCU_MOTOR_MASK_3MOT_NO_M2  (0x0DU) /* MCU1 + MCU3 + MCU4 */
#define VCU_MOTOR_MASK_3MOT_NO_M4  (0x07U) /* MCU1 + MCU2 + MCU3 */

/**
 * @brief Derive the active-motor bitmask (bit0=MCU1 .. bit3=MCU4) from F010[1] MotType.
 *        Gen 1 rule: the calibration override applies only when > 0. MotType 2 = M3+M4, 3 = M1+M2+M4,
 *        another 2-motor code = M1+M4, otherwise all four motors.
 * @param f010_mot_type  F010[1] motor-type code.
 * @param cal_override  Calibration override MotType (0 = not used).
 * @param out_eff_mot_type  Optional output: effective MotType used (may be NULL).
 * @param out_motor_count  Optional output: number of active motors (may be NULL).
 * @return Active motor bitmask, bits 0..3.
 */
uint8_t vcu_f010_motor_active_mask(uint8_t f010_mot_type, uint8_t cal_override,
                                   uint8_t *out_eff_mot_type, uint8_t *out_motor_count);
/**
 * @brief Count the active motors in a motor bitmask (bits 0..3 only).
 * @param mask  Motor bitmask, bit0=MCU1 .. bit3=MCU4.
 * @return Number of set bits, 0..4.
 */
uint8_t vcu_motor_mask_popcount(uint8_t mask);
/**
 * @brief Apply a motor-mask override (e.g. from NVM or UDS) to a decoded F010 configuration and
 *        recompute the active motor count. A zero override leaves the configuration unchanged.
 * @param cfg  Decoded F010 configuration to update (NULL ignored).
 * @param override_mask  Motor bitmask to apply, bits 0..3 (0 = no override).
 */
void    vcu_adaptive_apply_motor_mask(vcu_f010_cfg_t *cfg, uint8_t override_mask);
/**
 * @brief Decode the 20-byte EOL configuration word F010 into typed fields: battery type, motor type,
 *        charge-port standards, area type, tire radius, and per-motor MCU brand codes F010[15..18].
 *        Legal max speed and limiter mandate come only from F010[8] AreaType.
 * @param f010  Raw 20-byte F010 payload.
 * @param out  Decoded configuration output (NULL ignored).
 */
void vcu_adaptive_decode_f010(const uint8_t f010[VCU_NVM_F010_LEN], vcu_f010_cfg_t *out);
/**
 * @brief Encode a typed F010 configuration back into the 20-byte raw F010 payload (inverse of
 *        vcu_adaptive_decode_f010), used before storing F010 to EEPROM.
 * @param cfg  Typed configuration input (NULL ignored).
 * @param f010  20-byte output buffer (NULL ignored).
 */
void vcu_adaptive_encode_f010(const vcu_f010_cfg_t *cfg, uint8_t f010[VCU_NVM_F010_LEN]);

/**
 * @brief Return the worldwide Grebo parameter set shared by all markets.
 * @return Pointer to the static parameter structure (never NULL).
 */
const vcu_grebo_world_params_t *vcu_adaptive_get_grebo_world_params(void);
/**
 * @brief Return the CAN controller / ID mapping of one charge port.
 * @param port_idx  Charge port index (0 = port A, 1 = port B).
 * @return Pointer to the port map, or NULL if port_idx is out of range.
 */
const vcu_chg_port_can_map_t *vcu_adaptive_get_chg_port_map(uint8_t port_idx);
/**
 * @brief Return the reference truck fixture record (EP1-3 configuration) used by tests and checks.
 * @return Pointer to the static fixture (never NULL).
 */
const vcu_truck_fixture_t *vcu_adaptive_get_ep1_3_fixture(void);

/**
 * @brief Initialise the MCU supplier-detection context to its safe startup state (no supplier
 *        confirmed yet, torque inhibited until a Grebo MCU reports online/ready).
 * @param ctx  Supplier-detection context (NULL ignored).
 */
void vcu_supp_detect_init(vcu_supp_detect_ctx_t *ctx);
/**
 * @brief Seed the supplier-detection context with the Grebo identity, used when the configuration
 *        already declares Grebo MCUs.
 * @param ctx  Supplier-detection context (NULL ignored).
 */
void vcu_supp_detect_seed_grebo(vcu_supp_detect_ctx_t *ctx);
/**
 * @brief 10 ms step of MCU supplier detection: evaluates observed MCU identity against the configured
 *        brand and keeps torque inhibited while the supplier is unknown, conflicting or not ready.
 * @param ctx  Supplier-detection context (must be non-NULL).
 * @param in  Current-cycle observations (must be non-NULL).
 * @param out  Detection result including torque_inhibit (must be non-NULL).
 */
void vcu_supp_detect_step_10ms(vcu_supp_detect_ctx_t *ctx,
                               const vcu_supp_detect_in_t *in,
                               vcu_supp_detect_out_t *out);

/**
 * @brief Initialise the battery-pack voltage-spread (QCM) comparison context: clears debounce
 *        counters and comparison results.
 * @param ctx  QCM comparison context (NULL ignored).
 */
void vcu_qcm_compare_init(vcu_qcm_compare_ctx_t *ctx);
/**
 * @brief Compare the voltages of the battery packs (up to 6 CMU packs) and flag a spread above the
 *        single worldwide threshold after debounce. The threshold is the same for all battery types.
 * @param ctx  QCM comparison context (must be non-NULL).
 * @param in  Pack voltages and validity (must be non-NULL).
 * @param out  Comparison result and fault flags (must be non-NULL).
 */
void vcu_qcm_compare_step(vcu_qcm_compare_ctx_t *ctx,
                          const vcu_qcm_compare_in_t *in,
                          vcu_qcm_compare_out_t *out);

/**
 * @brief Initialise the vehicle-speed cross-check context (motor-derived speed vs EBS speed).
 * @param ctx  Speed cross-check context (NULL ignored).
 */
void vcu_spd_xchk_init(vcu_spd_xchk_ctx_t *ctx);
/**
 * @brief 10 ms cross-check of vehicle speed sources: prefers the EBS speed when healthy and compares
 *        it with the motor-derived speed; reports disagreement after debounce.
 * @param ctx  Speed cross-check context (must be non-NULL).
 * @param in  Speed sources and freshness (must be non-NULL).
 * @param out  Selected speed and plausibility flags (must be non-NULL).
 */
void vcu_spd_xchk_step_10ms(vcu_spd_xchk_ctx_t *ctx,
                            const vcu_spd_xchk_in_t *in,
                            vcu_spd_xchk_out_t *out);

/**
 * @brief 10 ms wrapper that feeds the configuration-selected charge-port standards and the received
 *        charge-port frames into the charge-gun detector and returns its per-port result.
 * @param in  Configuration and received frames (must be non-NULL).
 * @param out  Charge-gun detection output (must be non-NULL).
 */
void vcu_adaptive_chg_gun_step_10ms(const vcu_adaptive_chg_in_t *in, ChgGun_Out *out);

/**
 * @brief Decode a per-motor MCU brand code from F010[15..18]: 0x00/0x01 = Grebo, 0x02 = Esprin
 *        (legacy), any other code = UNKNOWN (that motor is isolated, never assumed to be Grebo).
 * @param code  Raw brand code byte.
 * @return MCU brand enumeration.
 */
vcu_mcu_brand_t vcu_f010_mcu_brand(uint8_t code);

#endif /* VCU_ADAPTIVE_CFG_H */
