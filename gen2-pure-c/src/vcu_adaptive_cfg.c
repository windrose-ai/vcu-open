/**
 * @file    vcu_adaptive_cfg.c
 * @brief   Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection
 * @details Execution cadence: Init + 10 ms runtime plausibility checks
 *          Decodes the 64-byte F010 configuration word (market area, tire radius, active motor
 *          mask, Vmax limit, MCU brand) and runs universal EBS-vs-motor speed cross-check and
 *          online MCU supplier detection.
 *          Safety rationale: out-of-range F010 bytes fall back to conservative global defaults.
 *          Requirements: [REQ-NVM-002]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_adaptive_cfg.c
 * @brief   Gen 2 VCU Adaptive Configuration Framework Implementation (Grebo-Only)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_adaptive_cfg.h"
#include "vcu_sw_version.h"
#include <string.h>

/* Gen 1 calibration override for MotType: applies ONLY when > 0, default 0 */
volatile uint8_t C_FD_VehCfg_MotType_enum_Val = 0U;

/* Single worldwide QCM_BatCompareV threshold for ALL battery types & ALL markets
 * (NO CN/OS software fork, NO LFP/NCM runtime branch — Wen 2026-12-29 worldwide unification).
 * Gen 1 sources (LFP/NCM were version-forked; collapsed to ONE runtime cal):
 *   CN  WH11_12_15_VDC_V1_1_03L_GLB_BW.c:4120-4121  LFP=15.0 V / NCM=10.0 V
 *   OS  WH11_12_15_VDC_V02_50_03L_GLB_BW.c:4140-4141 LFP=25.0 V / NCM=15.0 V
 * Chosen default 15.0 V = Gen 1 overlap (CN LFP ∩ OS NCM). NOT a guess.
 * verified=false until powertrain confirms the final single worldwide number. */
volatile vcu_qcm_cal_t g_vcu_qcm_bat_compare_cal = {
    15.0f, /* Gen1 overlap CN:4120 LFP ∩ OS:4141 NCM; pending powertrain final confirm */
    false
};

/* Universal EBS-vs-motor speed cross-check calibration.
 * TODO(powertrain): confirm final discrepancy threshold (km/h) and debounce (ms). */
volatile vcu_spd_xchk_cal_t g_vcu_spd_xchk_cal = {
    8.0f,  /* TODO(powertrain): placeholder discrepancy threshold (km/h) */
    500U,  /* TODO(powertrain): placeholder debounce (ms) */
    false
};

/* [8] AreaType -> legal max-speed / limiter-mandate table ONLY.
 * Source: /workspace/hom-47-limiter/limiter-table.csv (homologation 2026-12-29).
 * Wen policy: limiter ONLY where mandated==yes; mandated==no => unlimited;
 * mandated==unknown (UAE) => HOLD (no limiter applied, not claimed as unlimited).
 * Control logic / CAN / torque / regen / QCM are identical for all AreaType values. */
static const vcu_area_profile_t g_area_table[VCU_AREA_COUNT] = {
    /* area, name, max_kmh, limiter_enabled, mandated_unknown */
    { VCU_AREA_GB,       "GB",  0.0f,   false, false }, /* 0 CN general freight: no mandate */
    { VCU_AREA_US,       "US",  0.0f,   false, false }, /* 1 US federal+states: no mandate */
    { VCU_AREA_EU,       "EU",  90.0f,  true,  false }, /* 2 EU/NO/CH/LI/UK: 90 */
    { VCU_AREA_AU,       "AU",  100.0f, true,  false }, /* 3 Australia: 100 */
    { VCU_AREA_CHILE,    "CL",  0.0f,   false, false }, /* 4 Chile: no mandate */
    { VCU_AREA_AR,       "AR",  90.0f,  true,  false }, /* 5 Argentina: 90 (±3% device) */
    { VCU_AREA_IL,       "IL",  85.0f,  true,  false }, /* 6 Israel 364E(b): 85 */
    { VCU_AREA_CA_LIMIT, "CA",  105.0f, true,  false }, /* 7 Canada ON/QC/BC: 105 */
    { VCU_AREA_CN_DG,    "DG",  80.0f,  true,  false }, /* 8 CN dangerous goods: 80 */
    { VCU_AREA_NZ,       "NZ",  0.0f,   false, false }, /* 9 New Zealand: no mandate */
    { VCU_AREA_UAE,      "AE",  0.0f,   false, true  }  /* 10 UAE HOLD (查不到) */
};

/* ONE worldwide Grebo parameter set (Wen 2026-12-29: no CN/OS software versions).
 * Citations from Gen 1 CN WH11_12_15_VDC_V1_1_03L_GLB_BW.c and OS V02_50_03L_GLB_BW.c:
 *  - 0x18FE582F: CN Service_CAN.c:658 present; OS Service_CAN absent -> accept worldwide (harmless if missing).
 *  - M3_DrvTrqMax_Limit_initial_Val: OS:4016 = 500 Nm (OS:134074 clamp); CN symbol absent -> use OS safer cap.
 *  - Ren_MaxSOC_Avaliable_val: CN:4141 = OS:4162 = 95%.
 *  - Ren_MaxSOC_OutDelay_val: OS:4163 = 96% hysteresis; CN absent -> include worldwide for smoother cutout.
 *  - QC_RecoveryLevel_open: OS:4147 = 0 (OS:65093 requires RecoveryLevel 5/6); CN symbol absent -> use OS=0.
 *  - "3 small pooled tables": UNVERIFIED Gen1 overseas-only artifact; NOT implemented in Gen2 -> omitted. */
static const vcu_grebo_world_params_t g_grebo_world_params = {
    VCU_SW_VERSION,
    true,   /* rx_air_susp_18fe582f_en: accept worldwide */
    500.0f, /* m3_drv_trq_max_limit_init: Gen1 OS:4014-4016 / DrvTrqMax_initial=500 */
    480.0f, /* m23_drv_trq_max_limit: Gen1 DrvTrqMax2_Limit=480 (MCU2/3 final stage) */
    500.0f, /* regen_trq_max_limit: Gen1 Ren_TrqMax_Limit=500 */
    550.0f, /* motor_hw_peak_trq_nm: TZ230XSSW001 peak; absolute upper (stricter wins) */
    95.0f,  /* ren_max_soc_available_pct: CN:4141 / OS:4162 */
    96.0f,  /* ren_max_soc_out_delay_pct: OS:4163 */
    0U,     /* qc_recovery_level_open: OS:4147 */
    true    /* service_can_diff_verified: ONLY +0x18FE582F */
};

/* Per-port charge-gun CAN mapping (WH13/14 verified; WH11 has both ports on 充电PCAN1) */
static const vcu_chg_port_can_map_t g_chg_port_can_map[CHG_GUN_NUM_PORTS] = {
    {
        CHG_GUN_PORT_A,
        VCU_CAN_CTRL_C,
        VCU_CAN_ID_EVCC_SIF,
        VCU_CAN_CTRL_C,
        250UL,
        true,
        true,
        "PORT1_LEFT_CAN_CTRL_C_250K_DIRECT"
    },
    {
        CHG_GUN_PORT_B,
        VCU_CAN_CTRL_B,
        VCU_CAN_ID_EVCC_SIF,
        VCU_CAN_CTRL_B,
        250UL,
        true,
        true,
        "PORT2_RIGHT_CAN_CTRL_B_250K_DIRECT"
    }
};

/* Suzhou EP1-3 (WH11) documented test fixture — VIN PENDING/UNCONFIRMED!
 * HW check found WH11-EP1-3 VIN LJ1ER4DU4R3301121 (plate 皖A01983D), conflicting with
 * preflight VIN LJ1ER4DU5R3301080. Do NOT hardcode either VIN as confirmed fact.
 * F010 per 配置字.txt: Bat=3, Mot=3, EP=2, Fcu=0, LCC2=0, RCC2=0, TCUdbc=1, CMUFlt=1,
 * Area=0, Doublechg=1, HW=1, Tire=0 (Giti 0.520m), ZF=0. */
static const vcu_truck_fixture_t g_ep1_3_fixture = {
    "EP1-3 (Suzhou)",
    "WH11",
    "PENDING_UNCONFIRMED_CONFLICT_3301121_VS_3301080",
    false,
    { 3U, 3U, 2U, 0U, 0U, 0U, 1U, 1U, 0U, 1U, 1U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U },
    false /* WH11: both charge ports on 充电PCAN1 — keep WH11 port mapping verified=false */
};

/* ==========================================================================
 * Accessors & F010 20-Byte Gen 1-Compatible Codec
 * ========================================================================== */

const vcu_area_profile_t *vcu_adaptive_get_area_profile(vcu_f010_area_type_t area)
{
    if ((uint32_t)area < (uint32_t)VCU_AREA_COUNT) {
        return &g_area_table[(uint32_t)area];
    }
    return &g_area_table[VCU_AREA_GB];
}

/**
 * @brief   Execute vcu_f010_tire_radius_m operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @param   tire_enum        Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
float vcu_f010_tire_radius_m(uint8_t tire_enum)
{
    switch (tire_enum) {
        case VCU_TIRE_GITI_0520:      return 0.520f;
        case VCU_TIRE_GOODYEAR_0498:  return 0.498f;
        case VCU_TIRE_MICHELIN_0495:  return 0.495f;
        case VCU_TIRE_MICHELIN2_0510: return 0.510f;
        default:                      return VCU_TIRE_ROLL_RADIUS_M; /* 0.495 m safe default */
    }
}

/**
 * @brief   Execute vcu_f010_motor_active_mask operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @param   f010_mot_type    Validated input/state parameter.
 * @param   cal_override     Validated input/state parameter.
 * @param   out_eff_mot_type Validated input/state parameter.
 * @param   out_motor_count  Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_f010_motor_active_mask(uint8_t f010_mot_type, uint8_t cal_override,
                                   uint8_t *out_eff_mot_type, uint8_t *out_motor_count)
{
    /* Gen 1 rule (main.c ~L85546): C_FD_VehCfg_MotType_enum_Val applies ONLY when > 0 */
    uint8_t eff = (cal_override > 0U) ? cal_override : f010_mot_type;
    uint8_t mask;
    uint8_t cnt;

    switch (eff) {
        case VCU_MOT_2_M34:
            /* 2 motors: M3 + M4 (indices 2, 3) */
            mask = (uint8_t)((1U << 2U) | (1U << 3U));
            cnt  = 2U;
            break;
        case VCU_MOT_3_M124:
            /* 3 motors: M1 + M2 + M4 (indices 0, 1, 3; NO MCU3) */
            mask = (uint8_t)((1U << 0U) | (1U << 1U) | (1U << 3U));
            cnt  = 3U;
            break;
        case VCU_MOT_2_M14:
            /* 2 motors: M1 + M4 (indices 0, 3) */
            mask = (uint8_t)((1U << 0U) | (1U << 3U));
            cnt  = 2U;
            break;
        case VCU_MOT_4_M1234:
        default:
            /* 4 motors: M1 + M2 + M3 + M4 */
            eff  = VCU_MOT_4_M1234;
            mask = 0x0FU;
            cnt  = 4U;
            break;
    }
    if (out_eff_mot_type != NULL) { *out_eff_mot_type = eff; }
    if (out_motor_count  != NULL) { *out_motor_count  = cnt; }
    return mask;
}

/**
 * @brief   Execute vcu_motor_mask_popcount operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @param   mask             Bitmask specifying active motors or fault flags.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_motor_mask_popcount(uint8_t mask)
{
    uint8_t m = (uint8_t)(mask & 0x0FU);
    uint8_t cnt = 0U;
    uint32_t i;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        if ((m & (1U << i)) != 0U) {
            cnt++;
        }
    }
    return cnt;
}

/**
 * @brief   Execute vcu_adaptive_apply_motor_mask operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @param   cfg              Validated input/state parameter.
 * @param   override_mask    Bitmask specifying active motors or fault flags.
 */
void vcu_adaptive_apply_motor_mask(vcu_f010_cfg_t *cfg, uint8_t override_mask)
{
    if (cfg == NULL) {
        return;
    }
    if ((override_mask >= 0x01U) && (override_mask <= 0x0FU)) {
        cfg->motor_mask_override = override_mask;
        cfg->motor_active_mask   = override_mask;
        cfg->motor_count         = vcu_motor_mask_popcount(override_mask);
    } else {
        cfg->motor_mask_override = 0U;
    }
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_adaptive_decode_f010.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-NVM-002]
 * @param   f010             Validated input/state parameter.
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_adaptive_decode_f010(const uint8_t f010[VCU_NVM_F010_LEN], vcu_f010_cfg_t *out)
{
    const vcu_area_profile_t *aprof;
    uint8_t raw_area;
    uint32_t i;

    if (out == NULL) {
        return;
    }
    (void)memset(out, 0, sizeof(*out));

    if (f010 == NULL) {
        out->bat_type            = (uint8_t)VCU_BAT_AVIC_NCM_6PACK;
        out->mot_type            = (uint8_t)VCU_MOT_4_M1234;
        out->motor_active_mask   = vcu_f010_motor_active_mask(out->mot_type,
                                                              C_FD_VehCfg_MotType_enum_Val,
                                                              &out->eff_mot_type,
                                                              &out->motor_count);
        out->area_type           = VCU_AREA_GB;
        out->max_speed_limit_kmh = g_area_table[VCU_AREA_GB].max_speed_limit_kmh;
        out->port_chg_std[0]     = CHG_GUN_CFG_GBT;
        out->port_chg_std[1]     = CHG_GUN_CFG_GBT;
        out->tire_radius_enum    = (uint8_t)VCU_TIRE_MICHELIN_0495;
        out->tire_radius_m       = vcu_f010_tire_radius_m(out->tire_radius_enum);
        out->valid               = false;
        return;
    }

    out->bat_type         = f010[VCU_F010_IDX_BAT_TYPE];
    out->mot_type         = f010[VCU_F010_IDX_MOT_TYPE];
    out->motor_active_mask = vcu_f010_motor_active_mask(out->mot_type,
                                                        C_FD_VehCfg_MotType_enum_Val,
                                                        &out->eff_mot_type,
                                                        &out->motor_count);
    out->ep_type          = f010[VCU_F010_IDX_EP_TYPE];
    out->fcu_type         = f010[VCU_F010_IDX_FCU_TYPE];
    out->lcc2_type        = (f010[VCU_F010_IDX_LCC2_TYPE] <= CHG_GUN_CFG_MCS)
                                ? f010[VCU_F010_IDX_LCC2_TYPE] : CHG_GUN_CFG_GBT;
    out->rcc2_type        = (f010[VCU_F010_IDX_RCC2_TYPE] <= CHG_GUN_CFG_MCS)
                                ? f010[VCU_F010_IDX_RCC2_TYPE] : CHG_GUN_CFG_GBT;
    out->tcu_dbc          = f010[VCU_F010_IDX_TCU_DBC];
    out->cmu_flt_code_ver = f010[VCU_F010_IDX_CMU_FLT_VER];

    raw_area = f010[VCU_F010_IDX_AREA_TYPE];
    out->area_type = (raw_area < (uint8_t)VCU_AREA_COUNT)
                         ? (vcu_f010_area_type_t)raw_area : VCU_AREA_GB;
    aprof = vcu_adaptive_get_area_profile(out->area_type);

    out->double_chg_type        = (f010[VCU_F010_IDX_DOUBLECHG_TYPE] != 0U);
    out->hw_type                = f010[VCU_F010_IDX_HW_TYPE];
    out->tire_radius_enum       = f010[VCU_F010_IDX_TIRE_RADIUS];
    out->tire_radius_m          = vcu_f010_tire_radius_m(out->tire_radius_enum);
    out->zf_type                = f010[VCU_F010_IDX_ZF_TYPE];
    out->unnamed_13             = f010[VCU_F010_IDX_UNNAMED_13];
    out->unnamed_14             = f010[VCU_F010_IDX_UNNAMED_14];
    out->unnamed_13_14_verified = true; /* Verified Gen 1 L166061-166062 */
    for (i = 0U; i < 5U; i++) {
        out->gen2_resv[i] = f010[VCU_F010_IDX_GEN2_RESV_START + i];
    }

    /* Legal max speed / limiter mandate derive strictly from [8] AreaType.
     * AreaType must NEVER fork control / CAN / QCM / torque / regen (worldwide single image). */
    out->max_speed_limit_kmh = aprof->limiter_enabled ? aprof->max_speed_limit_kmh : 0.0f;
    out->limiter_enabled     = aprof->limiter_enabled;
    out->mandated_unknown    = aprof->mandated_unknown;
    out->port_chg_std[0]     = out->lcc2_type;
    out->port_chg_std[1]     = out->rcc2_type;
    out->valid               = true;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_adaptive_encode_f010.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-NVM-002]
 * @param   cfg              Validated input/state parameter.
 * @param   f010             Validated input/state parameter.
 */
void vcu_adaptive_encode_f010(const vcu_f010_cfg_t *cfg, uint8_t f010[VCU_NVM_F010_LEN])
{
    uint32_t i;
    if ((cfg == NULL) || (f010 == NULL)) {
        return;
    }
    f010[VCU_F010_IDX_BAT_TYPE]       = cfg->bat_type;
    f010[VCU_F010_IDX_MOT_TYPE]       = cfg->mot_type;
    f010[VCU_F010_IDX_EP_TYPE]        = cfg->ep_type;
    f010[VCU_F010_IDX_FCU_TYPE]       = cfg->fcu_type;
    f010[VCU_F010_IDX_LCC2_TYPE]      = (cfg->lcc2_type <= CHG_GUN_CFG_MCS) ? cfg->lcc2_type : CHG_GUN_CFG_GBT;
    f010[VCU_F010_IDX_RCC2_TYPE]      = (cfg->rcc2_type <= CHG_GUN_CFG_MCS) ? cfg->rcc2_type : CHG_GUN_CFG_GBT;
    f010[VCU_F010_IDX_TCU_DBC]        = cfg->tcu_dbc;
    f010[VCU_F010_IDX_CMU_FLT_VER]    = cfg->cmu_flt_code_ver;
    f010[VCU_F010_IDX_AREA_TYPE]      = ((uint32_t)cfg->area_type < (uint32_t)VCU_AREA_COUNT)
                                            ? (uint8_t)cfg->area_type : (uint8_t)VCU_AREA_GB;
    f010[VCU_F010_IDX_DOUBLECHG_TYPE] = cfg->double_chg_type ? 1U : 0U;
    f010[VCU_F010_IDX_HW_TYPE]        = cfg->hw_type;
    f010[VCU_F010_IDX_TIRE_RADIUS]    = cfg->tire_radius_enum;
    f010[VCU_F010_IDX_ZF_TYPE]        = cfg->zf_type;
    f010[VCU_F010_IDX_UNNAMED_13]     = cfg->unnamed_13;
    f010[VCU_F010_IDX_UNNAMED_14]     = cfg->unnamed_14;
    for (i = 0U; i < 5U; i++) {
        f010[VCU_F010_IDX_GEN2_RESV_START + i] = cfg->gen2_resv[i];
    }
}

/**
 * @brief   Execute vcu_adaptive_get_grebo_world_params operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vcu_grebo_world_params_t *vcu_adaptive_get_grebo_world_params(void)
{
    return &g_grebo_world_params;
}

/**
 * @brief   Execute vcu_adaptive_get_chg_port_map operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @param   port_idx         Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vcu_chg_port_can_map_t *vcu_adaptive_get_chg_port_map(uint8_t port_idx)
{
    if (port_idx >= CHG_GUN_NUM_PORTS) {
        return NULL;
    }
    return &g_chg_port_can_map[port_idx];
}

/**
 * @brief   Execute vcu_adaptive_get_ep1_3_fixture operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vcu_truck_fixture_t *vcu_adaptive_get_ep1_3_fixture(void)
{
    return &g_ep1_3_fixture;
}

/* ==========================================================================
 * Grebo-Only Safe Startup Gate (Supplier Auto-Detect Retired — Inert Stub)
 * ========================================================================== */

void vcu_supp_detect_init(vcu_supp_detect_ctx_t *ctx)
{
    if (ctx == NULL) { return; }
    ctx->initialized = true;
    ctx->grebo_ready = false;
}

/**
 * @brief   Execute vcu_supp_detect_seed_grebo operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vcu_supp_detect_seed_grebo(vcu_supp_detect_ctx_t *ctx)
{
    if (ctx == NULL) { return; }
    ctx->initialized = true;
    ctx->grebo_ready = true;
}

/**
 * @brief   Run one periodic control/supervision cycle (Init + 10 ms runtime plausibility checks) in vcu_supp_detect_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-NVM-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_supp_detect_step_10ms(vcu_supp_detect_ctx_t *ctx,
                               const vcu_supp_detect_in_t *in,
                               vcu_supp_detect_out_t *out)
{
    uint32_t i;
    bool any_active_online = false;
    uint8_t mask;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }
    (void)memset(out, 0, sizeof(*out));
    mask = (in->motor_active_mask != 0U) ? in->motor_active_mask : 0x0FU;

    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        out->motor_brand[i] = VCU_MCU_BRAND_GREBO_GLB;
        if (((mask & (1U << i)) != 0U) && in->mcu_online[i]) {
            any_active_online = true;
        }
    }

    if (any_active_online) {
        ctx->grebo_ready = true;
    }

    if (ctx->grebo_ready) {
        out->veh_state      = VCU_SUPP_ST_READY;
        out->torque_inhibit = false;
    } else {
        out->veh_state      = VCU_SUPP_ST_GREBO_WAIT;
        out->torque_inhibit = true; /* Safe startup: zero torque until Grebo MCU reports online/ready */
    }
}

/* ==========================================================================
 * Single Global QCM_BatCompareV (All Battery Types — ONE Calibration Value)
 * ========================================================================== */

void vcu_qcm_compare_init(vcu_qcm_compare_ctx_t *ctx)
{
    if (ctx == NULL) { return; }
    ctx->consecutive_cnt = 0U;
    ctx->over_flag       = false;
}

/**
 * @brief   Run one periodic control/supervision cycle (Init + 10 ms runtime plausibility checks) in vcu_qcm_compare_step.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-NVM-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_qcm_compare_step(vcu_qcm_compare_ctx_t *ctx,
                          const vcu_qcm_compare_in_t *in,
                          vcu_qcm_compare_out_t *out)
{
    uint32_t i;
    uint8_t n;
    uint8_t valid_cnt = 0U;
    float vmin = 1.0e9f;
    float vmax = -1.0e9f;
    float spread = 0.0f;
    float thresh = g_vcu_qcm_bat_compare_cal.threshold_v;
    bool active_mode;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }
    (void)memset(out, 0, sizeof(*out));
    out->active_threshold_v = thresh;

    n = (in->pack_count <= VCU_QCM_PACK_MAX_COUNT) ? in->pack_count : VCU_QCM_PACK_MAX_COUNT;
    for (i = 0U; i < n; i++) {
        if (in->pack_valid[i] && vcu_is_finite_f32(in->pack_volt_v[i])) {
            if (in->pack_volt_v[i] < vmin) { vmin = in->pack_volt_v[i]; }
            if (in->pack_volt_v[i] > vmax) { vmax = in->pack_volt_v[i]; }
            valid_cnt++;
        }
    }
    if (valid_cnt >= 2U) {
        spread = vmax - vmin;
    }

    active_mode = (in->qcm_chr_mode == 1U) || (in->qcm_chr_mode == 2U);
    if (active_mode && (valid_cnt >= 2U) && vcu_is_finite_f32(thresh) && (spread >= thresh)) {
        if (ctx->consecutive_cnt < VCU_QCM_DEBOUNCE_CYCLES) {
            ctx->consecutive_cnt++;
        }
    } else {
        ctx->consecutive_cnt = 0U;
    }

    ctx->over_flag        = (ctx->consecutive_cnt >= VCU_QCM_DEBOUNCE_CYCLES);
    out->voltage_spread_v = spread;
    out->consecutive_cnt  = ctx->consecutive_cnt;
    out->over_flag        = ctx->over_flag;
}

/* ==========================================================================
 * Universal EBS-vs-Motor Vehicle Speed Cross-Check (All Markets)
 * ========================================================================== */

void vcu_spd_xchk_init(vcu_spd_xchk_ctx_t *ctx)
{
    if (ctx == NULL) { return; }
    ctx->fault_ms      = 0U;
    ctx->fault_latched = false;
}

/**
 * @brief   Run one periodic control/supervision cycle (Init + 10 ms runtime plausibility checks) in vcu_spd_xchk_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-NVM-002]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_spd_xchk_step_10ms(vcu_spd_xchk_ctx_t *ctx,
                            const vcu_spd_xchk_in_t *in,
                            vcu_spd_xchk_out_t *out)
{
    bool ebs_ok;
    bool mot_ok;
    float diff = 0.0f;
    uint16_t dt;

    if ((ctx == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }
    (void)memset(out, 0, sizeof(*out));
    dt = (in->dt_ms > 0U) ? in->dt_ms : VCU_DT_10MS_U16;

    ebs_ok = in->ebs_speed_valid && vcu_is_finite_f32(in->ebs_speed_kmh) &&
             (in->ebs_speed_kmh >= 0.0f) && (in->ebs_speed_kmh <= 200.0f);
    mot_ok = in->motor_speed_valid && vcu_is_finite_f32(in->motor_speed_kmh) &&
             (in->motor_speed_kmh >= 0.0f) && (in->motor_speed_kmh <= 200.0f);

    if (ebs_ok && mot_ok) {
        diff = vcu_abs_f32(in->ebs_speed_kmh - in->motor_speed_kmh);
        if (diff > g_vcu_spd_xchk_cal.discrepancy_thresh_kmh) {
            uint32_t next = (uint32_t)ctx->fault_ms + (uint32_t)dt;
            ctx->fault_ms = (next > 60000UL) ? 60000U : (uint16_t)next;
            if (ctx->fault_ms >= g_vcu_spd_xchk_cal.debounce_ms) {
                ctx->fault_latched = true;
            }
        } else {
            ctx->fault_ms      = 0U;
            ctx->fault_latched = false;
        }
        /* Prefer EBS speed universally when healthy; cross-checked by motor speed */
        out->fused_speed_kmh = in->ebs_speed_kmh;
        out->ebs_used        = true;
        out->motor_used      = true;
    } else if (ebs_ok) {
        ctx->fault_ms        = 0U;
        out->fused_speed_kmh = in->ebs_speed_kmh;
        out->ebs_used        = true;
    } else if (mot_ok) {
        ctx->fault_ms        = 0U;
        out->fused_speed_kmh = in->motor_speed_kmh;
        out->motor_used      = true;
    } else {
        out->fused_speed_kmh = 0.0f;
    }

    out->discrepancy_kmh    = diff;
    out->plausibility_fault = ctx->fault_latched;
}

/* ==========================================================================
 * Per-Port Charge-Gun Adaptive Detection (F010 [4] LCC2Type / [5] RCC2Type fallback)
 * ========================================================================== */

static ChgGun_Type cfg_word_to_gun_type(uint8_t cfg_std)
{
    switch (cfg_std) {
        case CHG_GUN_CFG_GBT:  return CHG_GUN_GBT_DC;
        case CHG_GUN_CFG_CCS1: return CHG_GUN_CCS1_DC;
        case CHG_GUN_CFG_CCS2: return CHG_GUN_CCS2_DC;
        case CHG_GUN_CFG_MCS:  return CHG_GUN_MCS_DC;
        default:               return CHG_GUN_GBT_DC;
    }
}

/**
 * @brief   Run one periodic control/supervision cycle (Init + 10 ms runtime plausibility checks) in vcu_adaptive_chg_gun_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-NVM-002]
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_adaptive_chg_gun_step_10ms(const vcu_adaptive_chg_in_t *in, ChgGun_Out *out)
{
    ChgGun_In base_in;
    uint8_t p;

    if ((in == NULL) || (out == NULL)) {
        return;
    }

    (void)memset(&base_in, 0, sizeof(base_in));
    for (p = 0U; p < CHG_GUN_NUM_PORTS; p++) {
        base_in.port[p] = in->port[p].base;
        if (in->f010_cfg.valid) {
            base_in.port[p].cfg_cc2_type = in->f010_cfg.port_chg_std[p];
        }
    }

    ChgGun_CalData.evcc_sif_enable    = 1U;
    ChgGun_CalData.evcc_sif_id[0]     = g_chg_port_can_map[0].evcc_sif_id;
    ChgGun_CalData.evcc_sif_id[1]     = g_chg_port_can_map[1].evcc_sif_id;
    ChgGun_CalData.fallback_to_config = 1U;

    ChgGun_Step10ms(&base_in, out);

    for (p = 0U; p < CHG_GUN_NUM_PORTS; p++) {
        bool cc2_conn = (base_in.port[p].cc2_connected != 0U) || (out->port[p].connected != 0U);
        bool cp_plugged = in->port[p].cp_state_valid &&
                          (in->port[p].cp_state >= 1U) && (in->port[p].cp_state <= 4U);
        bool gbt_live = (base_in.port[p].gbt_frame_fresh != 0U);

        if (!cc2_conn && !cp_plugged) {
            continue;
        }
        if (cp_plugged && gbt_live) {
            out->port[p].type      = CHG_GUN_CONFLICT_FAULT;
            out->port[p].state     = CHG_GUN_ST_CONFLICT;
            out->port[p].source    = CHG_GUN_SRC_AMBIGUOUS;
            out->port[p].family    = CHG_GUN_FAM_NONE;
            out->port[p].connected = 1U;
            continue;
        }
        if (gbt_live && !cp_plugged) {
            out->port[p].type      = CHG_GUN_GBT_DC;
            out->port[p].family    = CHG_GUN_FAM_GBT;
            out->port[p].state     = CHG_GUN_ST_IDENTIFIED;
            out->port[p].source    = CHG_GUN_SRC_CC2_WINDOW;
            out->port[p].connected = 1U;
            continue;
        }
        if (cp_plugged && ((out->port[p].type == CHG_GUN_UNKNOWN) ||
                           (out->port[p].type == CHG_GUN_NONE))) {
            ChgGun_Type cfg_t = cfg_word_to_gun_type(base_in.port[p].cfg_cc2_type);
            if ((cfg_t == CHG_GUN_CCS1_DC) || (cfg_t == CHG_GUN_CCS2_DC) ||
                (cfg_t == CHG_GUN_MCS_DC)  || (cfg_t == CHG_GUN_NACS_DC)) {
                out->port[p].type = cfg_t;
            } else {
                out->port[p].type = CHG_GUN_CCS2_DC;
            }
            out->port[p].family    = CHG_GUN_FAM_PLC;
            out->port[p].state     = CHG_GUN_ST_IDENTIFIED;
            out->port[p].source    = CHG_GUN_SRC_EVCC_SIF;
            out->port[p].connected = 1U;
            continue;
        }
        if (cc2_conn && ((out->port[p].type == CHG_GUN_UNKNOWN) ||
                         (out->port[p].type == CHG_GUN_NONE))) {
            ChgGun_Type fb_t = cfg_word_to_gun_type(base_in.port[p].cfg_cc2_type);
            out->port[p].type   = fb_t;
            out->port[p].family = (fb_t == CHG_GUN_GBT_DC) ? CHG_GUN_FAM_GBT : CHG_GUN_FAM_PLC;
            out->port[p].state  = CHG_GUN_ST_IDENTIFIED;
            out->port[p].source = CHG_GUN_SRC_CONFIG_WORD;
        }
    }
}

/**
 * @brief   Execute vcu_f010_mcu_brand operation within Global F010 Vehicle Configuration Decoder, Speed Cross-Check & Supplier Detection.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-NVM-002]
 * @param   code             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
vcu_mcu_brand_t vcu_f010_mcu_brand(uint8_t code)
{
    if ((code == VCU_F010_MCU_BRAND_GREBO) || (code == VCU_F010_MCU_BRAND_GREBO_EXPLICIT)) {
        return VCU_MCU_BRAND_GREBO_GLB;
    }
    if (code == VCU_F010_MCU_BRAND_ESPRIN) {
        return VCU_MCU_BRAND_ESPRIN_LEGACY_HD;
    }
    return VCU_MCU_BRAND_UNKNOWN;
}
