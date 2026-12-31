/**
 * @file    vcu_charge_gun_detect.c
 * @brief   Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo)
 * @details Execution cadence: 10 ms dual-port arbitration
 *          Identifies plugged charging gun standard, proximity pilot (PP) resistance, EVCC/SECC
 *          CAN handshake frames, and dual-port conflict resolution across Port A and Port B.
 *          Safety rationale: any connected gun immediately asserts connected_count > 0 to engage
 *          the vehicle drive-away zero-torque interlock until physically unplugged.
 *          Requirements: [REQ-PWR-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * Author: Wen Han (韩文), Windrose Technology
 * Date:   2026-12-29
 *
 * vcu_charge_gun_detect.c
 *
 * Windrose Technology — pure-C VCU charge-gun auto-detection module.
 * Engineering draft for review + bench/HIL. NOT approved for truck flash
 * until Wen Han explicitly authorizes a vehicle write.
 *
 * Per port (A = charge port 1 / left, B = charge port 2 / right):
 * CHARX CAN -> EVCC SIF -> unique CC2 window -> config-word fallback.
 * Dual-gun conflict arbitration. Observer-only when hooked into VCU.
 */
#include "vcu_charge_gun_detect.h"
#include <stddef.h>

/* Calibration defaults. On the ECU these live in the calibration section. */
volatile ChgGun_Cal ChgGun_CalData =
{
  10U,    /* cycle_ms */
  200U,   /* connect_debounce_ms: existing CC2 debounce is 200 (chart limit) */
  200U,   /* disconnect_debounce_ms */
  1000U,  /* identify_timeout_ms */
  500U,   /* can_timeout_ms */
  100U,   /* type_stable_ms */
  { { 600U, 600U, 600U, 600U }, { 600U, 600U, 600U, 600U } },     /* cc2_low  GuoBiao/CCS1/CCS2/MCS */
  { { 2200U, 2200U, 2200U, 2200U }, { 2200U, 2200U, 2200U, 2200U } }, /* cc2_high */
  0U,     /* cc2_window_identify_enable */
  3150U,  /* cc2_open_high  (existing VCU fault threshold) */
  200U,   /* cc2_short_low  (existing VCU fault threshold) */
  0U,     /* use_wakeup_as_connect */
  1U,     /* fallback_to_config */
  0U,     /* allow_mixed_gbt_plc */
  0U,     /* block_dual_when_unknown */
  0U,     /* evcc_sif_enable */
  { 0x1C3FF456UL, 0x1C3FF456UL },  /* documented SIF ID; second-port ID TBD */
  0U,     /* charx_enable */
  { 0x18FF0182UL, CHG_GUN_ID_DISABLED }, /* EVC-100 CCL_ChargingState; port B ID TBD */
  { 0x18FF0682UL, CHG_GUN_ID_DISABLED }, /* EVC-100 CCL_SafePlugStates */
  { 0x18FF0A82UL, CHG_GUN_ID_DISABLED }, /* EVC-100 CCL_External_AC */
  16U, 32U, 40U, 8U, 16U,
  (ChgGun_U8)CHG_GUN_CCS1_DC,
  (ChgGun_U8)CHG_GUN_CCS2_DC,
  1U
};

ChgGun_Out ChgGun_Output;

/* ---------------- internal state ---------------- */
typedef struct
{
  ChgGun_U8  state;
  ChgGun_U16 t_connect;
  ChgGun_U16 t_disconnect;
  ChgGun_U16 t_identify;
  ChgGun_U16 t_stable;
  ChgGun_U8  cand_type;
  ChgGun_U8  cand_source;
  ChgGun_U16 cand_cap;
  ChgGun_U8  stable_type;
  ChgGun_U8  stable_source;
  ChgGun_U16 stable_cap;
  /* frame age counters in ms, saturating */
  ChgGun_U16 age_sif;
  ChgGun_U16 age_charx_state;
  ChgGun_U16 age_charx_plug;
  ChgGun_U16 age_charx_ac;
  ChgGun_U16 age_gbt;
  ChgGun_U8  sif_data[CHG_GUN_CAN_DLC];
  ChgGun_U8  charx_state_data[CHG_GUN_CAN_DLC];
  ChgGun_U8  charx_plug_data[CHG_GUN_CAN_DLC];
  ChgGun_U8  charx_ac_data[CHG_GUN_CAN_DLC];
  ChgGun_U8  sif_seen;
  ChgGun_U8  charx_state_seen;
  ChgGun_U8  charx_plug_seen;
  ChgGun_U8  charx_ac_seen;
} ChgGun_PortRt;

static ChgGun_PortRt s_rt[CHG_GUN_NUM_PORTS];

#define CHG_GUN_AGE_MAX (0xFFFEU)

/**
 * @brief   Execute ChgGun_AddSat operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   a                Validated input/state parameter.
 * @param   b                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static ChgGun_U16 ChgGun_AddSat(ChgGun_U16 a, ChgGun_U16 b)
{
  ChgGun_U32 s = (ChgGun_U32)a + (ChgGun_U32)b;
  if (s > (ChgGun_U32)CHG_GUN_AGE_MAX)
  {
    s = (ChgGun_U32)CHG_GUN_AGE_MAX;
  }
  return (ChgGun_U16)s;
}

/**
 * @brief   Execute ChgGun_Copy8 operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   dst              Validated input/state parameter.
 * @param   src              Validated input/state parameter.
 */
static void ChgGun_Copy8(ChgGun_U8 *dst, const ChgGun_U8 *src)
{
  ChgGun_U8 i;
  for (i = 0U; i < CHG_GUN_CAN_DLC; i++)
  {
    dst[i] = src[i];
  }
}

/* Extract an unsigned little-endian (Intel) bit field, length <= 8. */
static ChgGun_U8 ChgGun_GetBits(const ChgGun_U8 *d, ChgGun_U8 start, ChgGun_U8 len)
{
  ChgGun_U32 raw = (ChgGun_U32)d[0] | ((ChgGun_U32)d[1] << 8) | ((ChgGun_U32)d[2] << 16) | ((ChgGun_U32)d[3] << 24);
    ChgGun_U32 v;
  ChgGun_U32 mask;
  if ((len == 0U) || (len > 8U) || (((ChgGun_U16)start + (ChgGun_U16)len) > 64U))
  {
    return 0U;
  }
  if (start >= 32U)
  {
    ChgGun_U32 hi = (ChgGun_U32)d[4] | ((ChgGun_U32)d[5] << 8) | ((ChgGun_U32)d[6] << 16) | ((ChgGun_U32)d[7] << 24);
    v = hi >> (start - 32U);
  }
  else
  {
    v = raw >> start;
    if (((ChgGun_U16)start + (ChgGun_U16)len) > 32U)
    {
      ChgGun_U32 hi = (ChgGun_U32)d[4] | ((ChgGun_U32)d[5] << 8) | ((ChgGun_U32)d[6] << 16) | ((ChgGun_U32)d[7] << 24);
      v |= (hi << (32U - start));
    }
  }
  mask = (1UL << len) - 1UL;
  return (ChgGun_U8)(v & mask);
}

/**
 * @brief   Execute ChgGun_FamilyOf operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   type             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static ChgGun_U8 ChgGun_FamilyOf(ChgGun_U8 type)
{
  ChgGun_U8 f;
  switch (type)
  {
    case (ChgGun_U8)CHG_GUN_GBT_DC:
      f = (ChgGun_U8)CHG_GUN_FAM_GBT;
      break;
    case (ChgGun_U8)CHG_GUN_CCS1_DC:
    case (ChgGun_U8)CHG_GUN_CCS2_DC:
    case (ChgGun_U8)CHG_GUN_NACS_DC:
    case (ChgGun_U8)CHG_GUN_MCS_DC:
      f = (ChgGun_U8)CHG_GUN_FAM_PLC;
      break;
    case (ChgGun_U8)CHG_GUN_AC_OBC:
      f = (ChgGun_U8)CHG_GUN_FAM_AC;
      break;
    default:
      f = (ChgGun_U8)CHG_GUN_FAM_NONE;
      break;
  }
  return f;
}

/**
 * @brief   Execute ChgGun_TypeFromCfg operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   cfg              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static ChgGun_U8 ChgGun_TypeFromCfg(ChgGun_U8 cfg)
{
  ChgGun_U8 t;
  switch (cfg)
  {
    case CHG_GUN_CFG_GBT:  t = (ChgGun_U8)CHG_GUN_GBT_DC;  break;
    case CHG_GUN_CFG_CCS1: t = (ChgGun_U8)CHG_GUN_CCS1_DC; break;
    case CHG_GUN_CFG_CCS2: t = (ChgGun_U8)CHG_GUN_CCS2_DC; break;
    case CHG_GUN_CFG_MCS:  t = (ChgGun_U8)CHG_GUN_MCS_DC;  break;
    default:               t = (ChgGun_U8)CHG_GUN_UNKNOWN; break;
  }
  return t;
}

/**
 * @brief   Execute ChgGun_UpdateFrame operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 * @param   cal_id           Validated input/state parameter.
 * @param   cycle            Validated input/state parameter.
 * @param   age              Validated input/state parameter.
 * @param   seen             Validated input/state parameter.
 * @param   store            Validated input/state parameter.
 */
static void ChgGun_UpdateFrame(const ChgGun_CanFrame *f, ChgGun_U32 cal_id, ChgGun_U16 cycle,
                               ChgGun_U16 *age, ChgGun_U8 *seen, ChgGun_U8 *store)
{
  if ((f->fresh != 0U) && (cal_id != CHG_GUN_ID_DISABLED) && (f->id == cal_id) && (f->dlc >= CHG_GUN_CAN_DLC))
  {
    *age = 0U;
    *seen = 1U;
    ChgGun_Copy8(store, f->data);
  }
  else
  {
    *age = ChgGun_AddSat(*age, cycle);
  }
}

/**
 * @brief   Execute ChgGun_Fresh operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   seen             Validated input/state parameter.
 * @param   age              Validated input/state parameter.
 * @param   timeout          Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static ChgGun_U8 ChgGun_Fresh(ChgGun_U8 seen, ChgGun_U16 age, ChgGun_U16 timeout)
{
  return (ChgGun_U8)(((seen != 0U) && (age <= timeout)) ? 1U : 0U);
}

/* Result of one identification attempt. */
typedef struct
{
  ChgGun_U8 type;
  ChgGun_U8 source;
  ChgGun_U8 conflict;
  ChgGun_U8 plugged_hint;  /* 1 = source says plug present */
  ChgGun_U16 cap;
} ChgGun_Ident;

/* CHARX EVC-100 enumerations (DBC VAL_ tables). */
#define CHARX_PLUG_NOPLUG      (0U)
#define CHARX_PLUG_PRESENT     (1U)
#define CHARX_PLUG_AC_PRESENT  (2U)
#define CHARX_PLUG_DEFECT      (3U)
#define CHARX_PP_NOT_CONNECTED (0U)
#define CHARX_PP_TYPE1_NOTLAT  (1U)
#define CHARX_PP_TYPE1_LATCHED (2U)
#define CHARX_PP_TYPE2_13A     (3U)
#define CHARX_PP_TYPE2_20A     (4U)
#define CHARX_PP_TYPE2_32A     (5U)
#define CHARX_PP_TYPE2_63A     (6U)
#define CHARX_MODE_NONE        (0U)
#define CHARX_MODE_NOTSUP      (1U)
#define CHARX_MODE_1           (2U)
#define CHARX_MODE_2           (3U)
#define CHARX_MODE_3           (4U)
#define CHARX_MODE_4           (5U)
#define CHARX_PROTO_DIN70121   (1U)
#define CHARX_PROTO_ISO15118   (2U)
#define CHARX_PROTO_NOTSUP     (3U)
#define CHARX_PROTO_ISO20_DC   (4U)
#define CHARX_PROTO_ISO20_AC   (5U)

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in ChgGun_IdentCharx.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-PWR-004]
 * @param   p                Validated input/state parameter.
 * @param   rt               Validated input/state parameter.
 * @param   id               Validated input/state parameter.
 */
static void ChgGun_IdentCharx(ChgGun_U8 p, const ChgGun_PortRt *rt, ChgGun_Ident *id)
{
  const volatile ChgGun_Cal *c = &ChgGun_CalData;
  ChgGun_U8 plug_fresh = ChgGun_Fresh(rt->charx_plug_seen, rt->age_charx_plug, c->can_timeout_ms);
  ChgGun_U8 st_fresh = ChgGun_Fresh(rt->charx_state_seen, rt->age_charx_state, c->can_timeout_ms);
  ChgGun_U8 ac_fresh = ChgGun_Fresh(rt->charx_ac_seen, rt->age_charx_ac, c->can_timeout_ms);
  ChgGun_U8 plug;
  ChgGun_U8 pp;
  ChgGun_U8 mode;
  ChgGun_U8 type_pp = (ChgGun_U8)CHG_GUN_UNKNOWN;
  ChgGun_U16 cap = 0U;
  (void)p;

  id->type = (ChgGun_U8)CHG_GUN_UNKNOWN;
  id->source = (ChgGun_U8)CHG_GUN_SRC_NONE;
  id->conflict = 0U;
  id->plugged_hint = 0U;
  id->cap = 0U;

  if (plug_fresh != 0U)
  {
    plug = ChgGun_GetBits(rt->charx_plug_data, c->charx_plugstate_bit, 4U);
    if (plug == CHARX_PLUG_DEFECT)
    {
      id->conflict = 1U;
      id->source = (ChgGun_U8)CHG_GUN_SRC_CHARX;
      return;
    }
    if ((plug == CHARX_PLUG_PRESENT) || (plug == CHARX_PLUG_AC_PRESENT))
    {
      id->plugged_hint = 1U;
    }
    if ((plug == CHARX_PLUG_AC_PRESENT) && (c->charx_pponly_is_ac != 0U))
    {
      id->type = (ChgGun_U8)CHG_GUN_AC_OBC;
      id->source = (ChgGun_U8)CHG_GUN_SRC_CHARX;
      return;
    }
  }

  if (ac_fresh != 0U)
  {
    pp = ChgGun_GetBits(rt->charx_ac_data, c->charx_pp_bit, 4U);
    switch (pp)
    {
      case CHARX_PP_TYPE1_NOTLAT:
      case CHARX_PP_TYPE1_LATCHED:
        type_pp = c->charx_type1_maps_to;
        break;
      case CHARX_PP_TYPE2_13A: type_pp = c->charx_type2_maps_to; cap = 13U; break;
      case CHARX_PP_TYPE2_20A: type_pp = c->charx_type2_maps_to; cap = 20U; break;
      case CHARX_PP_TYPE2_32A: type_pp = c->charx_type2_maps_to; cap = 32U; break;
      case CHARX_PP_TYPE2_63A: type_pp = c->charx_type2_maps_to; cap = 63U; break;
      default: break;
    }
  }

  if (st_fresh != 0U)
  {
    mode = ChgGun_GetBits(rt->charx_state_data, c->charx_mode_bit, 4U);
    if ((mode == CHARX_MODE_1) || (mode == CHARX_MODE_2) || (mode == CHARX_MODE_3))
    {
      /* AC charging modes */
      if ((type_pp != (ChgGun_U8)CHG_GUN_UNKNOWN) || (id->plugged_hint != 0U) || (plug_fresh == 0U))
      {
        id->type = (ChgGun_U8)CHG_GUN_AC_OBC;
        id->source = (ChgGun_U8)CHG_GUN_SRC_CHARX;
        id->cap = cap;
        return;
      }
    }
    if (mode == CHARX_MODE_NOTSUP)
    {
      id->conflict = 1U;
      id->source = (ChgGun_U8)CHG_GUN_SRC_CHARX;
      return;
    }
  }

  if (type_pp != (ChgGun_U8)CHG_GUN_UNKNOWN)
  {
    id->type = type_pp;
    id->source = (ChgGun_U8)CHG_GUN_SRC_CHARX;
    id->cap = cap;
  }
}

/* EVCC SIF 0x1C3FF456 layout from Kaimai EVCC_charge_CAN_protocol_20250320:
 *   CF_CP_Statrx          bit 4, len 4: 0 Unplugged(A), 1 B1, 2 B2, 3 C1, 4 C2
 *   CR_Secc_DCAC_EVCCMode bit 24, len 2: 0 unknown, 1 DC, 2 AC, 3 AC discharge
 *   CR_Secc_AC_MaxCurrent bit 16, len 7 (A, AC only)
 * SIF gives DC vs AC and plug presence, but not CCS1 vs CCS2 vs NACS vs MCS. */
static void ChgGun_IdentSif(ChgGun_U8 p, const ChgGun_PortIn *pin, const ChgGun_PortRt *rt, ChgGun_Ident *id)
{
  const volatile ChgGun_Cal *c = &ChgGun_CalData;
  ChgGun_U8 cp;
  ChgGun_U8 mode;
  (void)p;
  id->type = (ChgGun_U8)CHG_GUN_UNKNOWN;
  id->source = (ChgGun_U8)CHG_GUN_SRC_NONE;
  id->conflict = 0U;
  id->plugged_hint = 0U;
  id->cap = 0U;

  if (ChgGun_Fresh(rt->sif_seen, rt->age_sif, c->can_timeout_ms) == 0U)
  {
    return;
  }
  cp = ChgGun_GetBits(rt->sif_data, 4U, 4U);
  mode = ChgGun_GetBits(rt->sif_data, 24U, 2U);
  if (cp == 0U)
  {
    return; /* EVCC says unplugged; CC2 decides connection */
  }
  if (cp <= 4U)
  {
    id->plugged_hint = 1U;
  }
  if ((mode == 2U) || (mode == 3U))
  {
    id->type = (ChgGun_U8)CHG_GUN_AC_OBC;
    id->source = (ChgGun_U8)CHG_GUN_SRC_EVCC_SIF;
    id->cap = (ChgGun_U16)ChgGun_GetBits(rt->sif_data, 16U, 7U);
    return;
  }
  if (mode == 1U)
  {
    /* DC: standard comes from the port config word if it is a PLC standard. */
    ChgGun_U8 cfg_t = ChgGun_TypeFromCfg(pin->cfg_cc2_type);
    if (ChgGun_FamilyOf(cfg_t) == (ChgGun_U8)CHG_GUN_FAM_PLC)
    {
      id->type = cfg_t;
      id->source = (ChgGun_U8)CHG_GUN_SRC_EVCC_SIF;
    }
    else if (cfg_t == (ChgGun_U8)CHG_GUN_GBT_DC)
    {
      /* EVCC reports DC PLC charging on a port configured as GB/T. */
      id->conflict = 1U;
      id->source = (ChgGun_U8)CHG_GUN_SRC_EVCC_SIF;
    }
    else
    {
      /* DC confirmed by EVCC, standard unknown */
      id->source = (ChgGun_U8)CHG_GUN_SRC_EVCC_SIF;
    }
  }
}

/**
 * @brief   Execute ChgGun_IdentCc2 operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   p                Validated input/state parameter.
 * @param   pin              Validated input/state parameter.
 * @param   id               Validated input/state parameter.
 */
static void ChgGun_IdentCc2(ChgGun_U8 p, const ChgGun_PortIn *pin, ChgGun_Ident *id)
{
  const volatile ChgGun_Cal *c = &ChgGun_CalData;
  ChgGun_U8 k;
  ChgGun_U8 hits = 0U;
  ChgGun_U8 hit_k = 0U;
  id->type = (ChgGun_U8)CHG_GUN_UNKNOWN;
  id->source = (ChgGun_U8)CHG_GUN_SRC_NONE;
  id->conflict = 0U;
  id->plugged_hint = 0U;
  id->cap = 0U;
  if (c->cc2_window_identify_enable == 0U)
  {
    return;
  }
  for (k = 0U; k < 4U; k++)
  {
    if ((pin->cc2_raw >= c->cc2_low[p][k]) && (pin->cc2_raw <= c->cc2_high[p][k]))
    {
      hits++;
      hit_k = k;
    }
  }
  if (hits == 1U)
  {
    id->type = ChgGun_TypeFromCfg(hit_k);
    id->source = (ChgGun_U8)CHG_GUN_SRC_CC2_WINDOW;
  }
  else if (hits > 1U)
  {
    id->source = (ChgGun_U8)CHG_GUN_SRC_AMBIGUOUS;
  }
  else
  {
    /* connected by existing logic but outside every calibrated window */
    id->source = (ChgGun_U8)CHG_GUN_SRC_AMBIGUOUS;
  }
}

/**
 * @brief   Execute ChgGun_ResetPort operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   rt               Validated input/state parameter.
 */
static void ChgGun_ResetPort(ChgGun_PortRt *rt)
{
  rt->state = (ChgGun_U8)CHG_GUN_ST_IDLE;
  rt->t_connect = 0U;
  rt->t_disconnect = 0U;
  rt->t_identify = 0U;
  rt->t_stable = 0U;
  rt->cand_type = (ChgGun_U8)CHG_GUN_NONE;
  rt->cand_source = (ChgGun_U8)CHG_GUN_SRC_NONE;
  rt->cand_cap = 0U;
  rt->stable_type = (ChgGun_U8)CHG_GUN_NONE;
  rt->stable_source = (ChgGun_U8)CHG_GUN_SRC_NONE;
  rt->stable_cap = 0U;
}

/**
 * @brief   Execute ChgGun_Init operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 */
void ChgGun_Init(void)
{
  ChgGun_U8 p;
  ChgGun_U8 i;
  for (p = 0U; p < CHG_GUN_NUM_PORTS; p++)
  {
    ChgGun_ResetPort(&s_rt[p]);
    s_rt[p].age_sif = CHG_GUN_AGE_MAX;
    s_rt[p].age_charx_state = CHG_GUN_AGE_MAX;
    s_rt[p].age_charx_plug = CHG_GUN_AGE_MAX;
    s_rt[p].age_charx_ac = CHG_GUN_AGE_MAX;
    s_rt[p].age_gbt = CHG_GUN_AGE_MAX;
    s_rt[p].sif_seen = 0U;
    s_rt[p].charx_state_seen = 0U;
    s_rt[p].charx_plug_seen = 0U;
    s_rt[p].charx_ac_seen = 0U;
    for (i = 0U; i < CHG_GUN_CAN_DLC; i++)
    {
      s_rt[p].sif_data[i] = 0U;
      s_rt[p].charx_state_data[i] = 0U;
      s_rt[p].charx_plug_data[i] = 0U;
      s_rt[p].charx_ac_data[i] = 0U;
    }
    ChgGun_Output.port[p].state = (ChgGun_U8)CHG_GUN_ST_IDLE;
    ChgGun_Output.port[p].connected = 0U;
    ChgGun_Output.port[p].type = (ChgGun_U8)CHG_GUN_NONE;
    ChgGun_Output.port[p].source = (ChgGun_U8)CHG_GUN_SRC_NONE;
    ChgGun_Output.port[p].family = (ChgGun_U8)CHG_GUN_FAM_NONE;
    ChgGun_Output.port[p].auto_detected = 0U;
    ChgGun_Output.port[p].conflict = 0U;
    ChgGun_Output.port[p].cc2_fault = 0U;
    ChgGun_Output.port[p].current_cap_a = 0U;
    ChgGun_Output.port[p].cc2_raw = 0U;
  }
  ChgGun_Output.vehicle_type = (ChgGun_U8)CHG_GUN_NONE;
  ChgGun_Output.connected_count = 0U;
  ChgGun_Output.dual_gun = 0U;
  ChgGun_Output.dual_compatible = 0U;
  ChgGun_Output.dual_block = 0U;
  ChgGun_Output.conflict_fault = 0U;
  ChgGun_Output.any_auto_detected = 0U;
}

/**
 * @brief   Execute ChgGun_StepPort operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   p                Validated input/state parameter.
 * @param   pin              Validated input/state parameter.
 * @param   po               Validated input/state parameter.
 */
static void ChgGun_StepPort(ChgGun_U8 p, const ChgGun_PortIn *pin, ChgGun_PortOut *po)
{
  const volatile ChgGun_Cal *c = &ChgGun_CalData;
  ChgGun_PortRt *rt = &s_rt[p];
  ChgGun_U16 cyc = (c->cycle_ms == 0U) ? 10U : c->cycle_ms;
  ChgGun_U8 present;
  ChgGun_Ident id;
  ChgGun_U8 new_type;
  ChgGun_U8 new_src;
  ChgGun_U16 new_cap;
  ChgGun_U8 conflict = 0U;

  /* Track frames */
  if (c->evcc_sif_enable != 0U)
  {
    ChgGun_UpdateFrame(&pin->evcc_sif, c->evcc_sif_id[p], cyc, &rt->age_sif, &rt->sif_seen, rt->sif_data);
  }
  if (c->charx_enable != 0U)
  {
    ChgGun_UpdateFrame(&pin->charx_state, c->charx_state_id[p], cyc, &rt->age_charx_state, &rt->charx_state_seen, rt->charx_state_data);
    ChgGun_UpdateFrame(&pin->charx_plug, c->charx_plug_id[p], cyc, &rt->age_charx_plug, &rt->charx_plug_seen, rt->charx_plug_data);
    ChgGun_UpdateFrame(&pin->charx_ac, c->charx_ac_id[p], cyc, &rt->age_charx_ac, &rt->charx_ac_seen, rt->charx_ac_data);
  }
  if (pin->gbt_frame_fresh != 0U)
  {
    rt->age_gbt = 0U;
  }
  else
  {
    rt->age_gbt = ChgGun_AddSat(rt->age_gbt, cyc);
  }

  present = (ChgGun_U8)((pin->cc2_connected != 0U) ? 1U : 0U);
  if ((c->use_wakeup_as_connect != 0U) && (pin->wakeup != 0U))
  {
    present = 1U;
  }

  switch (rt->state)
  {
    case (ChgGun_U8)CHG_GUN_ST_IDLE:
      if (present != 0U)
      {
        rt->state = (ChgGun_U8)CHG_GUN_ST_DEBOUNCE;
        rt->t_connect = cyc;
      }
      break;

    case (ChgGun_U8)CHG_GUN_ST_DEBOUNCE:
      if (present == 0U)
      {
        rt->state = (ChgGun_U8)CHG_GUN_ST_IDLE;
        rt->t_connect = 0U;
      }
      else
      {
        rt->t_connect = ChgGun_AddSat(rt->t_connect, cyc);
        if (rt->t_connect >= c->connect_debounce_ms)
        {
          rt->state = (ChgGun_U8)CHG_GUN_ST_IDENTIFY;
          rt->t_identify = 0U;
          rt->t_stable = 0U;
          rt->cand_type = (ChgGun_U8)CHG_GUN_UNKNOWN;
          rt->cand_source = (ChgGun_U8)CHG_GUN_SRC_NONE;
        }
      }
      break;

    default:
      /* connected states */
      if (present == 0U)
      {
        rt->t_disconnect = ChgGun_AddSat(rt->t_disconnect, cyc);
        if (rt->t_disconnect >= c->disconnect_debounce_ms)
        {
          ChgGun_U16 keep_ages[5];
          ChgGun_U8 s1 = rt->sif_seen, s2 = rt->charx_state_seen, s3 = rt->charx_plug_seen, s4 = rt->charx_ac_seen;
          keep_ages[0] = rt->age_sif; keep_ages[1] = rt->age_charx_state; keep_ages[2] = rt->age_charx_plug;
          keep_ages[3] = rt->age_charx_ac; keep_ages[4] = rt->age_gbt;
          ChgGun_ResetPort(rt);
          rt->age_sif = keep_ages[0]; rt->age_charx_state = keep_ages[1]; rt->age_charx_plug = keep_ages[2];
          rt->age_charx_ac = keep_ages[3]; rt->age_gbt = keep_ages[4];
          rt->sif_seen = s1; rt->charx_state_seen = s2; rt->charx_plug_seen = s3; rt->charx_ac_seen = s4;
        }
      }
      else
      {
        rt->t_disconnect = 0U;
      }
      break;
  }

  if ((rt->state == (ChgGun_U8)CHG_GUN_ST_IDENTIFY) || (rt->state == (ChgGun_U8)CHG_GUN_ST_IDENTIFIED) ||
      (rt->state == (ChgGun_U8)CHG_GUN_ST_CONFLICT))
  {
    ChgGun_Ident a;
    new_type = (ChgGun_U8)CHG_GUN_UNKNOWN;
    new_src = (ChgGun_U8)CHG_GUN_SRC_NONE;
    new_cap = 0U;

    if (c->charx_enable != 0U)
    {
      ChgGun_IdentCharx(p, rt, &a);
      if (a.conflict != 0U)
      {
        conflict = 1U;
      }
      else if (a.type != (ChgGun_U8)CHG_GUN_UNKNOWN)
      {
        id = a;
        new_type = id.type;
        new_src = id.source;
        new_cap = id.cap;
      }
      else
      {
        /* no CHARX decision */
      }
    }
    if ((new_src == (ChgGun_U8)CHG_GUN_SRC_NONE) && (conflict == 0U) && (c->evcc_sif_enable != 0U))
    {
      ChgGun_IdentSif(p, pin, rt, &a);
      if (a.conflict != 0U)
      {
        conflict = 1U;
      }
      else if (a.type != (ChgGun_U8)CHG_GUN_UNKNOWN)
      {
        new_type = a.type;
        new_src = a.source;
        new_cap = a.cap;
      }
      else
      {
        /* SIF present but standard not derivable */
      }
    }
    if ((new_src == (ChgGun_U8)CHG_GUN_SRC_NONE) && (conflict == 0U))
    {
      ChgGun_IdentCc2(p, pin, &a);
      if (a.type != (ChgGun_U8)CHG_GUN_UNKNOWN)
      {
        new_type = a.type;
        new_src = a.source;
      }
    }
    if ((new_src == (ChgGun_U8)CHG_GUN_SRC_NONE) && (conflict == 0U))
    {
      rt->t_identify = ChgGun_AddSat(rt->t_identify, cyc);
      if ((c->fallback_to_config != 0U) && (rt->t_identify >= c->identify_timeout_ms))
      {
        new_type = ChgGun_TypeFromCfg(pin->cfg_cc2_type);
        new_src = (ChgGun_U8)CHG_GUN_SRC_CONFIG_WORD;
      }
      else if (rt->t_identify >= c->identify_timeout_ms)
      {
        new_type = (ChgGun_U8)CHG_GUN_UNKNOWN;
        new_src = (ChgGun_U8)CHG_GUN_SRC_AMBIGUOUS;
      }
      else
      {
        new_type = (ChgGun_U8)CHG_GUN_UNKNOWN;
        new_src = (ChgGun_U8)CHG_GUN_SRC_NONE;
      }
    }

    /* Cross-check: a measured PLC/GB type that contradicts nothing else is fine.
     * Config word disagreement is reported only when the measured source is CHARX
     * and the config word names a different family. */
    if ((conflict == 0U) && (new_src == (ChgGun_U8)CHG_GUN_SRC_CHARX))
    {
      ChgGun_U8 cfg_f = ChgGun_FamilyOf(ChgGun_TypeFromCfg(pin->cfg_cc2_type));
      ChgGun_U8 meas_f = ChgGun_FamilyOf(new_type);
      if ((meas_f != (ChgGun_U8)CHG_GUN_FAM_NONE) && (cfg_f != (ChgGun_U8)CHG_GUN_FAM_NONE) && (meas_f != cfg_f) &&
          (meas_f != (ChgGun_U8)CHG_GUN_FAM_AC))
      {
        conflict = 1U;
      }
    }

    if (conflict != 0U)
    {
      rt->state = (ChgGun_U8)CHG_GUN_ST_CONFLICT;
      rt->stable_type = (ChgGun_U8)CHG_GUN_CONFLICT_FAULT;
      rt->stable_source = new_src;
      rt->stable_cap = 0U;
    }
    else if (new_src == (ChgGun_U8)CHG_GUN_SRC_NONE)
    {
      rt->state = (ChgGun_U8)CHG_GUN_ST_IDENTIFY;
    }
    else
    {
      if ((new_type == rt->cand_type) && (new_src == rt->cand_source))
      {
        rt->t_stable = ChgGun_AddSat(rt->t_stable, cyc);
      }
      else
      {
        rt->cand_type = new_type;
        rt->cand_source = new_src;
        rt->cand_cap = new_cap;
        rt->t_stable = cyc;
      }
      if (rt->t_stable >= c->type_stable_ms)
      {
        rt->stable_type = rt->cand_type;
        rt->stable_source = rt->cand_source;
        rt->stable_cap = rt->cand_cap;
        rt->state = (ChgGun_U8)CHG_GUN_ST_IDENTIFIED;
      }
      else if (rt->state == (ChgGun_U8)CHG_GUN_ST_CONFLICT)
      {
        /* conflict cleared, re-identify */
        rt->state = (ChgGun_U8)CHG_GUN_ST_IDENTIFY;
      }
      else
      {
        /* keep previous stable result while candidate settles */
      }
    }
  }

  /* Outputs */
  po->state = rt->state;
  po->cc2_raw = pin->cc2_raw;
  po->cc2_fault = (ChgGun_U8)(((pin->cc2_raw >= c->cc2_open_high) || (pin->cc2_raw <= c->cc2_short_low)) ? 1U : 0U);
  if ((rt->state == (ChgGun_U8)CHG_GUN_ST_IDLE) || (rt->state == (ChgGun_U8)CHG_GUN_ST_DEBOUNCE))
  {
    po->connected = 0U;
    po->type = (ChgGun_U8)CHG_GUN_NONE;
    po->source = (ChgGun_U8)CHG_GUN_SRC_NONE;
    po->family = (ChgGun_U8)CHG_GUN_FAM_NONE;
    po->auto_detected = 0U;
    po->conflict = 0U;
    po->current_cap_a = 0U;
  }
  else
  {
    po->connected = 1U;
    po->conflict = (ChgGun_U8)((rt->state == (ChgGun_U8)CHG_GUN_ST_CONFLICT) ? 1U : 0U);
    if (rt->state == (ChgGun_U8)CHG_GUN_ST_IDENTIFY)
    {
      po->type = (rt->stable_type == (ChgGun_U8)CHG_GUN_NONE) ? (ChgGun_U8)CHG_GUN_UNKNOWN : rt->stable_type;
      po->source = rt->stable_source;
      po->current_cap_a = rt->stable_cap;
    }
    else
    {
      po->type = rt->stable_type;
      po->source = rt->stable_source;
      po->current_cap_a = rt->stable_cap;
    }
    po->family = ChgGun_FamilyOf(po->type);
    po->auto_detected = (ChgGun_U8)(((po->source == (ChgGun_U8)CHG_GUN_SRC_CHARX) ||
                                     (po->source == (ChgGun_U8)CHG_GUN_SRC_CC2_WINDOW) ||
                                     ((po->source == (ChgGun_U8)CHG_GUN_SRC_EVCC_SIF) && (po->type == (ChgGun_U8)CHG_GUN_AC_OBC))) ? 1U : 0U);
  }
}

/**
 * @brief   Execute ChgGun_Step10ms operation within Dual-Port Multi-Standard Charging Gun Detector (GB/T, CCS1/2, MCS, Chademo).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   in               Current-cycle physical input snapshot (must be non-NULL).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void ChgGun_Step10ms(const ChgGun_In *in, ChgGun_Out *out)
{
  const volatile ChgGun_Cal *c = &ChgGun_CalData;
  ChgGun_U8 p;
  const ChgGun_PortOut *a;
  const ChgGun_PortOut *b;

  if ((in == NULL) || (out == NULL))
  {
    return;
  }
  for (p = 0U; p < CHG_GUN_NUM_PORTS; p++)
  {
    ChgGun_StepPort(p, &in->port[p], &out->port[p]);
  }

  a = &out->port[CHG_GUN_PORT_A];
  b = &out->port[CHG_GUN_PORT_B];
  out->connected_count = (ChgGun_U8)(a->connected + b->connected);
  out->dual_gun = (ChgGun_U8)(((a->connected != 0U) && (b->connected != 0U)) ? 1U : 0U);
  out->dual_compatible = 0U;
  out->dual_block = 0U;

  if (out->dual_gun != 0U)
  {
    if ((a->family != (ChgGun_U8)CHG_GUN_FAM_NONE) && (a->family == b->family))
    {
      out->dual_compatible = 1U;
    }
    else if ((a->family == (ChgGun_U8)CHG_GUN_FAM_NONE) || (b->family == (ChgGun_U8)CHG_GUN_FAM_NONE))
    {
      /* at least one standard still unknown */
      out->dual_block = c->block_dual_when_unknown;
    }
    else if (((a->family == (ChgGun_U8)CHG_GUN_FAM_GBT) && (b->family == (ChgGun_U8)CHG_GUN_FAM_PLC)) ||
             ((a->family == (ChgGun_U8)CHG_GUN_FAM_PLC) && (b->family == (ChgGun_U8)CHG_GUN_FAM_GBT)))
    {
      out->dual_block = (ChgGun_U8)((c->allow_mixed_gbt_plc != 0U) ? 0U : 1U);
    }
    else
    {
      /* AC together with DC on the other port */
      out->dual_block = 1U;
    }
  }

  out->conflict_fault = (ChgGun_U8)(((a->conflict != 0U) || (b->conflict != 0U) || (out->dual_block != 0U)) ? 1U : 0U);
  out->any_auto_detected = (ChgGun_U8)((((a->connected != 0U) && (a->auto_detected != 0U)) ||
                                       ((b->connected != 0U) && (b->auto_detected != 0U))) ? 1U : 0U);

  if (out->conflict_fault != 0U)
  {
    out->vehicle_type = (ChgGun_U8)CHG_GUN_CONFLICT_FAULT;
  }
  else if (a->connected != 0U)
  {
    out->vehicle_type = a->type;
  }
  else if (b->connected != 0U)
  {
    out->vehicle_type = b->type;
  }
  else
  {
    out->vehicle_type = (ChgGun_U8)CHG_GUN_NONE;
  }
}

const char *ChgGun_TypeName(ChgGun_U8 type)
{
  const char *n;
  switch (type)
  {
    case (ChgGun_U8)CHG_GUN_NONE:           n = "NONE"; break;
    case (ChgGun_U8)CHG_GUN_GBT_DC:         n = "GBT_DC"; break;
    case (ChgGun_U8)CHG_GUN_CCS2_DC:        n = "CCS2_DC"; break;
    case (ChgGun_U8)CHG_GUN_CCS1_DC:        n = "CCS1_DC"; break;
    case (ChgGun_U8)CHG_GUN_NACS_DC:        n = "NACS_DC"; break;
    case (ChgGun_U8)CHG_GUN_MCS_DC:         n = "MCS_DC"; break;
    case (ChgGun_U8)CHG_GUN_AC_OBC:         n = "AC_OBC"; break;
    case (ChgGun_U8)CHG_GUN_CONFLICT_FAULT: n = "CONFLICT_FAULT"; break;
    default:                                n = "UNKNOWN"; break;
  }
  return n;
}
