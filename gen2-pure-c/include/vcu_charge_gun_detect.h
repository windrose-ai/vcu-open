/**
 * Author: Wen Han (韩文), Windrose Technology
 * Date:   2026-12-29
 *
 * vcu_charge_gun_detect.h
 *
 * Windrose Technology — pure-C VCU charge-gun auto-detection module.
 * Engineering draft for review + bench/HIL. NOT approved for truck flash
 * until Wen Han explicitly authorizes a vehicle write.
 *
 * Windrose VCU (vehicle domain controller, = VCU) pure-C automatic
 * charge-gun detection module. C99, no dynamic memory, no floating point.
 * Facts: see charge_gun_detect_report.md.
 */
#ifndef VCU_CHARGE_GUN_DETECT_H
#define VCU_CHARGE_GUN_DETECT_H

typedef unsigned char  ChgGun_U8;
typedef unsigned short ChgGun_U16;
typedef unsigned long  ChgGun_U32;

#define CHG_GUN_PORT_A        (0U)   /* charge port 1, left,  SInVC_Chg1_CC2 */
#define CHG_GUN_PORT_B        (1U)   /* charge port 2, right, SInVC_Chg2_CC2 */
#define CHG_GUN_NUM_PORTS     (2U) /* Number of charge ports (left and right) */

#define CHG_GUN_CAN_DLC       (8U) /* Classic CAN payload length in bytes used by charge-gun frames */
#define CHG_GUN_ID_DISABLED   (0xFFFFFFFFUL)  /* calibration value: ID not configured */

/* Gun / inlet types reported by the module. */
typedef enum
{
  CHG_GUN_NONE           = 0,
  CHG_GUN_GBT_DC         = 1,
  CHG_GUN_CCS2_DC        = 2,
  CHG_GUN_CCS1_DC        = 3,
  CHG_GUN_NACS_DC        = 4,
  CHG_GUN_MCS_DC         = 5,
  CHG_GUN_AC_OBC         = 6,
  CHG_GUN_CONFLICT_FAULT = 7,
  CHG_GUN_UNKNOWN        = 8   /* connected, but standard cannot be determined */
} ChgGun_Type;

/* Where the reported type came from. */
typedef enum
{
  CHG_GUN_SRC_NONE        = 0,
  CHG_GUN_SRC_CHARX       = 1,  /* Phoenix CHARX plug/PP/CP/protocol frames */
  CHG_GUN_SRC_EVCC_SIF    = 2,  /* EVCC SIF frame (needs gateway or new RX slot) */
  CHG_GUN_SRC_CC2_WINDOW  = 3,  /* CC2 level matched exactly one calibrated window */
  CHG_GUN_SRC_CONFIG_WORD = 4,  /* existing LCC2/RCC2 config word (not auto) */
  CHG_GUN_SRC_AMBIGUOUS   = 5   /* several candidates, none unique */
} ChgGun_Source;

/* Per-port state machine. */
typedef enum
{
  CHG_GUN_ST_IDLE       = 0,  /* nothing connected */
  CHG_GUN_ST_DEBOUNCE   = 1,  /* connection seen, waiting debounce */
  CHG_GUN_ST_IDENTIFY   = 2,  /* connected, identifying standard */
  CHG_GUN_ST_IDENTIFIED = 3,  /* connected, standard stable */
  CHG_GUN_ST_CONFLICT   = 4   /* connected, contradictory evidence */
} ChgGun_State;

/* Inlet standard from the existing VCU config words (0..3). */
#define CHG_GUN_CFG_GBT   (0U)
#define CHG_GUN_CFG_CCS1  (1U) /* Inlet standard config word 1: CCS1 */
#define CHG_GUN_CFG_CCS2  (2U) /* Inlet standard config word 2: CCS2 */
#define CHG_GUN_CFG_MCS   (3U) /* Inlet standard config word 3: MCS */

/* Protocol family used for dual-gun compatibility. */
typedef enum
{
  CHG_GUN_FAM_NONE = 0,
  CHG_GUN_FAM_GBT  = 1,   /* GB/T 27930 vehicle-side DC */
  CHG_GUN_FAM_PLC  = 2,   /* DIN 70121 / ISO 15118 PLC: CCS1, CCS2, NACS, MCS */
  CHG_GUN_FAM_AC   = 3
} ChgGun_Family;

/* One received CAN frame (already read from a driver slot by the caller). */
typedef struct
{
  ChgGun_U32 id;                       /* 29-bit ID, extended flag removed */
  ChgGun_U8  dlc;
  ChgGun_U8  fresh;                    /* 1 = received in this cycle */
  ChgGun_U8  data[CHG_GUN_CAN_DLC];
} ChgGun_CanFrame;

/* Inputs for one port, one 10 ms cycle. */
typedef struct
{
  ChgGun_U16 cc2_raw;          /* SInVC_Chg1_CC2 / SInVC_Chg2_CC2 (ADC counts) */
  ChgGun_U8  cc2_connected;    /* existing debounced VCU result Out_ezo / Out_jj3 */
  ChgGun_U8  wakeup;           /* SInVC_Chg_Wakeup / SInVC_Chg_Wakeup2 */
  ChgGun_U8  cfg_cc2_type;     /* VehConfig_LCC2Type / RCC2Type (0..3) */
  ChgGun_U8  gbt_frame_fresh;  /* any GB/T 27930 charger frame on this port's charging CAN */
  ChgGun_CanFrame evcc_sif;    /* EVCC SIF, only if routed to VCU */
  ChgGun_CanFrame charx_state; /* CHARX CCL_ChargingState equivalent */
  ChgGun_CanFrame charx_plug;  /* CHARX CCL_SafePlugStates equivalent */
  ChgGun_CanFrame charx_ac;    /* CHARX CCL_External_AC equivalent */
} ChgGun_PortIn;

typedef struct
{
  ChgGun_PortIn port[CHG_GUN_NUM_PORTS];
} ChgGun_In;

typedef struct
{
  ChgGun_U8  state;          /* ChgGun_State */
  ChgGun_U8  connected;      /* 1 = gun present (debounced) */
  ChgGun_U8  type;           /* ChgGun_Type */
  ChgGun_U8  source;         /* ChgGun_Source */
  ChgGun_U8  family;         /* ChgGun_Family */
  ChgGun_U8  auto_detected;  /* 1 = type came from a measured signal, 0 = config word / none */
  ChgGun_U8  conflict;       /* 1 = contradictory evidence on this port */
  ChgGun_U8  cc2_fault;      /* 1 = CC2 short/open window (>=3150 or <=200, existing VCU thresholds) */
  ChgGun_U16 current_cap_a;  /* plug current capability in A, 0 = unknown */
  ChgGun_U16 cc2_raw;
} ChgGun_PortOut;

typedef struct
{
  ChgGun_PortOut port[CHG_GUN_NUM_PORTS];
  ChgGun_U8  vehicle_type;       /* ChgGun_Type for display; CONFLICT_FAULT if dual-gun blocked */
  ChgGun_U8  connected_count;    /* 0, 1 or 2 */
  ChgGun_U8  dual_gun;           /* 1 = both ports connected */
  ChgGun_U8  dual_compatible;    /* 1 = both connected and same family */
  ChgGun_U8  dual_block;         /* 1 = both connected and families incompatible / unknown-mixed */
  ChgGun_U8  conflict_fault;     /* 1 = any port conflict or dual_block */
  ChgGun_U8  any_auto_detected;  /* 1 = at least one connected port auto-detected */
} ChgGun_Out;

/* Calibration parameters (A2L: __RWP const volatile on the ECU build). */
typedef struct
{
  ChgGun_U16 cycle_ms;             /* call period, default 10 */
  ChgGun_U16 connect_debounce_ms;  /* default 200, same as existing CC2 debounce */
  ChgGun_U16 disconnect_debounce_ms;
  ChgGun_U16 identify_timeout_ms;  /* wait for CAN evidence before falling back */
  ChgGun_U16 can_timeout_ms;       /* frame considered lost after this */
  ChgGun_U16 type_stable_ms;       /* candidate must be stable this long */

  /* CC2 windows per port and standard, same order as config word 0..3.
   * Defaults copied from the factory calibration: all 600..2200. */
  ChgGun_U16 cc2_low[CHG_GUN_NUM_PORTS][4];
  ChgGun_U16 cc2_high[CHG_GUN_NUM_PORTS][4];
  ChgGun_U8  cc2_window_identify_enable; /* default 0: windows overlap, cannot identify */
  ChgGun_U16 cc2_open_high;        /* existing VCU fault threshold 3150 */
  ChgGun_U16 cc2_short_low;        /* existing VCU fault threshold 200 */
  ChgGun_U8  use_wakeup_as_connect; /* default 0 */
  ChgGun_U8  fallback_to_config;    /* default 1: report config-word standard when not identifiable */

  /* Dual gun: allow GB/T + PLC mixed pair? default 0 = block. */
  ChgGun_U8  allow_mixed_gbt_plc;
  /* Dual gun: if a port's standard is unknown, block? default 0 = allow (legacy behaviour). */
  ChgGun_U8  block_dual_when_unknown;

  /* EVCC SIF 0x1C3FF456 (Kaimai EVCC protocol 2025-03-20). Not received by VCU today. */
  ChgGun_U8  evcc_sif_enable;      /* default 0 */
  ChgGun_U32 evcc_sif_id[CHG_GUN_NUM_PORTS];

  /* Phoenix CHARX. Defaults are the EVC-100 DBC IDs; enable default 0 because
   * the CHARX connect advanced matrix is not confirmed to be identical. */
  ChgGun_U8  charx_enable;         /* default 0 */
  ChgGun_U32 charx_state_id[CHG_GUN_NUM_PORTS];
  ChgGun_U32 charx_plug_id[CHG_GUN_NUM_PORTS];
  ChgGun_U32 charx_ac_id[CHG_GUN_NUM_PORTS];
  /* Bit positions (Intel / little-endian start bit) and lengths. */
  ChgGun_U8  charx_plugstate_bit;  /* EVC-100: 16, len 4 */
  ChgGun_U8  charx_mode_bit;       /* EVC-100 CCL_ChargingMode: 32, len 4 */
  ChgGun_U8  charx_proto_bit;      /* EVC-100 CCL_ActualChargingProtocol: 40, len 4 */
  ChgGun_U8  charx_pp_bit;         /* EVC-100 CCL_ProximityPinState: 8, len 4 */
  ChgGun_U8  charx_cp_bit;         /* EVC-100 CCL_ControlPilotState: 16, len 4 */
  /* Inlet standard of the CHARX port when PP says Type1 / Type2.
   * Defaults follow IEC 62196 naming: Type1 -> CCS1, Type2 -> CCS2.
   * Set to CHG_GUN_NACS_DC etc. if the fitted inlet differs (TBD). */
  ChgGun_U8  charx_type1_maps_to;
  ChgGun_U8  charx_type2_maps_to;
  /* PP-only plug (CHARX "ACPlugPresent") means AC? default 1 */
  ChgGun_U8  charx_pponly_is_ac;
} ChgGun_Cal;

extern volatile ChgGun_Cal ChgGun_CalData;   /* calibration instance */
extern ChgGun_Out ChgGun_Output;            /* latest result (measurement) */

/**
 * @brief Initialise the charge-gun detector for both ports with default calibration and cleared state.
 */
void ChgGun_Init(void);
/**
 * @brief 10 ms charge-gun detection for both ports and combined outputs (connected, standard,
 *        conflict, drive inhibit).
 * @param in  Inputs for both ports (must be non-NULL).
 * @param out  Outputs (must be non-NULL).
 */
void ChgGun_Step10ms(const ChgGun_In *in, ChgGun_Out *out);

/**
 * @brief Return a readable name string for a gun type (for diagnostics).
 * @param type  Gun type.
 * @return Constant string.
 */
const char *ChgGun_TypeName(ChgGun_U8 type);

#endif /* VCU_CHARGE_GUN_DETECT_H */
