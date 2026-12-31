/**
 * @file    vdc_uds_bridge.h
 * @brief   Protected UDS Diagnostic & Flashing Bridge (CAN_CTRL_A <-> CAN_CTRL_B..F)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
 *
 * Architectural role:
 *   Allows an external diagnostic/flashing tester on the main vehicle diagnostic
 *   bus (CAN_CTRL_A / CANFD7, 500 kbit/s nominal, 2 Mbit/s data) to perform UDS
 *   (ISO 14229-1) diagnostics and ~3-minute flash programming on ANY downstream
 *   ECU physically wired to the Infineon TC297B VDC's 5 downstream CAN channels
 *   (CAN_CTRL_B..CAN_CTRL_F) when central gateway (GW) UDS routing is absent.
 *
 * Physical TC297B CAN channel mapping (verified against factory Service_CAN.c):
 *   - Host / Diagnostic side : VDC_CAN_CTRL_A (ch 0, CANFD7, 500k/2M CAN-FD) [FORBIDDEN as target]
 *   - Charge Gun 2 (Port B)  : VDC_CAN_CTRL_B (ch 1, PCAN5,  250k/2M CAN-FD) -> EVCC2 / Charger
 *   - Charge Gun 1 (Port A)  : VDC_CAN_CTRL_C (ch 2, PCAN1,  250k Classic)   -> EVCC1 / Charger
 *   - Powertrain Drive bus   : VDC_CAN_CTRL_D (ch 3, PCAN4,  500k Classic)   -> MCU1..4, TCU, GSM
 *   - Aux HV / Thermal bus   : VDC_CAN_CTRL_E (ch 4, PCAN3,  500k Classic)   -> PDU, DCDC1/2, DCAC, DCDC_H/OIL1, FCU_2, HPF_2, WPTC1/2
 *   - Battery Pack bus       : VDC_CAN_CTRL_F (ch 5, PCAN2,  500k Classic)   -> CMU1..6, BDU, FCU_1, HCU, HPF_1
 *
 * Modes supported (both enforce identical hard safety interlocks):
 *   1. Named Preset Mode (0x31 01/02/03 F0 B0) — 100% backward-compatible with
 *      v2026.12.30.6 indices 0x01..0x0D, expanded to 27 named ECUs (0x01..0x1B).
 *   2. Generic Physical-Channel Mode (0x31 01/02/03 F0 B1) — bridges ANY
 *      (downstream_ch in {1..5}, req_can_id, resp_can_id, flags) supporting both
 *      Classic CAN (<=8 B) and CAN-FD (<=64 B, optional BRS) bidirectionally.
 *
 * Safety contract (non-negotiable):
 *   1. Entry requires Extended Diagnostic Session (0x10 03) + UDS Security
 *      Access Level 1 (0x27 01/02) unlocked.
 *   2. Entry AND continuous operation require verified standstill
 *      (|veh_speed_kmh| <= 0.5 km/h), Neutral/Park gear, EPB applied, and no
 *      driver propulsion request.
 *   3. While active, VDC forces all motor torque commands to 0 Nm and drive
 *      enable to false (enforced in vdc_main.c).
 *   4. VDC's own UDS IDs (0x18DA27F1 / 0x18DAF127 / 0x18DBFFF1) and CAN_CTRL_A
 *      loopback (ch 0) are HARD-FORBIDDEN so the tester can always send 0x3E
 *      TesterPresent, query status, or stop the bridge.
 *   5. Inactivity beyond the lease timeout (default 5,000 ms) or S3 timeout
 *      automatically disables the bridge and restores normal idle state.
 */
#ifndef VDC_UDS_BRIDGE_H
#define VDC_UDS_BRIDGE_H

#include "vdc_types.h"
#include "vdc_can_if.h"

/** UDS Routine Identifier (Service 0x31) for named-preset UDS bridge (backward-compatible). */
#define VDC_UDS_RID_DIAG_BRIDGE          (0xF0B0U)

/** UDS Routine Identifier (Service 0x31) for protected generic physical-channel bridge. */
#define VDC_UDS_RID_DIAG_BRIDGE_GENERIC  (0xF0B1U)

/** Number of named preset downstream ECUs across CAN_CTRL_B..CAN_CTRL_F. */
#define VDC_BRIDGE_ECU_COUNT             (27U)

/** Sentinel target_index value reported when Generic Physical-Channel mode is active. */
#define VDC_BRIDGE_TARGET_GENERIC        (0xFFU)

/** Generic bridge flags bitmask (byte 9 of 0x31 01 F0 B1 option record). */
#define VDC_BRIDGE_FLAG_EXTENDED         (0x01U) /**< 1=29-bit Ext ID, 0=11-bit Std ID */
#define VDC_BRIDGE_FLAG_DOWNSTREAM_FD    (0x02U) /**< 1=CAN-FD (<=64B) on downstream ch (ch 1 only) */
#define VDC_BRIDGE_FLAG_DOWNSTREAM_BRS   (0x04U) /**< 1=BRS ON on downstream CAN-FD (requires DOWNSTREAM_FD) */
#define VDC_BRIDGE_FLAG_UPSTREAM_FD      (0x08U) /**< 1=CAN-FD (<=64B) on upstream CAN_CTRL_A responses */
#define VDC_BRIDGE_FLAG_UPSTREAM_BRS     (0x10U) /**< 1=BRS ON on upstream CAN_CTRL_A responses (requires UPSTREAM_FD) */
#define VDC_BRIDGE_FLAG_VALID_MASK       (0x1FU) /**< Valid flag bits; any upper bit rejected (NRC 0x31) */

/** Bounded FIFO depth per direction (power-of-2; zero heap allocation). */
#define VDC_BRIDGE_FIFO_DEPTH            (32U)

/** Default bridge inactivity lease timeout [ms] (matches ISO 14229 S3 = 5 s). */
#define VDC_BRIDGE_DEFAULT_LEASE_MS      (5000U)

/** Minimum and maximum configurable lease timeout via 0x31 01 option bytes [s]. */
#define VDC_BRIDGE_MIN_LEASE_S           (5U)
#define VDC_BRIDGE_MAX_LEASE_S           (60U)

/** ISO 15765-2 N_Bs timeout waiting for Flow Control [ms]. */
#define VDC_BRIDGE_N_BS_TIMEOUT_MS       (1000U)

/** Maximum consecutive Flow Control WAIT (FS=1) frames before aborting transfer. */
#define VDC_BRIDGE_WFT_MAX_DEFAULT       (16U)

/** Maximum CAN frames drained per direction per 1 ms tick to protect BSW mailboxes. */
#define VDC_BRIDGE_MAX_TX_PER_1MS        (2U)

/** Standstill speed gate threshold [km/h]. */
#define VDC_BRIDGE_MAX_SPEED_KMH         (0.5f)

/** Bridge lifecycle state. */
typedef enum {
    VDC_BRIDGE_ST_IDLE   = 0U, /**< Inactive: zero frames bridged, normal drive allowed */
    VDC_BRIDGE_ST_ACTIVE = 1U  /**< Active: target ECU/channel bridged, drive strictly disabled */
} vdc_uds_bridge_state_t;

/** Reason recorded when the bridge exits or aborts. */
typedef enum {
    VDC_BRIDGE_ABORT_NONE          = 0U, /**< Clean idle or active without abort */
    VDC_BRIDGE_ABORT_USER_STOP     = 1U, /**< Stopped cleanly via 0x31 02 F0 B0/B1 */
    VDC_BRIDGE_ABORT_TIMEOUT       = 2U, /**< Inactivity lease timer expired */
    VDC_BRIDGE_ABORT_S3_TIMEOUT    = 3U, /**< UDS S3 session timeout dropped session */
    VDC_BRIDGE_ABORT_SAFETY_SPEED  = 4U, /**< Vehicle speed exceeded 0.5 km/h */
    VDC_BRIDGE_ABORT_SAFETY_GEAR   = 5U, /**< Gear left Neutral/Park */
    VDC_BRIDGE_ABORT_SAFETY_EPB    = 6U, /**< EPB released while bridge active */
    VDC_BRIDGE_ABORT_SAFETY_DRIVE  = 7U  /**< Driver propulsion pedal requested */
} vdc_uds_bridge_abort_t;

/** Named preset downstream ECU descriptor. */
typedef struct {
    uint8_t        index;       /**< 1-based routine target index (0x01..0x1B) */
    uint8_t        sa;          /**< ISO 15765-2 / J1939 physical source address */
    uint32_t       req_id;      /**< Tester -> ECU physical request CAN ID (0x18DAxxF1) */
    uint32_t       resp_id;     /**< ECU -> Tester physical response CAN ID (0x18DAF1xx) */
    vdc_can_ctrl_t target_ctrl; /**< TC297B physical CAN controller hosting this ECU */
    bool           sa_verified; /**< True if UDS SA is verified from Windrose ECU catalog */
} vdc_bridge_ecu_desc_t;

/** Configuration record for Generic Physical-Channel Bridge (0x31 01 F0 B1). */
typedef struct {
    vdc_can_ctrl_t downstream_ch; /**< Physical downstream channel (must be 1..5, NEVER 0) */
    uint32_t       req_id;        /**< Tester -> ECU CAN ID (Std 11-bit or Ext 29-bit) */
    uint32_t       resp_id;       /**< ECU -> Tester CAN ID (must differ from req_id) */
    uint8_t        flags;         /**< Bitmask of VDC_BRIDGE_FLAG_* */
    uint16_t       lease_s;       /**< Inactivity lease timeout [s] (0 = default 5 s) */
} vdc_bridge_generic_cfg_t;

/** Live vehicle safety snapshot fed into the bridge gate every tick. */
typedef struct {
    float      veh_speed_kmh;   /**< Vehicle speed [km/h]; must be <= 0.5 km/h */
    vdc_gear_t logic_gear;      /**< Logical gear; must be VDC_GEAR_N */
    bool       epb_applied;     /**< Electronic parking brake applied; must be true */
    bool       drive_requested; /**< True if driver requests propulsion torque */
} vdc_bridge_safety_t;

/** Runtime diagnostics and ISO-TP counters (for telemetry & unit tests). */
typedef struct {
    vdc_uds_bridge_state_t state;
    vdc_uds_bridge_abort_t last_abort;
    bool                   generic_mode;       /**< True if active via 0xF0B1 generic mode */
    uint8_t                target_index;       /**< Active 1-based index, 0xFF generic, 0 idle */
    uint8_t                target_sa;          /**< Active ECU SA (0 if idle or generic) */
    vdc_can_ctrl_t         target_ctrl;        /**< Active downstream CAN channel (1..5) */
    uint32_t               active_req_id;      /**< Active Tester -> ECU CAN ID */
    uint32_t               active_resp_id;     /**< Active ECU -> Tester CAN ID */
    uint8_t                active_flags;       /**< Active VDC_BRIDGE_FLAG_* bitmask */
    uint32_t               lease_timeout_ms;   /**< Active inactivity timeout [ms] */
    uint32_t               idle_elapsed_ms;    /**< Time since last tester activity [ms] */
    uint32_t               host_to_target_tx;  /**< Frames forwarded Host -> Target */
    uint32_t               target_to_host_tx;  /**< Frames forwarded Target -> Host */
    uint32_t               fc_cts_count;       /**< ISO-TP FC FS=0 (CTS) observed */
    uint32_t               fc_wait_count;      /**< ISO-TP FC FS=1 (WAIT) observed */
    uint32_t               fc_ovflw_count;     /**< ISO-TP FC FS=2 (OVFLW) aborts */
    uint32_t               wft_overflow_count; /**< Transfers aborted by WFTmax exceeded */
    uint32_t               n_bs_timeout_count; /**< Transfers aborted by N_Bs FC timeout */
    uint32_t               tx_retry_count;     /**< BSW TX busy retries (backpressure) */
    uint32_t               dropped_frames;     /**< Frames dropped due to FIFO overflow */
    uint32_t               watchdog_kicks;     /**< 1 ms watchdog service ticks while active */
} vdc_bridge_stats_t;

/** Optional platform watchdog service callback invoked every 1 ms while active. */
typedef void (*vdc_bridge_wdg_cb_t)(void);

/** Initialize / reset bridge state, FIFOs, and statistics to safe IDLE. */
void vdc_uds_bridge_init(void);

/** Register optional platform watchdog service callback (called on every 1 ms tick). */
void vdc_uds_bridge_set_wdg_callback(vdc_bridge_wdg_cb_t cb);

/** Update live vehicle safety snapshot (called from 10 ms control loop or tests). */
void vdc_uds_bridge_update_safety(const vdc_bridge_safety_t *safety);

/** Returns true iff the given TC297B CAN channel has hardware/BSW CAN-FD TX/RX enabled. */
bool vdc_uds_bridge_channel_supports_canfd(vdc_can_ctrl_t ctrl);

/**
 * Enable named-preset bridge mode (0x31 01 F0 B0).
 *
 * @param target_code   Target index (0x01..0x1B) or unique verified ECU SA.
 * @param session_ext   True if UDS Extended Session (0x10 03) is active.
 * @param sec_unlocked  True if UDS Security Access Level >= 1 is unlocked.
 * @param lease_s       Optional lease timeout in seconds (0 = default 5 s).
 * @param out_nrc       Output ISO 14229 NRC on failure (0x00 on success).
 * @return true if bridge entered VDC_BRIDGE_ST_ACTIVE, false otherwise.
 */
bool vdc_uds_bridge_enable(uint8_t target_code,
                           bool session_ext,
                           bool sec_unlocked,
                           uint16_t lease_s,
                           uint8_t *out_nrc);

/**
 * Enable protected generic physical-channel bridge mode (0x31 01 F0 B1).
 *
 * Enforces the exact same safety gates as named-preset mode, plus hard rejects
 * ch 0 (CAN_CTRL_A), VDC own UDS IDs, req_id == resp_id, invalid Std/Ext ID
 * ranges, and CAN-FD on Classic-only channels (ch 2..5) with NRC 0x31.
 */
bool vdc_uds_bridge_enable_generic(const vdc_bridge_generic_cfg_t *cfg,
                                   bool session_ext,
                                   bool sec_unlocked,
                                   uint8_t *out_nrc);

/** Cleanly disable bridge mode (0x31 02 F0 B0/B1 or internal abort). */
void vdc_uds_bridge_disable(vdc_uds_bridge_abort_t reason);

/** Notify bridge of TesterPresent (0x3E) on VDC's own UDS ID to refresh lease. */
void vdc_uds_bridge_on_tester_present(void);

/**
 * Inspect an incoming CAN/CAN-FD frame from any controller.
 *
 * Never consumes VDC's own UDS IDs (0x18DA27F1 / 0x18DAF127 / 0x18DBFFF1).
 * When active and the frame matches the active target's request on CAN_CTRL_A
 * or response on target_ctrl, enqueues it into the ISO-TP-aware forwarding FIFO
 * (supporting both Classic <=8 B and CAN-FD <=64 B frames) and returns true.
 */
bool vdc_uds_bridge_on_can_rx(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame);

/**
 * 1 ms non-blocking scheduler step:
 *   - Re-checks safety interlocks and lease inactivity timeout
 *   - Services watchdog callback
 *   - Paces queued ISO-TP frames respecting BS, STmin, FS=1 WAIT, and BSW backpressure
 */
void vdc_uds_bridge_step_1ms(void);

/** Returns true iff bridge mode is currently active (used by vdc_main to clamp torque = 0). */
bool vdc_uds_bridge_is_active(void);

/** Copy current bridge statistics and state into *out. */
void vdc_uds_bridge_get_stats(vdc_bridge_stats_t *out);

/** Look up a named preset ECU descriptor by 1-based index (1..27) or SA; NULL if absent. */
const vdc_bridge_ecu_desc_t *vdc_uds_bridge_lookup_ecu(uint8_t target_code);

/**
 * Format compact status payload for 0x31 03 F0 B0/B1 (3 bytes):
 *   out[0] = state (0=idle, 1=active)
 *   out[1] = active target_index (0 if idle, 0xFF if generic mode)
 *   out[2] = last_abort reason code
 */
uint8_t vdc_uds_bridge_format_status(uint8_t *out, uint8_t max_len);

#endif /* VDC_UDS_BRIDGE_H */
