/**
 * @file    vcu_uds_bridge.h
 * @brief   Protected UDS Diagnostic & Flashing Bridge (CAN_CTRL_A <-> CAN_CTRL_B..F)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
 *
 * Architectural role:
 *   Allows an external diagnostic/flashing tester on the main vehicle diagnostic
 *   bus (CAN_CTRL_A / CANFD7, 500 kbit/s nominal, 2 Mbit/s data) to perform UDS
 *   (ISO 14229-1) diagnostics and ~3-minute flash programming on ANY downstream
 *   ECU physically wired to the Infineon TC297B VCU's 5 downstream CAN channels
 *   (CAN_CTRL_B..CAN_CTRL_F) when central gateway (GW) UDS routing is absent.
 *
 * Physical TC297B CAN channel mapping (verified against factory Service_CAN.c):
 *   - Host / Diagnostic side : VCU_CAN_CTRL_A (ch 0, CANFD7, 500k/2M CAN-FD) [FORBIDDEN as target]
 *   - Charge Gun 2 (Port B)  : VCU_CAN_CTRL_B (ch 1, PCAN5,  250k/2M CAN-FD) -> EVCC2 / Charger
 *   - Charge Gun 1 (Port A)  : VCU_CAN_CTRL_C (ch 2, PCAN1,  250k Classic)   -> EVCC1 / Charger
 *   - Powertrain Drive bus   : VCU_CAN_CTRL_D (ch 3, PCAN4,  500k Classic)   -> MCU1..4, TCU, GSM
 *   - Aux HV / Thermal bus   : VCU_CAN_CTRL_E (ch 4, PCAN3,  500k Classic)   -> PDU, DCDC1/2, DCAC, DCDC_H/OIL1, FCU_2, HPF_2, WPTC1/2
 *   - Battery Pack bus       : VCU_CAN_CTRL_F (ch 5, PCAN2,  500k Classic)   -> CMU1..6, BDU, FCU_1, HCU, HPF_1
 *
 * Modes supported:
 *   1. Named Preset flash/write Mode (0x31 01/02/03 F0 B0) — 100% backward-compatible
 *      with v2026.12.30.6 indices 0x01..0x0D, expanded to 27 named ECUs (0x01..0x1B).
 *   2. Generic Physical-Channel flash/write Mode (0x31 01/02/03 F0 B1) — bridges ANY
 *      (downstream_ch in {1..5}, req_can_id, resp_can_id, flags) supporting both
 *      Classic CAN (<=8 B) and CAN-FD (<=64 B, optional BRS) bidirectionally.
 *   3. Named Preset read-only Mode (0x31 01/02/03 F0 B2) — same target encoding as
 *      F0 B0; may run while the vehicle is driving; forwards only read services.
 *   4. Generic Physical-Channel read-only Mode (0x31 01/02/03 F0 B3) — same option
 *      record as F0 B1; may run while driving; forwards only read services.
 *
 * Existing tools that open/query/close F0 B0 and F0 B1 keep the flash/write contract.
 *
 * Shared entry gates (both modes):
 *   Extended Diagnostic Session (0x10 03) + UDS Security Access Level 1 (0x27 01/02).
 *
 * Flash/write safety contract (F0 B0 / F0 B1, non-negotiable):
 *   1. Entry AND continuous operation require verified standstill
 *      (|veh_speed_kmh| <= 0.5 km/h), Neutral/Park gear, EPB applied, and no
 *      driver propulsion request.
 *   2. While active, VCU forces all motor torque commands to 0 Nm and drive
 *      enable to false (enforced in vcu_main.c).
 *
 * Read-only contract (F0 B2 / F0 B3):
 *   1. Standstill, Neutral/Park, EPB and "no propulsion request" are NOT required.
 *   2. Torque is NOT forced to 0 Nm; drive remains enabled.
 *   3. Downstream requests are filtered to the documented read-service allowlist.
 *
 * Always:
 *   VCU's own UDS IDs (0x18DA27F1 / 0x18DAF127 / 0x18DBFFF1) and CAN_CTRL_A
 *   loopback (ch 0) are HARD-FORBIDDEN so the tester can always send 0x3E
 *   TesterPresent, query status, or stop the bridge.
 *   Inactivity beyond the lease timeout (default 5,000 ms) or S3 timeout
 *   automatically disables the bridge and restores normal idle state.
 */
#ifndef VCU_UDS_BRIDGE_H
#define VCU_UDS_BRIDGE_H

#include "vcu_types.h"
#include "vcu_can_if.h"

/** UDS Routine Identifier (Service 0x31) for named-preset UDS bridge (backward-compatible). */
#define VCU_UDS_RID_DIAG_BRIDGE          (0xF0B0U)

/** UDS Routine Identifier (Service 0x31) for protected generic physical-channel bridge. */
#define VCU_UDS_RID_DIAG_BRIDGE_GENERIC  (0xF0B1U)

/** UDS Routine Identifier (Service 0x31) for named-preset read-only bridge. */
#define VCU_UDS_RID_DIAG_BRIDGE_RO       (0xF0B2U)

/** UDS Routine Identifier (Service 0x31) for generic physical-channel read-only bridge. */
#define VCU_UDS_RID_DIAG_BRIDGE_GENERIC_RO (0xF0B3U)

/** NRC returned to the tester when read-only mode drops a non-allowlisted SID. */
#define VCU_BRIDGE_RO_REJECT_NRC         (0x31U)

/** Number of named preset downstream ECUs across CAN_CTRL_B..CAN_CTRL_F. */
#define VCU_BRIDGE_ECU_COUNT             (27U)

/** Sentinel target_index value reported when Generic Physical-Channel mode is active. */
#define VCU_BRIDGE_TARGET_GENERIC        (0xFFU)

/** Generic bridge flags bitmask (byte 9 of 0x31 01 F0 B1 option record). */
#define VCU_BRIDGE_FLAG_EXTENDED         (0x01U) /**< 1=29-bit Ext ID, 0=11-bit Std ID */
#define VCU_BRIDGE_FLAG_DOWNSTREAM_FD    (0x02U) /**< 1=CAN-FD (<=64B) on downstream ch (ch 1 only) */
#define VCU_BRIDGE_FLAG_DOWNSTREAM_BRS   (0x04U) /**< 1=BRS ON on downstream CAN-FD (requires DOWNSTREAM_FD) */
#define VCU_BRIDGE_FLAG_UPSTREAM_FD      (0x08U) /**< 1=CAN-FD (<=64B) on upstream CAN_CTRL_A responses */
#define VCU_BRIDGE_FLAG_UPSTREAM_BRS     (0x10U) /**< 1=BRS ON on upstream CAN_CTRL_A responses (requires UPSTREAM_FD) */
#define VCU_BRIDGE_FLAG_VALID_MASK       (0x1FU) /**< Valid flag bits; any upper bit rejected (NRC 0x31) */

/** Bounded FIFO depth per direction (power-of-2; zero heap allocation). */
#define VCU_BRIDGE_FIFO_DEPTH            (32U)

/** Default bridge inactivity lease timeout [ms] (matches ISO 14229 S3 = 5 s). */
#define VCU_BRIDGE_DEFAULT_LEASE_MS      (5000U)

/** Minimum and maximum configurable lease timeout via 0x31 01 option bytes [s]. */
#define VCU_BRIDGE_MIN_LEASE_S           (5U)
#define VCU_BRIDGE_MAX_LEASE_S           (60U) /* Maximum diagnostic bridge lease, s */

/** ISO 15765-2 N_Bs timeout waiting for Flow Control [ms]. */
#define VCU_BRIDGE_N_BS_TIMEOUT_MS       (1000U)

/** Maximum consecutive Flow Control WAIT (FS=1) frames before aborting transfer. */
#define VCU_BRIDGE_WFT_MAX_DEFAULT       (16U)

/** Maximum CAN frames drained per direction per 1 ms tick to protect BSW mailboxes. */
#define VCU_BRIDGE_MAX_TX_PER_1MS        (2U)

/** Standstill speed gate threshold [km/h]. */
#define VCU_BRIDGE_MAX_SPEED_KMH         (0.5f)

/** Bridge lifecycle state. */
typedef enum {
    VCU_BRIDGE_ST_IDLE   = 0U, /**< Inactive: zero frames bridged, normal drive allowed */
    VCU_BRIDGE_ST_ACTIVE = 1U  /**< Active: target ECU/channel bridged */
} vcu_uds_bridge_state_t;

/** Bridge access mode selected by the opening routine. */
typedef enum {
    VCU_BRIDGE_MODE_FLASH     = 0U, /**< F0 B0/B1: writes/flashing allowed, drive disabled */
    VCU_BRIDGE_MODE_READ_ONLY = 1U  /**< F0 B2/B3: read services only, drive allowed */
} vcu_uds_bridge_mode_t;

/** Reason recorded when the bridge exits or aborts. */
typedef enum {
    VCU_BRIDGE_ABORT_NONE          = 0U, /**< Clean idle or active without abort */
    VCU_BRIDGE_ABORT_USER_STOP     = 1U, /**< Stopped cleanly via 0x31 02 F0 B0/B1 */
    VCU_BRIDGE_ABORT_TIMEOUT       = 2U, /**< Inactivity lease timer expired */
    VCU_BRIDGE_ABORT_S3_TIMEOUT    = 3U, /**< UDS S3 session timeout dropped session */
    VCU_BRIDGE_ABORT_SAFETY_SPEED  = 4U, /**< Vehicle speed exceeded 0.5 km/h */
    VCU_BRIDGE_ABORT_SAFETY_GEAR   = 5U, /**< Gear left Neutral/Park */
    VCU_BRIDGE_ABORT_SAFETY_EPB    = 6U, /**< EPB released while bridge active */
    VCU_BRIDGE_ABORT_SAFETY_DRIVE  = 7U  /**< Driver propulsion pedal requested */
} vcu_uds_bridge_abort_t;

/** Named preset downstream ECU descriptor. */
typedef struct {
    uint8_t        index;       /**< 1-based routine target index (0x01..0x1B) */
    uint8_t        sa;          /**< ISO 15765-2 / J1939 physical source address */
    uint32_t       req_id;      /**< Tester -> ECU physical request CAN ID (0x18DAxxF1) */
    uint32_t       resp_id;     /**< ECU -> Tester physical response CAN ID (0x18DAF1xx) */
    vcu_can_ctrl_t target_ctrl; /**< TC297B physical CAN controller hosting this ECU */
    bool           sa_verified; /**< True if UDS SA is verified from Windrose ECU catalog */
} vcu_bridge_ecu_desc_t;

/** Configuration record for Generic Physical-Channel Bridge (0x31 01 F0 B1). */
typedef struct {
    vcu_can_ctrl_t downstream_ch; /**< Physical downstream channel (must be 1..5, NEVER 0) */
    uint32_t       req_id;        /**< Tester -> ECU CAN ID (Std 11-bit or Ext 29-bit) */
    uint32_t       resp_id;       /**< ECU -> Tester CAN ID (must differ from req_id) */
    uint8_t        flags;         /**< Bitmask of VCU_BRIDGE_FLAG_* */
    uint16_t       lease_s;       /**< Inactivity lease timeout [s] (0 = default 5 s) */
} vcu_bridge_generic_cfg_t;

/** Live vehicle safety snapshot fed into the bridge gate every tick. */
typedef struct {
    float      veh_speed_kmh;   /**< Vehicle speed [km/h]; must be <= 0.5 km/h */
    vcu_gear_t logic_gear;      /**< Logical gear; must be VCU_GEAR_N */
    bool       epb_applied;     /**< Electronic parking brake applied; must be true */
    bool       drive_requested; /**< True if driver requests propulsion torque */
} vcu_bridge_safety_t;

/** Runtime diagnostics and ISO-TP counters (for telemetry & unit tests). */
typedef struct {
    vcu_uds_bridge_state_t state;
    vcu_uds_bridge_abort_t last_abort;
    bool                   generic_mode;       /**< True if active via 0xF0B1/F0B3 generic mode */
    bool                   read_only;          /**< True if active in read-only mode (F0 B2/B3) */
    uint8_t                target_index;       /**< Active 1-based index, 0xFF generic, 0 idle */
    uint8_t                target_sa;          /**< Active ECU SA (0 if idle or generic) */
    vcu_can_ctrl_t         target_ctrl;        /**< Active downstream CAN channel (1..5) */
    uint32_t               active_req_id;      /**< Active Tester -> ECU CAN ID */
    uint32_t               active_resp_id;     /**< Active ECU -> Tester CAN ID */
    uint8_t                active_flags;       /**< Active VCU_BRIDGE_FLAG_* bitmask */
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
    uint32_t               rejected_sids;      /**< Read-only SID filter rejections */
    uint32_t               watchdog_kicks;     /**< 1 ms watchdog service ticks while active */
} vcu_bridge_stats_t;

/** Optional platform watchdog service callback invoked every 1 ms while active. */
typedef void (*vcu_bridge_wdg_cb_t)(void);

/**
 * @brief Initialise the diagnostic bridge: idle, FIFOs and ISO-TP contexts cleared, statistics cleared,
 *        safety snapshot default.
 */
void vcu_uds_bridge_init(void);

/**
 * @brief Register a watchdog callback serviced during long bridge transfers.
 * @param cb  Callback or NULL.
 */
void vcu_uds_bridge_set_wdg_callback(vcu_bridge_wdg_cb_t cb);

/**
 * @brief Update the vehicle safety snapshot (speed, gear, EPB, drive state) used by the bridge
 *        interlocks.
 * @param safety  Safety snapshot.
 */
void vcu_uds_bridge_update_safety(const vcu_bridge_safety_t *safety);

/**
 * @brief Tell whether a controller supports CAN-FD.
 * @param ctrl  Controller.
 * @return true if CAN-FD capable.
 */
bool vcu_uds_bridge_channel_supports_canfd(vcu_can_ctrl_t ctrl);

/**
 * @brief Enable the named-preset flash/write bridge (0x31 01 F0 B0) after checking extended session,
 *        security unlock, safety interlocks and target validity.
 * @param target_code  Preset target.
 * @param session_ext  Extended session active.
 * @param sec_unlocked  Security unlocked.
 * @param lease_s  Lease in s.
 * @return true if enabled.
 */
bool vcu_uds_bridge_enable(uint8_t target_code,
                           bool session_ext,
                           bool sec_unlocked,
                           uint16_t lease_s,
                           uint8_t *out_nrc);

/**
 * @brief Enable the named-preset read-only bridge (0x31 01 F0 B2). Session and security still apply;
 *        standstill / Neutral / EPB / propulsion gates do not.
 */
bool vcu_uds_bridge_enable_readonly(uint8_t target_code,
                                    bool session_ext,
                                    bool sec_unlocked,
                                    uint16_t lease_s,
                                    uint8_t *out_nrc);

/**
 * @brief Enable the generic physical-channel flash/write bridge (0x31 01 F0 B1) with the same safety
 *        gates, and reject CAN_CTRL_A, VCU own UDS IDs and equal request/response IDs.
 * @return true if enabled.
 */
bool vcu_uds_bridge_enable_generic(const vcu_bridge_generic_cfg_t *cfg,
                                   bool session_ext,
                                   bool sec_unlocked,
                                   uint8_t *out_nrc);

/**
 * @brief Enable the generic physical-channel read-only bridge (0x31 01 F0 B3). Same ID/channel checks
 *        as F0 B1; standstill interlocks are not applied.
 */
bool vcu_uds_bridge_enable_generic_readonly(const vcu_bridge_generic_cfg_t *cfg,
                                            bool session_ext,
                                            bool sec_unlocked,
                                            uint8_t *out_nrc);

/**
 * @brief Disable the bridge, clear queues and record the abort reason.
 * @param reason  Abort reason.
 */
void vcu_uds_bridge_disable(vcu_uds_bridge_abort_t reason);

/**
 * @brief Refresh the bridge lease on TesterPresent.
 */
void vcu_uds_bridge_on_tester_present(void);

/**
 * @brief Inspect a received frame and, when the bridge is active, queue matching tester requests or
 *        target responses for forwarding; never consumes the VCU's own UDS IDs.
 * @param ctrl  Source controller.
 * @param frame  Frame.
 * @return true if the frame was consumed by the bridge.
 */
bool vcu_uds_bridge_on_can_rx(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame);

/**
 * @brief 1 ms bridge step: service watchdog, re-check safety interlocks, apply lease timeout, and
 *        pace queued ISO-TP frames in both directions.
 */
void vcu_uds_bridge_step_1ms(void);

/**
 * @brief Return whether the bridge is active in either flash/write or read-only mode.
 * @return true if active.
 */
bool vcu_uds_bridge_is_active(void);

/**
 * @brief Return whether the active bridge is the read-only mode.
 * @return true if read-only mode is active.
 */
bool vcu_uds_bridge_is_read_only(void);

/**
 * @brief Return whether vcu_main must force 0 Nm and disable drive.
 *        True only while the flash/write bridge is active.
 * @return true if drive must be disabled.
 */
bool vcu_uds_bridge_requires_drive_disable(void);

/**
 * @brief Tell whether a UDS SID may be forwarded while read-only mode is active.
 * @param sid  ISO 14229 service identifier.
 * @return true if the SID is on the read-only allowlist.
 */
bool vcu_uds_bridge_readonly_sid_allowed(uint8_t sid);

/**
 * @brief Copy bridge statistics and state.
 * @param out  Output.
 */
void vcu_uds_bridge_get_stats(vcu_bridge_stats_t *out);

/**
 * @brief Look up a preset target ECU by 1-based index or source address.
 * @param target_code  Index or SA.
 * @return Descriptor or NULL.
 */
const vcu_bridge_ecu_desc_t *vcu_uds_bridge_lookup_ecu(uint8_t target_code);

/**
 * @brief Format the 3-byte bridge status for 0x31 03 F0 B0/B1/B2/B3: state, target index, last abort reason.
 * @param out  Output buffer.
 * @param max_len  Buffer size.
 * @return Bytes written (3), or 0 if too small.
 */
uint8_t vcu_uds_bridge_format_status(uint8_t *out, uint8_t max_len);

#endif /* VCU_UDS_BRIDGE_H */
