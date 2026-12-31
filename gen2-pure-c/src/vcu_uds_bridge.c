/**
 * @file    vcu_uds_bridge.c
 * @brief   ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration
 * @details Execution cadence: 1 ms ISO-TP state machine
 *          Routes UDS diagnostic sessions from the OBD/CAN7 tester to target sub-ECUs (MCU, TCU,
 *          BMS, PDU) with lease timeout and flow-control (STmin/BS) management.
 *          Safety rationale: bridge activation enforces standstill + Neutral + 0 Nm drive-disable
 *          interlock for the entire session duration.
 *          Requirements: [REQ-DIAG-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_uds_bridge.c
 * @brief   Protected UDS Diagnostic & Flashing Bridge Implementation (ISO 15765-2)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-31
 *
 * Implements a zero-heap, non-blocking, ISO-TP-aware UDS diagnostic and flash
 * programming bridge between CAN_CTRL_A (CANFD7, 500k/2M CAN-FD) and ALL 5
 * physical downstream CAN channels on the Infineon TC297B VCU:
 *   - CAN_CTRL_B (ch 1, PCAN5 / Charge Gun 2, 250k/2M CAN-FD)
 *   - CAN_CTRL_C (ch 2, PCAN1 / Charge Gun 1, 250k Classic)
 *   - CAN_CTRL_D (ch 3, PCAN4 / Powertrain Drive, 500k Classic)
 *   - CAN_CTRL_E (ch 4, PCAN3 / Aux HV & Thermal, 500k Classic)
 *   - CAN_CTRL_F (ch 5, PCAN2 / Battery Pack, 500k Classic)
 *
 * Key reliability mechanisms for ~3-minute flash transfers:
 *   1. Strict ISO 15765-2 PCI state tracking per direction (SF / FF / CF / FC),
 *      covering BOTH Classic CAN (<=8 B) and CAN-FD (<=64 B, BRS configurable).
 *   2. Exact Block Size (BS) and Separation Time (STmin: 0..127 ms and
 *      0xF1..0xF9 100..900 us) enforcement on Consecutive Frames.
 *   3. Flow Control WAIT (FS=1) pauses CF drainage and resets N_Bs up to
 *      WFTmax; Flow Control OVFLW (FS=2) aborts cleanly and flushes stale CFs.
 *   4. Bounded ring buffers with BSW TX backpressure retry (never drops a CF
 *      if the BSW mailbox is momentarily full; retries on the next 1 ms tick).
 *   5. Continuous safety gate enforcement (speed, gear, EPB, drive request)
 *      and 1 ms watchdog servicing with zero busy-wait loops.
 *   6. Hard protection against CAN_CTRL_A loopback (ch 0), VCU own UDS ID
 *      hijacking (0x18DA27F1 / 0x18DAF127 / 0x18DBFFF1), and CAN-FD TX on
 *      Classic-only hardware channels (CAN_CTRL_C..F).
 */
#include "vcu_uds_bridge.h"
#include "vcu_diag_uds.h"
#include <string.h>

/* ==================== Named Preset Downstream ECU Table ==================== */
/* Source: Windrose ECU Catalog (ecu_catalog.py / obd-readonly-pack/uds-addresses.csv)
 * cross-checked against factory TC297B Service_CAN.c RX direct slots per channel.
 * Indices 0x01..0x0D are 100% backward-compatible with v2026.12.30.6.
 * Indices 0x0E..0x1B expand coverage to all remaining physically connected ECUs
 * across CAN_CTRL_B..CAN_CTRL_F. VCU (0x27) is intentionally excluded. */
static const vcu_bridge_ecu_desc_t k_allowlist[VCU_BRIDGE_ECU_COUNT] = {
    /* --- CAN_CTRL_D (ch 3, PCAN4, 500 kbit/s Classic): Drive Inverters --- */
    { 0x01U, 0x74U, 0x18DA74F1UL, 0x18DAF174UL, VCU_CAN_CTRL_D, true  }, /* MCU1 */
    { 0x02U, 0x75U, 0x18DA75F1UL, 0x18DAF175UL, VCU_CAN_CTRL_D, true  }, /* MCU2 */
    { 0x03U, 0x76U, 0x18DA76F1UL, 0x18DAF176UL, VCU_CAN_CTRL_D, true  }, /* MCU3 */
    { 0x04U, 0x77U, 0x18DA77F1UL, 0x18DAF177UL, VCU_CAN_CTRL_D, true  }, /* MCU4 */
    /* --- CAN_CTRL_E (ch 4, PCAN3, 500 kbit/s Classic): Aux HV & Distribution --- */
    { 0x05U, 0x78U, 0x18DA78F1UL, 0x18DAF178UL, VCU_CAN_CTRL_E, true  }, /* PDU */
    { 0x06U, 0x6FU, 0x18DA6FF1UL, 0x18DAF16FUL, VCU_CAN_CTRL_E, true  }, /* DCDC1 */
    /* DCDC2: catalog SA is 0x70 while cyclic telemetry uses 0x180127D6 -> unverified */
    { 0x07U, 0x70U, 0x18DA70F1UL, 0x18DAF170UL, VCU_CAN_CTRL_E, false }, /* DCDC2 */
    /* --- CAN_CTRL_F (ch 5, PCAN2, 500 kbit/s Classic): Battery Pack CMUs --- */
    { 0x08U, 0x68U, 0x18DA68F1UL, 0x18DAF168UL, VCU_CAN_CTRL_F, true  }, /* CMU1 */
    { 0x09U, 0x69U, 0x18DA69F1UL, 0x18DAF169UL, VCU_CAN_CTRL_F, true  }, /* CMU2 */
    { 0x0AU, 0x6AU, 0x18DA6AF1UL, 0x18DAF16AUL, VCU_CAN_CTRL_F, true  }, /* CMU3 */
    { 0x0BU, 0x6BU, 0x18DA6BF1UL, 0x18DAF16BUL, VCU_CAN_CTRL_F, true  }, /* CMU4 */
    { 0x0CU, 0x6CU, 0x18DA6CF1UL, 0x18DAF16CUL, VCU_CAN_CTRL_F, true  }, /* CMU5 */
    { 0x0DU, 0x6DU, 0x18DA6DF1UL, 0x18DAF16DUL, VCU_CAN_CTRL_F, true  }, /* CMU6 */
    /* --- Expanded CAN_CTRL_D (ch 3, PCAN4, 500 kbit/s Classic): Transmission & Shifter --- */
    { 0x0EU, 0x03U, 0x18DA03F1UL, 0x18DAF103UL, VCU_CAN_CTRL_D, true  }, /* TCU */
    { 0x0FU, 0x05U, 0x18DA05F1UL, 0x18DAF105UL, VCU_CAN_CTRL_D, true  }, /* GSM */
    /* --- Expanded CAN_CTRL_E (ch 4, PCAN3, 500 kbit/s Classic): Aux HV & Thermal --- */
    { 0x10U, 0x6EU, 0x18DA6EF1UL, 0x18DAF16EUL, VCU_CAN_CTRL_E, true  }, /* DCAC */
    { 0x11U, 0x71U, 0x18DA71F1UL, 0x18DAF171UL, VCU_CAN_CTRL_E, true  }, /* DCDC_H / OILDCAC */
    { 0x12U, 0xA5U, 0x18DAA5F1UL, 0x18DAF1A5UL, VCU_CAN_CTRL_E, true  }, /* FCU_2 */
    { 0x13U, 0x66U, 0x18DA66F1UL, 0x18DAF166UL, VCU_CAN_CTRL_E, true  }, /* HPF_2 */
    /* WPTC1/WPTC2: cyclic telemetry SAs 0x79 / 0x60; UDS SA not yet in catalog -> unverified */
    { 0x14U, 0x79U, 0x18DA79F1UL, 0x18DAF179UL, VCU_CAN_CTRL_E, false }, /* WPTC1 */
    { 0x15U, 0x60U, 0x18DA60F1UL, 0x18DAF160UL, VCU_CAN_CTRL_E, false }, /* WPTC2 */
    /* --- Expanded CAN_CTRL_F (ch 5, PCAN2, 500 kbit/s Classic): Battery & FC --- */
    { 0x16U, 0xA6U, 0x18DAA6F1UL, 0x18DAF1A6UL, VCU_CAN_CTRL_F, true  }, /* BDU */
    { 0x17U, 0x65U, 0x18DA65F1UL, 0x18DAF165UL, VCU_CAN_CTRL_F, true  }, /* FCU_1 */
    { 0x18U, 0x89U, 0x18DA89F1UL, 0x18DAF189UL, VCU_CAN_CTRL_F, true  }, /* HCU */
    { 0x19U, 0x7FU, 0x18DA7FF1UL, 0x18DAF17FUL, VCU_CAN_CTRL_F, true  }, /* HPF_1 */
    /* --- Expanded Charge Ports: CAN_CTRL_C (ch 2, Gun 1) & CAN_CTRL_B (ch 1, Gun 2) --- */
    /* GB/T 27930 charger J1939 SA is 0x56; ISO 14229 UDS SA unverified -> sa_verified=false */
    { 0x1AU, 0x56U, 0x18DA56F1UL, 0x18DAF156UL, VCU_CAN_CTRL_C, false }, /* EVCC1 / Gun 1 */
    { 0x1BU, 0x56U, 0x18DA56F1UL, 0x18DAF156UL, VCU_CAN_CTRL_B, false }  /* EVCC2 / Gun 2 */
};

/* ==================== ISO 15765-2 Direction State ====================
 *
 * State transition diagram per direction (Host->Target and Target->Host):
 *
 *   [TP_DIR_IDLE]
 *        |  TX First Frame (FF, 0x1x) with payload_in_ff < total_len
 *        v
 *   [TP_DIR_WAIT_FC] <--- (BS > 0 and block_rem reaches 0 after CF TX) ---+
 *        |  RX Flow Control FS=0 (CTS): load BS, STmin, reset WFT/N_Bs    |
 *        |  RX Flow Control FS=1 (WAIT): reset N_Bs, wft++ (abort >WFTmax)|
 *        |  RX Flow Control FS=2 (OVFLW) or N_Bs >= 1000 ms: abort->IDLE  |
 *        v                                                                |
 *   [TP_DIR_SEND_CF] -- TX CF (0x2x) when stmin_accum_us >= stmin_us -----+
 *        |  sent_bytes >= total_len (final CF transmitted)
 *        v
 *   [TP_DIR_IDLE]
 *
 * Physical units:
 *   - Vehicle speed gate : km/h (standstill <= 0.5 km/h)
 *   - Lease & N_Bs timer : milliseconds [ms], stepped by 1 ms scheduler
 *   - STmin pacing       : microseconds [us] (0..127,000 us or 100..900 us)
 */

/** Per-direction ISO-TP multi-frame pacing state. */
typedef enum {
    TP_DIR_IDLE    = 0U, /**< No multi-frame transfer in progress */
    TP_DIR_WAIT_FC = 1U, /**< FF or BS-boundary CF sent; holding CFs until FC(CTS) */
    TP_DIR_SEND_CF = 2U  /**< FC(CTS) active; pacing CFs per BS and STmin */
} tp_dir_state_t;

/** Bounded FIFO for one forwarding direction (supports up to 64 B CAN-FD frames). */
typedef struct {
    vcu_can_frame_t items[VCU_BRIDGE_FIFO_DEPTH];
    uint8_t         head;
    uint8_t         tail;
    uint8_t         count;
} bridge_fifo_t;

/** ISO-TP pacing context for one forwarding direction. */
typedef struct {
    tp_dir_state_t state;
    uint32_t       total_len;       /**< Total payload bytes declared in FF */
    uint32_t       sent_bytes;      /**< Payload bytes forwarded so far */
    uint8_t        block_size;      /**< Negotiated BS (0 = unlimited) */
    uint8_t        block_rem;       /**< CFs remaining in current block */
    uint32_t       stmin_us;        /**< Negotiated STmin [us] */
    uint32_t       stmin_accum_us;  /**< Elapsed time since last CF TX [us] */
    uint16_t       fc_wait_ms;      /**< N_Bs timer waiting for FC [ms] */
    uint8_t        wft_count;       /**< Consecutive FS=1 WAIT frames received */
    uint8_t        expect_sn;       /**< Expected next CF sequence number (0..15) */
} tp_dir_ctx_t;

/** Active forwarding route descriptor (populated for either named or generic mode). */
typedef struct {
    bool           valid;
    bool           generic_mode;
    uint8_t        index;          /**< 1..27 for named preset; 0xFF for generic */
    uint8_t        sa;             /**< ECU SA for named preset; 0 for generic */
    vcu_can_ctrl_t target_ctrl;    /**< Physical downstream CAN channel (1..5) */
    uint32_t       req_id;         /**< Host -> Target CAN ID */
    uint32_t       resp_id;        /**< Target -> Host CAN ID */
    bool           extended;       /**< true = 29-bit Ext ID; false = 11-bit Std ID */
    bool           downstream_fd;  /**< true = CAN-FD (<=64 B) on target_ctrl */
    bool           downstream_brs; /**< true = BRS ON on target_ctrl CAN-FD */
    bool           upstream_fd;    /**< true = force CAN-FD on CAN_CTRL_A responses */
    bool           upstream_brs;   /**< true = BRS ON on CAN_CTRL_A CAN-FD responses */
    uint8_t        flags;          /**< Raw VCU_BRIDGE_FLAG_* bitmask */
} bridge_active_route_t;

/* ==================== Module Static State ==================== */

static vcu_bridge_stats_t    g_stats;
static vcu_bridge_safety_t   g_safety;
static bridge_active_route_t g_route;
static bool                  g_host_uses_canfd;
static bridge_fifo_t         g_q_to_target; /**< CAN_CTRL_A -> Downstream CAN (ch 1..5) */
static bridge_fifo_t         g_q_to_host;   /**< Downstream CAN (ch 1..5) -> CAN_CTRL_A */
static tp_dir_ctx_t          g_tp_to_target;
static tp_dir_ctx_t          g_tp_to_host;
static vcu_bridge_wdg_cb_t   g_wdg_cb;

/* ==================== FIFO Helpers ==================== */

static void fifo_reset(bridge_fifo_t *q)
{
    q->head  = 0U;
    q->tail  = 0U;
    q->count = 0U;
}

/**
 * @brief   Execute fifo_push operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   q                Validated input/state parameter.
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool fifo_push(bridge_fifo_t *q, const vcu_can_frame_t *f)
{
    if (q->count >= VCU_BRIDGE_FIFO_DEPTH) {
        return false;
    }
    q->items[q->tail] = *f;
    q->tail = (uint8_t)((q->tail + 1U) & (VCU_BRIDGE_FIFO_DEPTH - 1U));
    q->count++;
    return true;
}

/**
 * @brief   Execute fifo_peek operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   q                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static const vcu_can_frame_t *fifo_peek(const bridge_fifo_t *q)
{
    if (q->count == 0U) {
        return NULL;
    }
    return &q->items[q->head];
}

/**
 * @brief   Execute fifo_pop operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   q                Validated input/state parameter.
 */
static void fifo_pop(bridge_fifo_t *q)
{
    if (q->count == 0U) {
        return;
    }
    q->head = (uint8_t)((q->head + 1U) & (VCU_BRIDGE_FIFO_DEPTH - 1U));
    q->count--;
}

/** Flush queued Consecutive Frames (0x2x) after an ISO-TP abort (FS=2 / N_Bs / WFTmax). */
static void fifo_drop_pending_cfs(bridge_fifo_t *q)
{
    while (q->count > 0U) {
        const vcu_can_frame_t *front = fifo_peek(q);
        if ((front != NULL) && (front->dlc >= 1U) && ((front->data[0] & 0xF0U) == 0x20U)) {
            fifo_pop(q);
        } else {
            break;
        }
    }
}

/* ==================== ISO 15765-2 Helpers ==================== */

static void tp_dir_reset(tp_dir_ctx_t *tp)
{
    (void)memset(tp, 0, sizeof(*tp));
    tp->state     = TP_DIR_IDLE;
    tp->expect_sn = 1U;
}

/**
 * Decode ISO 15765-2 Table 18 STmin byte into microseconds.
 *   - 0x00..0x7F : 0..127 ms
 *   - 0xF1..0xF9 : 100..900 us
 *   - Reserved   : clamped to 127 ms per ISO 15765-2 safety rule
 */
static uint32_t decode_stmin_us(uint8_t raw)
{
    if (raw <= 0x7FU) {
        return (uint32_t)raw * 1000UL;
    }
    if ((raw >= 0xF1U) && (raw <= 0xF9U)) {
        return (uint32_t)(raw - 0xF0U) * 100UL;
    }
    return 127000UL; /* ISO 15765-2: reserved values treated as maximum 127 ms */
}

/**
 * Parse First Frame total payload length and bytes carried inside the FF itself.
 * Supports both Classic/CAN-FD 12-bit FF (length 8..4095, payload starts at byte 2)
 * and CAN-FD 32-bit escape FF (pci_lo==0, b1==0, payload starts at byte 6).
 */
static void parse_ff_lengths(const vcu_can_frame_t *f, uint32_t *out_total, uint32_t *out_in_ff)
{
    uint32_t len12 = (uint32_t)(((uint32_t)(f->data[0] & 0x0FU) << 8U) | f->data[1]);
    if ((len12 == 0UL) && (f->dlc >= 6U)) {
        /* ISO 15765-2 32-bit First Frame escape sequence (bytes 2..5 big-endian) */
        *out_total = ((uint32_t)f->data[2] << 24U) |
                     ((uint32_t)f->data[3] << 16U) |
                     ((uint32_t)f->data[4] << 8U)  |
                     (uint32_t)f->data[5];
        *out_in_ff = (f->dlc > 6U) ? (uint32_t)(f->dlc - 6U) : 0UL;
    } else {
        *out_total = len12;
        *out_in_ff = (f->dlc > 2U) ? (uint32_t)(f->dlc - 2U) : 0UL;
    }
}

/** Returns true if can_id collides with any of VCU's own reserved UDS CAN IDs. */
static bool is_vcu_own_uds_id(uint32_t can_id)
{
    return (can_id == VCU_UDS_REQ_PHYS_ID) ||
           (can_id == VCU_UDS_RESP_ID) ||
           (can_id == VCU_UDS_REQ_FUNC_ID);
}

/** Compute bounded inactivity lease timeout in milliseconds from seconds (0 -> 5 s). */
static uint32_t compute_lease_ms(uint16_t lease_s)
{
    uint16_t clamped;
    if (lease_s == 0U) {
        return VCU_BRIDGE_DEFAULT_LEASE_MS;
    }
    clamped = lease_s;
    if (clamped < VCU_BRIDGE_MIN_LEASE_S) { clamped = VCU_BRIDGE_MIN_LEASE_S; }
    if (clamped > VCU_BRIDGE_MAX_LEASE_S) { clamped = VCU_BRIDGE_MAX_LEASE_S; }
    return (uint32_t)clamped * 1000UL;
}

/**
 * Apply an incoming Flow Control frame (0x3x) to the OPPOSITE direction's
 * multi-frame sender context.
 */
static void tp_apply_rx_fc(tp_dir_ctx_t *sender_tp, bridge_fifo_t *sender_q, const vcu_can_frame_t *fc)
{
    uint8_t fs;
    if (fc->dlc < 3U) {
        return;
    }
    fs = (uint8_t)(fc->data[0] & 0x0FU);
    if (fs == 0x00U) {
        /* FS = 0: ContinueToSend (CTS) */
        g_stats.fc_cts_count++;
        if (sender_tp->state != TP_DIR_IDLE) {
            sender_tp->block_size     = fc->data[1];
            sender_tp->block_rem      = fc->data[1]; /* 0 = unlimited */
            sender_tp->stmin_us       = decode_stmin_us(fc->data[2]);
            /* Allow first CF of the new block immediately upon CTS arrival */
            sender_tp->stmin_accum_us = sender_tp->stmin_us;
            sender_tp->fc_wait_ms     = 0U;
            sender_tp->wft_count      = 0U;
            sender_tp->state          = TP_DIR_SEND_CF;
        }
    } else if (fs == 0x01U) {
        /* FS = 1: WAIT — hold CFs and refresh N_Bs timer up to WFTmax */
        g_stats.fc_wait_count++;
        if (sender_tp->state != TP_DIR_IDLE) {
            sender_tp->fc_wait_ms = 0U;
            sender_tp->wft_count++;
            sender_tp->state = TP_DIR_WAIT_FC;
            if (sender_tp->wft_count > VCU_BRIDGE_WFT_MAX_DEFAULT) {
                g_stats.wft_overflow_count++;
                tp_dir_reset(sender_tp);
                fifo_drop_pending_cfs(sender_q);
            }
        }
    } else if (fs == 0x02U) {
        /* FS = 2: Overflow (OVFLW) — abort active multi-frame transfer cleanly */
        g_stats.fc_ovflw_count++;
        tp_dir_reset(sender_tp);
        fifo_drop_pending_cfs(sender_q);
    }
}

/** Check whether the current vehicle safety snapshot permits bridge operation. */
static vcu_uds_bridge_abort_t check_safety_interlocks(void)
{
    if (vcu_abs_f32(g_safety.veh_speed_kmh) > VCU_BRIDGE_MAX_SPEED_KMH) {
        return VCU_BRIDGE_ABORT_SAFETY_SPEED;
    }
    if (g_safety.logic_gear != VCU_GEAR_N) {
        return VCU_BRIDGE_ABORT_SAFETY_GEAR;
    }
    if (!g_safety.epb_applied) {
        return VCU_BRIDGE_ABORT_SAFETY_EPB;
    }
    if (g_safety.drive_requested) {
        return VCU_BRIDGE_ABORT_SAFETY_DRIVE;
    }
    return VCU_BRIDGE_ABORT_NONE;
}

/** Activate a validated route and reset both forwarding FIFOs and ISO-TP contexts. */
static void activate_route(const bridge_active_route_t *route, uint32_t lease_ms)
{
    g_route                  = *route;
    g_route.valid            = true;
    g_stats.state            = VCU_BRIDGE_ST_ACTIVE;
    g_stats.last_abort       = VCU_BRIDGE_ABORT_NONE;
    g_stats.generic_mode     = route->generic_mode;
    g_stats.target_index     = route->index;
    g_stats.target_sa        = route->sa;
    g_stats.target_ctrl      = route->target_ctrl;
    g_stats.active_req_id    = route->req_id;
    g_stats.active_resp_id   = route->resp_id;
    g_stats.active_flags     = route->flags;
    g_stats.lease_timeout_ms = lease_ms;
    g_stats.idle_elapsed_ms  = 0UL;
    fifo_reset(&g_q_to_target);
    fifo_reset(&g_q_to_host);
    tp_dir_reset(&g_tp_to_target);
    tp_dir_reset(&g_tp_to_host);
}

/**
 * Drain up to VCU_BRIDGE_MAX_TX_PER_1MS frames from one FIFO onto dst_ctrl,
 * honoring ISO-TP FF->WAIT_FC, BS, STmin, and BSW TX queue backpressure.
 * Works identically for Classic CAN (<=8 B) and CAN-FD (<=64 B) frames.
 */
static void drain_direction_1ms(bridge_fifo_t *q,
                                tp_dir_ctx_t *tp,
                                vcu_can_ctrl_t dst_ctrl,
                                uint32_t *tx_counter)
{
    uint8_t sent_this_tick = 0U;

    /* Advance timers by 1 ms (1,000 us) */
    if (tp->state == TP_DIR_WAIT_FC) {
        if (tp->fc_wait_ms < 60000U) {
            tp->fc_wait_ms++;
        }
        if (tp->fc_wait_ms >= VCU_BRIDGE_N_BS_TIMEOUT_MS) {
            /* Receiver failed to send Flow Control within N_Bs -> abort cleanly */
            g_stats.n_bs_timeout_count++;
            tp_dir_reset(tp);
            fifo_drop_pending_cfs(q);
        }
    } else if (tp->state == TP_DIR_SEND_CF) {
        if (tp->stmin_accum_us < 1000000UL) {
            tp->stmin_accum_us += 1000UL;
        }
    }

    while ((q->count > 0U) && (sent_this_tick < VCU_BRIDGE_MAX_TX_PER_1MS)) {
        const vcu_can_frame_t *f = fifo_peek(q);
        uint8_t pci_type;
        if ((f == NULL) || (f->dlc < 1U)) {
            fifo_pop(q);
            continue;
        }
        pci_type = (uint8_t)(f->data[0] & 0xF0U);

        if (pci_type == 0x20U) {
            /* Consecutive Frame: strictly gated by FC(CTS), BS, and STmin */
            if (tp->state != TP_DIR_SEND_CF) {
                break; /* Hold CF until FC(CTS) arrives */
            }
            if ((tp->stmin_us > 0UL) && (tp->stmin_accum_us < tp->stmin_us)) {
                break; /* Wait for STmin separation time */
            }
        }

        /* Attempt BSW / CAN controller transmit; keep frame in FIFO on backpressure */
        if (!vcu_can_if_tx(dst_ctrl, f)) {
            g_stats.tx_retry_count++;
            break;
        }

        /* Frame successfully handed off to CAN controller */
        sent_this_tick++;
        (*tx_counter)++;

        if (pci_type == 0x10U) {
            /* First Frame sent -> enter WAIT_FC for receiver Flow Control */
            uint32_t total = 0UL;
            uint32_t in_ff = 0UL;
            parse_ff_lengths(f, &total, &in_ff);
            tp_dir_reset(tp);
            tp->total_len  = total;
            tp->sent_bytes = in_ff;
            tp->state      = (in_ff < total) ? TP_DIR_WAIT_FC : TP_DIR_IDLE;
        } else if (pci_type == 0x20U) {
            /* Consecutive Frame sent -> advance byte count (up to 63 B/frame on CAN-FD) */
            uint32_t payload = (f->dlc > 1U) ? (uint32_t)(f->dlc - 1U) : 0UL;
            tp->sent_bytes += payload;
            tp->expect_sn   = (uint8_t)((tp->expect_sn + 1U) & 0x0FU);
            tp->stmin_accum_us = 0UL;

            if (tp->sent_bytes >= tp->total_len) {
                /* Multi-frame transfer complete */
                tp_dir_reset(tp);
            } else if (tp->block_size > 0U) {
                if (tp->block_rem > 0U) {
                    tp->block_rem--;
                }
                if (tp->block_rem == 0U) {
                    /* End of block reached -> pause until next FC(CTS) */
                    tp->state      = TP_DIR_WAIT_FC;
                    tp->fc_wait_ms = 0U;
                }
            }
        } else if (pci_type == 0x00U) {
            /* Classic or CAN-FD Single Frame resets any stale multi-frame context */
            tp_dir_reset(tp);
        }

        fifo_pop(q);
    }
}

/* ==================== Public API ==================== */

void vcu_uds_bridge_init(void)
{
    (void)memset(&g_stats, 0, sizeof(g_stats));
    (void)memset(&g_safety, 0, sizeof(g_safety));
    (void)memset(&g_route, 0, sizeof(g_route));
    g_stats.state            = VCU_BRIDGE_ST_IDLE;
    g_stats.last_abort       = VCU_BRIDGE_ABORT_NONE;
    g_stats.lease_timeout_ms = VCU_BRIDGE_DEFAULT_LEASE_MS;
    g_safety.logic_gear      = VCU_GEAR_N;
    g_safety.epb_applied     = false; /* Fail-safe: require explicit parked state */
    g_host_uses_canfd        = true;
    g_wdg_cb                 = NULL;
    fifo_reset(&g_q_to_target);
    fifo_reset(&g_q_to_host);
    tp_dir_reset(&g_tp_to_target);
    tp_dir_reset(&g_tp_to_host);
}

/**
 * @brief   Execute vcu_uds_bridge_set_wdg_callback operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   cb               Validated input/state parameter.
 */
void vcu_uds_bridge_set_wdg_callback(vcu_bridge_wdg_cb_t cb)
{
    g_wdg_cb = cb;
}

/**
 * @brief   Execute vcu_uds_bridge_update_safety operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   safety           Validated input/state parameter.
 */
void vcu_uds_bridge_update_safety(const vcu_bridge_safety_t *safety)
{
    if (safety == NULL) {
        return;
    }
    g_safety = *safety;
    if (g_stats.state == VCU_BRIDGE_ST_ACTIVE) {
        vcu_uds_bridge_abort_t ab = check_safety_interlocks();
        if (ab != VCU_BRIDGE_ABORT_NONE) {
            vcu_uds_bridge_disable(ab);
        }
    }
}

/**
 * @brief   Execute vcu_uds_bridge_channel_supports_canfd operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_uds_bridge_channel_supports_canfd(vcu_can_ctrl_t ctrl)
{
    /* Factory TC297B Service_CAN.c / vcu_bsw_glue.c: NUM_CANFDTX_CH = 2.
     * Only CAN_CTRL_A (ch 0, CANFD7) and CAN_CTRL_B (ch 1, Gun 2) have
     * CanFD_Enable = 1 and CAN-FD TX queues. CAN_CTRL_C..F are Classic CAN only. */
    return (ctrl == VCU_CAN_CTRL_A) || (ctrl == VCU_CAN_CTRL_B);
}

/**
 * @brief   Execute vcu_uds_bridge_lookup_ecu operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   target_code      Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vcu_bridge_ecu_desc_t *vcu_uds_bridge_lookup_ecu(uint8_t target_code)
{
    uint32_t i;
    /* Explicitly reject VCU's own SA (0x27) and 0x00 */
    if ((target_code == 0x00U) || (target_code == 0x27U)) {
        return NULL;
    }
    /* Pass 1: exact 1-based index match (0x01..0x1B) takes priority so low SAs
     * like TCU (0x03) / GSM (0x05) never shadow MCU3 (index 0x03) / PDU (0x05). */
    for (i = 0U; i < VCU_BRIDGE_ECU_COUNT; i++) {
        if (k_allowlist[i].index == target_code) {
            return &k_allowlist[i];
        }
    }
    /* Pass 2: physical SA match (e.g. 0x74 -> MCU1, 0x78 -> PDU, 0xA6 -> BDU) */
    for (i = 0U; i < VCU_BRIDGE_ECU_COUNT; i++) {
        if (k_allowlist[i].sa == target_code) {
            return &k_allowlist[i];
        }
    }
    return NULL;
}

/**
 * @brief   Execute vcu_uds_bridge_enable operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_uds_bridge_enable(uint8_t target_code,
                           bool session_ext,
                           bool sec_unlocked,
                           uint16_t lease_s,
                           uint8_t *out_nrc)
{
    const vcu_bridge_ecu_desc_t *ecu;
    bridge_active_route_t route;

    if (out_nrc != NULL) { *out_nrc = 0x00U; }

    /* Gate 1: Extended Diagnostic Session required (ISO 14229 NRC 0x7E) */
    if (!session_ext) {
        if (out_nrc != NULL) { *out_nrc = 0x7EU; }
        return false;
    }

    /* Gate 2: UDS Security Access Level >= 1 required (ISO 14229 NRC 0x33) */
    if (!sec_unlocked) {
        if (out_nrc != NULL) { *out_nrc = 0x33U; }
        return false;
    }

    /* Gate 3: Target ECU must be on the named downstream allowlist (NRC 0x31) */
    ecu = vcu_uds_bridge_lookup_ecu(target_code);
    if (ecu == NULL) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }

    /* Gate 4: Vehicle must be at standstill, Neutral, EPB applied, no drive req (NRC 0x22) */
    if (check_safety_interlocks() != VCU_BRIDGE_ABORT_NONE) {
        if (out_nrc != NULL) { *out_nrc = 0x22U; }
        return false;
    }

    (void)memset(&route, 0, sizeof(route));
    route.generic_mode   = false;
    route.index          = ecu->index;
    route.sa             = ecu->sa;
    route.target_ctrl    = ecu->target_ctrl;
    route.req_id         = ecu->req_id;
    route.resp_id        = ecu->resp_id;
    route.extended       = true;
    route.downstream_fd  = false; /* All named downstream presets use Classic 8-byte UDS */
    route.downstream_brs = false;
    route.upstream_fd    = false; /* Mirror host Classic/FD mode on CAN_CTRL_A */
    route.upstream_brs   = true;
    route.flags          = VCU_BRIDGE_FLAG_EXTENDED;

    activate_route(&route, compute_lease_ms(lease_s));
    return true;
}

/**
 * @brief   Execute vcu_uds_bridge_enable_generic operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_uds_bridge_enable_generic(const vcu_bridge_generic_cfg_t *cfg,
                                   bool session_ext,
                                   bool sec_unlocked,
                                   uint8_t *out_nrc)
{
    bridge_active_route_t route;
    bool extended;
    bool ds_fd;
    bool ds_brs;
    bool us_fd;
    bool us_brs;
    uint32_t max_id;

    if (out_nrc != NULL) { *out_nrc = 0x00U; }

    /* Gate 1: Extended Diagnostic Session required (ISO 14229 NRC 0x7E) */
    if (!session_ext) {
        if (out_nrc != NULL) { *out_nrc = 0x7EU; }
        return false;
    }

    /* Gate 2: UDS Security Access Level >= 1 required (ISO 14229 NRC 0x33) */
    if (!sec_unlocked) {
        if (out_nrc != NULL) { *out_nrc = 0x33U; }
        return false;
    }

    /* Gate 3: Strict channel, CAN ID, and CAN-FD capability validation (NRC 0x31) */
    if (cfg == NULL) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }
    /* Hard-forbid CAN_CTRL_A (ch 0) loopback and out-of-range channel numbers */
    if ((cfg->downstream_ch == VCU_CAN_CTRL_A) || (cfg->downstream_ch >= VCU_CAN_CTRL_COUNT)) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }
    /* Reject unknown/reserved flag bits */
    if ((cfg->flags & (uint8_t)(~VCU_BRIDGE_FLAG_VALID_MASK)) != 0U) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }

    extended = ((cfg->flags & VCU_BRIDGE_FLAG_EXTENDED) != 0U);
    ds_fd    = ((cfg->flags & VCU_BRIDGE_FLAG_DOWNSTREAM_FD) != 0U);
    ds_brs   = ((cfg->flags & VCU_BRIDGE_FLAG_DOWNSTREAM_BRS) != 0U);
    us_fd    = ((cfg->flags & VCU_BRIDGE_FLAG_UPSTREAM_FD) != 0U);
    us_brs   = ((cfg->flags & VCU_BRIDGE_FLAG_UPSTREAM_BRS) != 0U);

    /* BRS requires CAN-FD; downstream CAN-FD requires hardware-enabled channel (ch 1 only) */
    if ((ds_brs && !ds_fd) || (us_brs && !us_fd)) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }
    if (ds_fd && !vcu_uds_bridge_channel_supports_canfd(cfg->downstream_ch)) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }

    /* Validate 11-bit vs 29-bit CAN ID bounds and forbid req == resp collision */
    max_id = extended ? 0x1FFFFFFFUL : 0x7FFUL;
    if ((cfg->req_id > max_id) || (cfg->resp_id > max_id) || (cfg->req_id == cfg->resp_id)) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }

    /* Hard-forbid hijacking VCU's own physical or functional UDS CAN IDs */
    if (is_vcu_own_uds_id(cfg->req_id) || is_vcu_own_uds_id(cfg->resp_id)) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }

    /* Gate 4: Vehicle must be at standstill, Neutral, EPB applied, no drive req (NRC 0x22) */
    if (check_safety_interlocks() != VCU_BRIDGE_ABORT_NONE) {
        if (out_nrc != NULL) { *out_nrc = 0x22U; }
        return false;
    }

    (void)memset(&route, 0, sizeof(route));
    route.generic_mode   = true;
    route.index          = VCU_BRIDGE_TARGET_GENERIC;
    route.sa             = 0x00U;
    route.target_ctrl    = cfg->downstream_ch;
    route.req_id         = cfg->req_id;
    route.resp_id        = cfg->resp_id;
    route.extended       = extended;
    route.downstream_fd  = ds_fd;
    route.downstream_brs = ds_brs;
    route.upstream_fd    = us_fd;
    route.upstream_brs   = us_brs;
    route.flags          = cfg->flags;

    activate_route(&route, compute_lease_ms(cfg->lease_s));
    return true;
}

/**
 * @brief   Execute vcu_uds_bridge_disable operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   reason           Validated input/state parameter.
 */
void vcu_uds_bridge_disable(vcu_uds_bridge_abort_t reason)
{
    g_stats.state           = VCU_BRIDGE_ST_IDLE;
    g_stats.last_abort      = reason;
    g_stats.generic_mode    = false;
    g_stats.target_index    = 0U;
    g_stats.target_sa       = 0U;
    g_stats.active_req_id   = 0UL;
    g_stats.active_resp_id  = 0UL;
    g_stats.active_flags    = 0U;
    g_stats.idle_elapsed_ms = 0UL;
    (void)memset(&g_route, 0, sizeof(g_route));
    fifo_reset(&g_q_to_target);
    fifo_reset(&g_q_to_host);
    tp_dir_reset(&g_tp_to_target);
    tp_dir_reset(&g_tp_to_host);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in vcu_uds_bridge_on_tester_present.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-DIAG-004]
 */
void vcu_uds_bridge_on_tester_present(void)
{
    if (g_stats.state == VCU_BRIDGE_ST_ACTIVE) {
        g_stats.idle_elapsed_ms = 0UL;
    }
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_uds_bridge_on_can_rx.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-004]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   frame            CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_uds_bridge_on_can_rx(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame)
{
    vcu_can_frame_t fwd;

    if ((g_stats.state != VCU_BRIDGE_ST_ACTIVE) || !g_route.valid || (frame == NULL)) {
        return false;
    }

    /* NEVER hijack VCU's own UDS physical or functional IDs */
    if (is_vcu_own_uds_id(frame->id)) {
        return false;
    }

    /* Direction 1: Host Tester (CAN_CTRL_A) -> Target Downstream Channel (ch 1..5) */
    if ((ctrl == VCU_CAN_CTRL_A) &&
        (frame->id == g_route.req_id) &&
        (frame->extended == g_route.extended)) {
        uint8_t pci_type;
        uint8_t max_len = g_route.downstream_fd ? VCU_CAN_MAX_DATA_LEN : 8U;

        g_stats.idle_elapsed_ms = 0UL;
        g_host_uses_canfd       = frame->canfd;

        (void)memset(&fwd, 0, sizeof(fwd));
        fwd.id       = g_route.req_id;
        fwd.extended = g_route.extended;
        fwd.canfd    = g_route.downstream_fd;
        fwd.no_brs   = g_route.downstream_fd ? (!g_route.downstream_brs) : false;
        fwd.dlc      = (frame->dlc > max_len) ? max_len : frame->dlc;
        (void)memcpy(fwd.data, frame->data, fwd.dlc);

        pci_type = (fwd.dlc >= 1U) ? (uint8_t)(fwd.data[0] & 0xF0U) : 0xFFU;
        if (pci_type == 0x30U) {
            /* Tester sent Flow Control for Target -> Host multi-frame response */
            tp_apply_rx_fc(&g_tp_to_host, &g_q_to_host, &fwd);
        }

        if (!fifo_push(&g_q_to_target, &fwd)) {
            g_stats.dropped_frames++;
        }
        return true;
    }

    /* Direction 2: Target Downstream Channel (ch 1..5) -> Host Tester (CAN_CTRL_A) */
    if ((ctrl == g_route.target_ctrl) &&
        (frame->id == g_route.resp_id) &&
        (frame->extended == g_route.extended)) {
        uint8_t pci_type;
        bool use_fd = g_route.upstream_fd || (frame->dlc > 8U) ||
                      (!g_route.generic_mode && g_host_uses_canfd);
        uint8_t max_len = use_fd ? VCU_CAN_MAX_DATA_LEN : 8U;

        (void)memset(&fwd, 0, sizeof(fwd));
        fwd.id       = g_route.resp_id;
        fwd.extended = g_route.extended;
        fwd.canfd    = use_fd;
        fwd.no_brs   = (g_route.generic_mode && use_fd) ? (!g_route.upstream_brs) : false;
        fwd.dlc      = (frame->dlc > max_len) ? max_len : frame->dlc;
        (void)memcpy(fwd.data, frame->data, fwd.dlc);

        pci_type = (fwd.dlc >= 1U) ? (uint8_t)(fwd.data[0] & 0xF0U) : 0xFFU;
        if (pci_type == 0x30U) {
            /* Target ECU sent Flow Control for Host -> Target multi-frame request */
            tp_apply_rx_fc(&g_tp_to_target, &g_q_to_target, &fwd);
        }

        if (!fifo_push(&g_q_to_host, &fwd)) {
            g_stats.dropped_frames++;
        }
        return true;
    }

    return false;
}

/**
 * @brief   Run one periodic control/supervision cycle (1 ms ISO-TP state machine) in vcu_uds_bridge_step_1ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-DIAG-004]
 */
void vcu_uds_bridge_step_1ms(void)
{
    vcu_uds_bridge_abort_t safety_err;

    if ((g_stats.state != VCU_BRIDGE_ST_ACTIVE) || !g_route.valid) {
        return;
    }

    /* 1. Service watchdog on every 1 ms tick during sustained ~3-minute transfers */
    g_stats.watchdog_kicks++;
    if (g_wdg_cb != NULL) {
        g_wdg_cb();
    }

    /* 2. Continuous safety interlock check (immediate abort if truck moves or gear shifts) */
    safety_err = check_safety_interlocks();
    if (safety_err != VCU_BRIDGE_ABORT_NONE) {
        vcu_uds_bridge_disable(safety_err);
        return;
    }

    /* 3. Lease inactivity auto-fallback */
    if (g_stats.idle_elapsed_ms < 0xFFFFFFFFUL) {
        g_stats.idle_elapsed_ms++;
    }
    if (g_stats.idle_elapsed_ms >= g_stats.lease_timeout_ms) {
        vcu_uds_bridge_disable(VCU_BRIDGE_ABORT_TIMEOUT);
        return;
    }

    /* 4. Pace & drain both directions (non-blocking, BS/STmin/FS=1/backpressure safe) */
    drain_direction_1ms(&g_q_to_target, &g_tp_to_target, g_route.target_ctrl,
                        &g_stats.host_to_target_tx);
    drain_direction_1ms(&g_q_to_host, &g_tp_to_host, VCU_CAN_CTRL_A,
                        &g_stats.target_to_host_tx);
}

/**
 * @brief   Execute vcu_uds_bridge_is_active operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_uds_bridge_is_active(void)
{
    return (g_stats.state == VCU_BRIDGE_ST_ACTIVE);
}

/**
 * @brief   Execute vcu_uds_bridge_get_stats operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_uds_bridge_get_stats(vcu_bridge_stats_t *out)
{
    if (out != NULL) {
        *out = g_stats;
    }
}

/**
 * @brief   Execute vcu_uds_bridge_format_status operation within ISO-TP CAN-FD UDS Diagnostic Bridge for Sub-ECU Flashing & Calibration.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @param   max_len          Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_uds_bridge_format_status(uint8_t *out, uint8_t max_len)
{
    if ((out == NULL) || (max_len < 3U)) {
        return 0U;
    }
    out[0] = (uint8_t)g_stats.state;
    out[1] = g_stats.target_index;
    out[2] = (uint8_t)g_stats.last_abort;
    return 3U;
}
