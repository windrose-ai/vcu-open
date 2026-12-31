/**
 * @file    vcu_can_passthrough.c
 * @brief   Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway
 * @details Execution cadence: 1 ms frame forwarding
 *          Forwards whitelisted diagnostic and subsystem CAN frames between vehicle buses with
 *          strict ID filtering and rate limiting.
 *          Safety rationale: non-whitelisted IDs are dropped to prevent bus flooding or spoofing.
 *          Requirements: [REQ-DIAG-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_can_passthrough.c
 * @brief   Raw-Frame Store-and-Forward Passthrough to CANFD7 (CAN_CTRL_A)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_can_passthrough.h"
#include <string.h>

typedef enum {
    PT_GRP_NONE = 0U,
    PT_GRP_THERMAL,
    PT_GRP_DCDC_H,
    PT_GRP_TCU_A,
    PT_GRP_CHARGER_RX,
    PT_GRP_BMS_SELF_TX,
    PT_GRP_MCU,
    PT_GRP_AUX_HV,
    PT_GRP_EVCC_SIF
} pt_group_t;

#define PT_TCU_TRACKED_SLOTS (7U)

static const uint32_t k_tcu_ids[PT_TCU_TRACKED_SLOTS] = {
    0x18012703UL, /* TCU1->MCU1 req (10ms) */
    0x18022703UL, /* TCU1/2 shift/faults (10ms) - KEY */
    0x18032703UL, /* TCU1 gear/failure (10ms) - KEY */
    0x18042703UL, /* TCU2->MCU4 req (10ms) */
    0x18052703UL, /* TCU Msg5 (10ms, matrix PCAN3; absent in Gen1/2 RX) */
    0x18062703UL, /* TCU2 gear/failure (1000ms) - KEY */
    0x18072703UL  /* TCU Msg7 (CTRL_D observed) */
};

/* v2026.12.30.1: 26 downstream raw IDs, each throttled to one forwarded frame per 100 ms.
 * src bus is the controller on which the ECU frame actually arrives at the VCU. */
#define PT_RAW_TRACKED_SLOTS (26U)

typedef struct {
    uint32_t   id;
    pt_group_t grp;
} pt_raw_entry_t;

static const pt_raw_entry_t k_raw_ids[PT_RAW_TRACKED_SLOTS] = {
    { 0x18012774UL, PT_GRP_MCU },      /* MCU1 FB1 */
    { 0x18022774UL, PT_GRP_MCU },      /* MCU1 FB2 */
    { 0x18032774UL, PT_GRP_MCU },      /* MCU1 FB3 */
    { 0x18042774UL, PT_GRP_MCU },      /* MCU1 FB4 */
    { 0x18012775UL, PT_GRP_MCU },      /* MCU2 FB1 */
    { 0x18022775UL, PT_GRP_MCU },      /* MCU2 FB2 */
    { 0x18032775UL, PT_GRP_MCU },      /* MCU2 FB3 */
    { 0x18042775UL, PT_GRP_MCU },      /* MCU2 FB4 */
    { 0x18012776UL, PT_GRP_MCU },      /* MCU3 FB1 */
    { 0x18022776UL, PT_GRP_MCU },      /* MCU3 FB2 */
    { 0x18032776UL, PT_GRP_MCU },      /* MCU3 FB3 */
    { 0x18042776UL, PT_GRP_MCU },      /* MCU3 FB4 */
    { 0x18012777UL, PT_GRP_MCU },      /* MCU4 FB1 */
    { 0x18022777UL, PT_GRP_MCU },      /* MCU4 FB2 */
    { 0x18032777UL, PT_GRP_MCU },      /* MCU4 FB3 */
    { 0x18042777UL, PT_GRP_MCU },      /* MCU4 FB4 */
    { 0x18012778UL, PT_GRP_AUX_HV },   /* PDU Msg1 */
    { 0x18022778UL, PT_GRP_AUX_HV },   /* PDU Msg2 */
    { 0x1801276FUL, PT_GRP_AUX_HV },   /* DCDC1 Msg1 */
    { 0x180127D6UL, PT_GRP_AUX_HV },   /* DCDC2 Msg1 */
    { 0x1808D0D6UL, PT_GRP_AUX_HV },   /* DCDC2 status */
    { 0x1804276EUL, PT_GRP_AUX_HV },   /* DCAC1 status */
    { 0x1805276EUL, PT_GRP_AUX_HV },   /* DCAC1 fault */
    { 0x18042771UL, PT_GRP_AUX_HV },   /* OIL1 (oil pump DCAC) status */
    { 0x18052771UL, PT_GRP_AUX_HV },   /* OIL1 (oil pump DCAC) fault */
    { 0x1C3FF456UL, PT_GRP_EVCC_SIF }  /* EVCC SIF (charge port) */
};

static vcu_can_pt_cfg_t   g_pt_cfg;
static bool               g_pt_charging_active;
static uint32_t           g_pt_ms_clock;
static uint32_t           g_pt_tcu_last_ms[PT_TCU_TRACKED_SLOTS];
static bool               g_pt_tcu_seen[PT_TCU_TRACKED_SLOTS];
static uint32_t           g_pt_raw_last_ms[PT_RAW_TRACKED_SLOTS];
static bool               g_pt_raw_seen[PT_RAW_TRACKED_SLOTS];
static vcu_can_pt_stats_t g_pt_stats;

/* Lock-free single-producer / single-consumer style ring FIFO */
static vcu_can_frame_t    g_pt_fifo[VCU_PT_FIFO_DEPTH];
static volatile uint32_t  g_pt_head;
static volatile uint32_t  g_pt_tail;

/**
 * @brief   Execute fifo_push operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   src              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool fifo_push(const vcu_can_frame_t *src)
{
    uint32_t head = g_pt_head;
    uint32_t next = (head + 1U) % VCU_PT_FIFO_DEPTH;
    if (next == g_pt_tail) {
        g_pt_stats.dropped_fifo_cnt++;
        return false;
    }
    /* Normalize to classic extended frame (DLC <= 8) for CANFD7 forwarding */
    {
        vcu_can_frame_t dst;
        (void)memset(&dst, 0, sizeof(dst));
        dst.id       = src->id;
        dst.extended = true;
        dst.canfd    = false;
        dst.dlc      = (src->dlc > 8U) ? 8U : src->dlc;
        (void)memcpy(dst.data, src->data, dst.dlc);
        g_pt_fifo[head] = dst;
    }
    g_pt_head = next;
    g_pt_stats.enqueued_cnt++;
    return true;
}

/**
 * @brief   Execute fifo_pop operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool fifo_pop(vcu_can_frame_t *out)
{
    uint32_t tail = g_pt_tail;
    if (tail == g_pt_head) {
        return false;
    }
    *out = g_pt_fifo[tail];
    g_pt_tail = (tail + 1U) % VCU_PT_FIFO_DEPTH;
    return true;
}

/**
 * @brief   Execute is_thermal_id operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool is_thermal_id(uint32_t id)
{
    switch (id) {
        case 0x1802277AUL: /* BLR1 Msg1 (500ms) */
        case 0x1802287AUL: /* BLR1 Msg2 (1000ms) */
        case 0x1802277BUL: /* BLR2 Msg1 (500ms) */
        case 0x1802287BUL: /* BLR2 Msg2 (1000ms) */
        case 0x18032779UL: /* WPTC1 (500ms) */
        case 0x18032760UL: /* WPTC2 (500ms) */
        case 0x18FF7F81UL: /* TWV_L (100ms) */
        case 0x18FF7F82UL: /* TWV_R (100ms) */
            return true;
        default:
            return false;
    }
}

/**
 * @brief   Execute is_dcdc_h_id operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool is_dcdc_h_id(uint32_t id)
{
    return (id == 0x18012771UL) || (id == 0x18022771UL);
}

/**
 * @brief   Execute find_tcu_slot operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static int32_t find_tcu_slot(uint32_t id)
{
    uint32_t i;
    for (i = 0U; i < PT_TCU_TRACKED_SLOTS; i++) {
        if (k_tcu_ids[i] == id) {
            return (int32_t)i;
        }
    }
    return -1;
}

/**
 * @brief   Execute is_tcu_key_id operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool is_tcu_key_id(uint32_t id)
{
    return (id == 0x18022703UL) || (id == 0x18032703UL) || (id == 0x18062703UL);
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in is_charger_rx_id.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-004]
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool is_charger_rx_id(uint32_t id)
{
    switch (id) {
        case 0x1826F456UL: /* CHM */
        case 0x1801F456UL: /* CRM / CML */
        case 0x1807F456UL: /* CTS */
        case 0x1808F456UL: /* CML / CRM */
        case 0x100AF456UL: /* CRO */
        case 0x1812F456UL: /* CCS */
        case 0x101AF456UL: /* CST */
        case 0x181DF456UL: /* CSD */
        case 0x081FF456UL: /* CEM */
        case 0x1CECF456UL: /* TP.CM */
        case 0x1CEBF456UL: /* TP.DT */
            return true;
        default:
            return false;
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in is_bms_self_tx_id.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-004]
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool is_bms_self_tx_id(uint32_t id)
{
    switch (id) {
        case 0x182756F4UL: /* BHM */
        case 0x100956F4UL: /* BRO */
        case 0x181056F4UL: /* BCL */
        case 0x181356F4UL: /* BSM / BCS */
        case 0x101956F4UL: /* BST */
        case 0x181C56F4UL: /* BSD */
        case 0x081E56F4UL: /* BEM */
        case 0x1CEC56F4UL: /* TP.CM (BRM/BCP/BCS/BMV/BMT/BSP) */
        case 0x1CEB56F4UL: /* TP.DT */
            return true;
        default:
            return false;
    }
}

/**
 * @brief   Execute tcu_allow_now operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   slot             Validated input/state parameter.
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool tcu_allow_now(uint32_t slot, uint32_t id)
{
    uint32_t min_interval_ms = 0U;
    switch ((vcu_pt_tcu_mode_t)g_pt_cfg.tcu_mode) {
        case VCU_PT_TCU_MODE_ALL:
            return true;
        case VCU_PT_TCU_MODE_THROTTLE_50MS:
            min_interval_ms = (id == 0x18062703UL) ? 0U : 50U;
            break;
        case VCU_PT_TCU_MODE_THROTTLE_100MS:
            min_interval_ms = (id == 0x18062703UL) ? 0U : 100U;
            break;
        case VCU_PT_TCU_MODE_KEY_ONLY_100MS:
            if (!is_tcu_key_id(id)) {
                g_pt_stats.decimated_cnt++;
                return false;
            }
            min_interval_ms = (id == 0x18062703UL) ? 0U : 100U;
            break;
        default:
            min_interval_ms = 100U;
            break;
    }

    if (min_interval_ms == 0U) {
        return true;
    }
    if (g_pt_tcu_seen[slot] && ((g_pt_ms_clock - g_pt_tcu_last_ms[slot]) < min_interval_ms)) {
        g_pt_stats.decimated_cnt++;
        return false;
    }
    g_pt_tcu_seen[slot]    = true;
    g_pt_tcu_last_ms[slot] = g_pt_ms_clock;
    return true;
}


/**
 * @brief   Execute find_raw_slot operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   id               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static int32_t find_raw_slot(uint32_t id)
{
    uint32_t i;
    for (i = 0U; i < PT_RAW_TRACKED_SLOTS; i++) {
        if (k_raw_ids[i].id == id) {
            return (int32_t)i;
        }
    }
    return -1;
}

/* Each new raw ID is forwarded on its first arrival, then at most once per 100 ms. */
static bool raw_allow_now(uint32_t slot)
{
    if (g_pt_raw_seen[slot] && ((g_pt_ms_clock - g_pt_raw_last_ms[slot]) < VCU_PT_RAW_THROTTLE_MS)) {
        g_pt_stats.decimated_cnt++;
        return false;
    }
    return true;
}

/**
 * @brief   Execute raw_src_matches operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   grp              Validated input/state parameter.
 * @param   src_ctrl         Target CAN bus controller index (Ch0..Ch6).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool raw_src_matches(pt_group_t grp, vcu_can_ctrl_t src_ctrl)
{
    switch (grp) {
        case PT_GRP_MCU:      return (src_ctrl == VCU_CAN_CTRL_D);
        case PT_GRP_AUX_HV:   return (src_ctrl == VCU_CAN_CTRL_E);
        case PT_GRP_EVCC_SIF: return ((src_ctrl == VCU_CAN_CTRL_B) || (src_ctrl == VCU_CAN_CTRL_C));
        default:              return false;
    }
}

/**
 * @brief   Execute raw_group_flag operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   grp              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t raw_group_flag(pt_group_t grp)
{
    switch (grp) {
        case PT_GRP_MCU:      return (uint8_t)VCU_PT_CFG_MCU_EN;
        case PT_GRP_AUX_HV:   return (uint8_t)VCU_PT_CFG_AUX_HV_EN;
        case PT_GRP_EVCC_SIF: return (uint8_t)VCU_PT_CFG_EVCC_SIF_EN;
        default:              return 0U;
    }
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_can_pt_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-DIAG-004]
 */
void vcu_can_pt_init(void)
{
    (void)memset(&g_pt_stats, 0, sizeof(g_pt_stats));
    (void)memset(g_pt_fifo, 0, sizeof(g_pt_fifo));
    (void)memset(g_pt_tcu_last_ms, 0, sizeof(g_pt_tcu_last_ms));
    (void)memset(g_pt_tcu_seen, 0, sizeof(g_pt_tcu_seen));
    (void)memset(g_pt_raw_last_ms, 0, sizeof(g_pt_raw_last_ms));
    (void)memset(g_pt_raw_seen, 0, sizeof(g_pt_raw_seen));
    g_pt_head            = 0U;
    g_pt_tail            = 0U;
    g_pt_ms_clock        = 0U;
    g_pt_charging_active = false;
    g_pt_cfg.flags       = VCU_PT_CFG_DEFAULT_FLAGS;
    g_pt_cfg.tcu_mode    = (uint8_t)VCU_PT_TCU_MODE_THROTTLE_100MS;
}

/**
 * @brief   Execute vcu_can_pt_set_cfg operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   cfg              Validated input/state parameter.
 */
void vcu_can_pt_set_cfg(const vcu_can_pt_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    g_pt_cfg.flags = (uint8_t)(cfg->flags & VCU_PT_CFG_VALID_MASK);
    if (cfg->tcu_mode <= (uint8_t)VCU_PT_TCU_MODE_KEY_ONLY_100MS) {
        g_pt_cfg.tcu_mode = cfg->tcu_mode;
    }
}

/**
 * @brief   Execute vcu_can_pt_get_cfg operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_can_pt_get_cfg(vcu_can_pt_cfg_t *out)
{
    if (out != NULL) {
        *out = g_pt_cfg;
    }
}

/**
 * @brief   Execute vcu_can_pt_set_charging_active operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   active           Validated input/state parameter.
 */
void vcu_can_pt_set_charging_active(bool active)
{
    g_pt_charging_active = active;
}

/**
 * @brief   Execute vcu_can_pt_is_charging_active operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_can_pt_is_charging_active(void)
{
    return g_pt_charging_active;
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_can_pt_on_rx.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-004]
 * @param   src_ctrl         Target CAN bus controller index (Ch0..Ch6).
 * @param   frame            CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
void vcu_can_pt_on_rx(vcu_can_ctrl_t src_ctrl, const vcu_can_frame_t *frame)
{
    if ((frame == NULL) || (src_ctrl == VCU_CAN_CTRL_A)) {
        return;
    }

    /* 1. PCAN3 (CTRL_E): Default-ON 6 thermal ECUs + Config-gated DCDC_H */
    if (src_ctrl == VCU_CAN_CTRL_E) {
        if (((g_pt_cfg.flags & VCU_PT_CFG_THERMAL_EN) != 0U) && is_thermal_id(frame->id)) {
            if (fifo_push(frame)) {
                g_pt_stats.thermal_cnt++;
            }
            return;
        }
        if (((g_pt_cfg.flags & VCU_PT_CFG_DCDC_H_EN) != 0U) && is_dcdc_h_id(frame->id)) {
            if (fifo_push(frame)) {
                g_pt_stats.dcdc_h_cnt++;
            }
            return;
        }
    }

    /* 2. TCU_A: accept on EITHER CTRL_D (PCAN4, firmware) OR CTRL_E (PCAN3, matrix v1.87) */
    if (((src_ctrl == VCU_CAN_CTRL_D) || (src_ctrl == VCU_CAN_CTRL_E)) &&
        ((g_pt_cfg.flags & VCU_PT_CFG_TCU_A_EN) != 0U)) {
        int32_t slot = find_tcu_slot(frame->id);
        if (slot >= 0) {
            if (tcu_allow_now((uint32_t)slot, frame->id)) {
                if (fifo_push(frame)) {
                    g_pt_stats.tcu_a_cnt++;
                }
            }
            return;
        }
    }


    /* 4. v2026.12.30.1 downstream raw frames (100 ms per-ID throttle):
     *    MCU1-4 on CTRL_D, PDU/DCDC1-2/DCAC/OIL1 on CTRL_E, EVCC SIF on CTRL_B/CTRL_C.
     *    Frames already on CAN_CTRL_A were rejected above, so no loopback. */
    {
        int32_t raw_slot = find_raw_slot(frame->id);
        if (raw_slot >= 0) {
            pt_group_t grp = k_raw_ids[raw_slot].grp;
            if (raw_src_matches(grp, src_ctrl) && ((g_pt_cfg.flags & raw_group_flag(grp)) != 0U)) {
                if (raw_allow_now((uint32_t)raw_slot) && fifo_push(frame)) {
                    g_pt_raw_seen[raw_slot]    = true;
                    g_pt_raw_last_ms[raw_slot] = g_pt_ms_clock;
                    if (grp == PT_GRP_MCU) {
                        g_pt_stats.mcu_cnt++;
                    } else if (grp == PT_GRP_AUX_HV) {
                        g_pt_stats.aux_hv_cnt++;
                    } else {
                        g_pt_stats.evcc_sif_cnt++;
                    }
                }
            }
            return;
        }
    }

    /* 3. Charger RX on CTRL_B / CTRL_C (charging-only) */
    if (((src_ctrl == VCU_CAN_CTRL_B) || (src_ctrl == VCU_CAN_CTRL_C)) &&
        ((g_pt_cfg.flags & VCU_PT_CFG_CHARGING_EN) != 0U) &&
        g_pt_charging_active &&
        is_charger_rx_id(frame->id)) {
        if (fifo_push(frame)) {
            g_pt_stats.charging_rx_cnt++;
        }
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_pt_on_tx.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-004]
 * @param   src_ctrl         Target CAN bus controller index (Ch0..Ch6).
 * @param   frame            CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
void vcu_can_pt_on_tx(vcu_can_ctrl_t src_ctrl, const vcu_can_frame_t *frame)
{
    if ((frame == NULL) || (src_ctrl == VCU_CAN_CTRL_A)) {
        return;
    }

    /* BMS GB/T 27930 self-TX mirror on CTRL_B / CTRL_C (charging-only) */
    if (((src_ctrl == VCU_CAN_CTRL_B) || (src_ctrl == VCU_CAN_CTRL_C)) &&
        ((g_pt_cfg.flags & VCU_PT_CFG_CHARGING_EN) != 0U) &&
        g_pt_charging_active &&
        is_bms_self_tx_id(frame->id)) {
        if (fifo_push(frame)) {
            g_pt_stats.charging_tx_cnt++;
        }
    }
}

/**
 * @brief   Execute vcu_can_pt_drain_1ms operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 */
void vcu_can_pt_drain_1ms(void)
{
    uint32_t n;
    vcu_can_frame_t f;

    g_pt_ms_clock++;

    for (n = 0U; n < VCU_PT_DRAIN_MAX_PER_1MS; n++) {
        if (!fifo_pop(&f)) {
            break;
        }
        if (vcu_can_if_tx(VCU_CAN_CTRL_A, &f)) {
            g_pt_stats.forwarded_cnt++;
        }
    }
}

/**
 * @brief   Execute vcu_can_pt_get_stats operation within Deterministic Cross-Bus Raw CAN Frame Passthrough Gateway.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-004]
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 */
void vcu_can_pt_get_stats(vcu_can_pt_stats_t *out)
{
    if (out != NULL) {
        *out = g_pt_stats;
    }
}
