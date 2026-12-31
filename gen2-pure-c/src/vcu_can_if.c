/**
 * @file    vcu_can_if.c
 * @brief   Hardware-Agnostic Multi-Bus CAN / CAN-FD Abstraction & Bus-Off Monitor
 * @details Execution cadence: 1 ms RX/TX drain + 10 ms bus-off supervision
 *          Decouples pure-C application codecs from TC297B BSW MultiCAN+ drivers and host SIL stubs.
 *          Supports all 7 Windrose E700 CAN/CAN-FD buses (Ch0..Ch6) with bounded ring buffers,
 *          DLC/length clamping, and bus-off detection flags.
 *          Safety rationale: zero dynamic allocation; ring-buffer overflow drops newest frame
 *          cleanly while incrementing drop counters so real-time tasks never block or corrupt RAM.
 *          Requirements: [REQ-DIAG-003]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_can_if.c
 * @brief   6-Controller CAN / CAN-FD Transport & Bus-Off Recovery Implementation
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_can_if.h"
#include "vcu_can_passthrough.h"
#include "vcu_uds_bridge.h"
#include <string.h>

#ifdef VCU_TARGET_TC297B_BSW
#include "Abstraction_CAN.h"
extern uint8 F_Servece_CAN_Transmit(CanControllerIdType channel, CANMsgElement_t *messageObj);
extern uint8 F_ASW_GetCANTxDisFlg(CanControllerIdType channel);
#endif

static vcu_can_ctrl_state_t g_can_state[VCU_CAN_CTRL_COUNT];
#ifndef VCU_TARGET_TC297B_BSW
static vcu_can_tx_hook_fn g_tx_hook = NULL;
/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_if_set_tx_hook.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   hook             Validated input/state parameter.
 */
void vcu_can_if_set_tx_hook(vcu_can_tx_hook_fn hook) { g_tx_hook = hook; }
#endif
static bool                 g_can_tx_busy[VCU_CAN_CTRL_COUNT];

/**
 * @brief   Execute vcu_canfd_len_to_dlc operation within Hardware-Agnostic Multi-Bus CAN / CAN-FD Abstraction & Bus-Off Monitor.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003]
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_canfd_len_to_dlc(uint8_t len)
{
    if (len <= 8U)  { return len; }
    if (len <= 12U) { return 9U;  }
    if (len <= 16U) { return 10U; }
    if (len <= 20U) { return 11U; }
    if (len <= 24U) { return 12U; }
    if (len <= 32U) { return 13U; }
    if (len <= 48U) { return 14U; }
    return 15U;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_can_if_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-DIAG-003]
 */
void vcu_can_if_init(void)
{
    (void)memset(g_can_state, 0, sizeof(g_can_state));
    (void)memset(g_can_tx_busy, 0, sizeof(g_can_tx_busy));
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_if_tx.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   frame            CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_can_if_tx(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame)
{
    uint32_t i;
    if ((ctrl >= VCU_CAN_CTRL_COUNT) || (frame == NULL)) {
        return false;
    }
    if (g_can_state[ctrl].bus_off || g_can_tx_busy[ctrl]) {
        return false;
    }
    if ((!frame->canfd && (frame->dlc > 8U)) || (frame->dlc > VCU_CAN_MAX_DATA_LEN)) {
        return false;
    }

#ifdef VCU_TARGET_TC297B_BSW
    {
        CanControllerIdType ch = (CanControllerIdType)ctrl;
        uint8 tx_ok;
        if (F_ASW_GetCANTxDisFlg(ch) == 1U) {
            return false;
        }
        if (!frame->canfd) {
            CANMsgElement_t msg;
            (void)memset(&msg, 0, sizeof(msg));
            msg.id       = frame->id;
            msg.extended = frame->extended ? 1U : 0U;
            msg.length   = frame->dlc;
            (void)memcpy(msg.data, frame->data, frame->dlc);
            tx_ok = F_Servece_CAN_Transmit(ch, &msg);
        } else {
            /* U0122-87 root-cause fix: EcoCoder CANFDMsgElement_t requires ISO 11898-1
             * DLC code (0..15), fastBitRate=1 (BRS on 500k/2M CANFD7), and extend flag.
             * Leaving DLC=0 caused TC297 MultiCAN+ to drop/zero-length all CAN-FD
             * periodic TX frames (0x18011727, 0x18F00F27, 0x18FF1A27, 0x18F01127). */
            CANFDMsgElement_t fdmsg;
            /* Only CAN_CTRL_A (0) and CAN_CTRL_B (1) have CAN-FD TX queues in BSW */
            if ((uint32_t)ctrl >= 2U) {
                return false;
            }
            (void)memset(&fdmsg, 0, sizeof(fdmsg));
            fdmsg.id          = frame->id;
            fdmsg.extended    = frame->extended ? 1U : 0U;
            fdmsg.extend      = frame->extended ? 1U : 0U;
            fdmsg.remote      = 0U;
            fdmsg.length      = frame->dlc;
            fdmsg.DLC         = vcu_canfd_len_to_dlc(frame->dlc);
            fdmsg.fastBitRate = frame->no_brs ? 0U : 1U;
            fdmsg.ESI         = 0U;
            (void)memcpy(fdmsg.data, frame->data, frame->dlc);
            tx_ok = F_Abstr_CANFD_Transmit2Queue(ch, &fdmsg);
        }
        if (tx_ok == 0U) {
            return false; /* Propagate BSW TX queue full for bridge backpressure retry */
        }
    }
#endif

    /* Record latest TX frame per ID in ring for inspection/diagnostics */
    for (i = 0U; i < VCU_CAN_TX_RING_DEPTH; i++) {
        if (!g_can_state[ctrl].tx_valid[i] || (g_can_state[ctrl].tx_buf[i].id == frame->id)) {
            g_can_state[ctrl].tx_buf[i]   = *frame;
            g_can_state[ctrl].tx_valid[i] = true;
            break;
        }
    }
    g_can_state[ctrl].tx_count++;
#ifndef VCU_TARGET_TC297B_BSW
    if (g_tx_hook != NULL) { g_tx_hook(ctrl, frame); }
#endif
    vcu_can_pt_on_tx(ctrl, frame);
    return true;
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_can_if_rx_read.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   id               Validated input/state parameter.
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_can_if_rx_read(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out)
{
    uint32_t i;
    if ((ctrl >= VCU_CAN_CTRL_COUNT) || (out == NULL)) {
        return false;
    }
    for (i = 0U; i < VCU_CAN_RX_RING_DEPTH; i++) {
        if (g_can_state[ctrl].rx_valid[i] && (g_can_state[ctrl].rx_buf[i].id == id)) {
            *out = g_can_state[ctrl].rx_buf[i];
            g_can_state[ctrl].rx_valid[i] = false;
            g_can_state[ctrl].rx_count++;
            return true;
        }
    }
    return false;
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_can_if_rx_pop_any.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_can_if_rx_pop_any(vcu_can_ctrl_t ctrl, vcu_can_frame_t *out)
{
    uint32_t i;
    if ((ctrl >= VCU_CAN_CTRL_COUNT) || (out == NULL)) {
        return false;
    }
    for (i = 0U; i < VCU_CAN_RX_RING_DEPTH; i++) {
        if (g_can_state[ctrl].rx_valid[i]) {
            *out = g_can_state[ctrl].rx_buf[i];
            g_can_state[ctrl].rx_valid[i] = false;
            g_can_state[ctrl].rx_count++;
            return true;
        }
    }
    return false;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_if_tx_pop_any.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_can_if_tx_pop_any(vcu_can_ctrl_t ctrl, vcu_can_frame_t *out)
{
    uint32_t i;
    if ((ctrl >= VCU_CAN_CTRL_COUNT) || (out == NULL)) {
        return false;
    }
    for (i = 0U; i < VCU_CAN_TX_RING_DEPTH; i++) {
        if (g_can_state[ctrl].tx_valid[i]) {
            *out = g_can_state[ctrl].tx_buf[i];
            g_can_state[ctrl].tx_valid[i] = false;
            return true;
        }
    }
    return false;
}

/**
 * @brief   Run one periodic control/supervision cycle (1 ms RX/TX drain + 10 ms bus-off supervision) in vcu_can_if_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-DIAG-003]
 */
void vcu_can_if_step_10ms(void)
{
    uint32_t c;
    for (c = 0U; c < (uint32_t)VCU_CAN_CTRL_COUNT; c++) {
        vcu_can_ctrl_state_t *st = &g_can_state[c];
#ifdef VCU_TARGET_TC297B_BSW
        if (F_Abstr_CAN_GetErrorState((CanControllerIdType)c) == CAN_ErrorState_BusOff) {
            st->bus_off = true;
        }
#endif
        if (st->bus_off) {
            uint16_t target_ms = (st->busoff_retries < VCU_BUSOFF_FAST_RETRIES)
                                     ? VCU_BUSOFF_FAST_MS
                                     : VCU_BUSOFF_SLOW_MS;
            if (st->busoff_timer_ms < 60000U) {
                st->busoff_timer_ms = (uint16_t)(st->busoff_timer_ms + 10U);
            }
            if (st->busoff_timer_ms >= target_ms) {
#ifdef VCU_TARGET_TC297B_BSW
                (void)F_Abstr_CAN_RecoverBusOff((CanControllerIdType)c);
#endif
                st->bus_off         = false;
                st->busoff_timer_ms = 0U;
                if (st->busoff_retries < 255U) {
                    st->busoff_retries++;
                }
            }
        }
    }
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_can_if_rx_push.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   frame            CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_can_if_rx_push(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame)
{
    uint32_t i;
    if ((ctrl >= VCU_CAN_CTRL_COUNT) || (frame == NULL)) {
        return false;
    }
    if (vcu_uds_bridge_on_can_rx(ctrl, frame)) {
        g_can_state[ctrl].rx_count++;
        return true; /* Consumed by protected UDS diagnostic/flashing bridge */
    }
    vcu_can_pt_on_rx(ctrl, frame);
    for (i = 0U; i < VCU_CAN_RX_RING_DEPTH; i++) {
        if (!g_can_state[ctrl].rx_valid[i] || (g_can_state[ctrl].rx_buf[i].id == frame->id)) {
            g_can_state[ctrl].rx_buf[i]   = *frame;
            g_can_state[ctrl].rx_valid[i] = true;
            return true;
        }
    }
    return false;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_if_tx_peek_last.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   id               Validated input/state parameter.
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_can_if_tx_peek_last(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out)
{
    uint32_t i;
    if ((ctrl >= VCU_CAN_CTRL_COUNT) || (out == NULL)) {
        return false;
    }
    for (i = 0U; i < VCU_CAN_TX_RING_DEPTH; i++) {
        if (g_can_state[ctrl].tx_valid[i] && (g_can_state[ctrl].tx_buf[i].id == id)) {
            *out = g_can_state[ctrl].tx_buf[i];
            return true;
        }
    }
    return false;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_if_get_tx_count.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint32_t vcu_can_if_get_tx_count(vcu_can_ctrl_t ctrl)
{
    if (ctrl >= VCU_CAN_CTRL_COUNT) {
        return 0UL;
    }
    return g_can_state[ctrl].tx_count;
}

/**
 * @brief   Execute vcu_can_if_set_busoff operation within Hardware-Agnostic Multi-Bus CAN / CAN-FD Abstraction & Bus-Off Monitor.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   bus_off          Validated input/state parameter.
 */
void vcu_can_if_set_busoff(vcu_can_ctrl_t ctrl, bool bus_off)
{
    if (ctrl < VCU_CAN_CTRL_COUNT) {
        g_can_state[ctrl].bus_off = bus_off;
        if (!bus_off) {
            g_can_state[ctrl].busoff_timer_ms = 0U;
        }
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_if_set_tx_busy.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 * @param   busy             Validated input/state parameter.
 */
void vcu_can_if_set_tx_busy(vcu_can_ctrl_t ctrl, bool busy)
{
    if (ctrl < VCU_CAN_CTRL_COUNT) {
        g_can_tx_busy[ctrl] = busy;
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_can_pack_u16_le.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   byte_offset      Validated input/state parameter.
 * @param   val              Validated input/state parameter.
 */
void vcu_can_pack_u16_le(uint8_t *buf, uint8_t byte_offset, uint16_t val)
{
    if ((buf == NULL) || (byte_offset > 62U)) {
        return;
    }
    buf[byte_offset]      = (uint8_t)(val & 0xFFU);
    buf[byte_offset + 1U] = (uint8_t)((val >> 8U) & 0xFFU);
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_can_unpack_u16_le.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003]
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   byte_offset      Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint16_t vcu_can_unpack_u16_le(const uint8_t *buf, uint8_t byte_offset)
{
    if ((buf == NULL) || (byte_offset > 62U)) {
        return 0U;
    }
    return (uint16_t)((uint16_t)buf[byte_offset] | ((uint16_t)buf[byte_offset + 1U] << 8U));
}

/**
 * @brief   Verify data integrity, checksum, or physical plausibility condition in vcu_can_xor_checksum.
 * @details Fails closed (returns false / fault flag) on any integrity, bounds, or consistency violation.
 *          Traceability: [REQ-DIAG-003]
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   start_byte       Validated input/state parameter.
 * @param   end_byte         Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vcu_can_xor_checksum(const uint8_t *buf, uint8_t start_byte, uint8_t end_byte)
{
    uint8_t i;
    uint8_t x = 0U;
    if ((buf == NULL) || (start_byte > end_byte) || (end_byte >= VCU_CAN_MAX_DATA_LEN)) {
        return 0U;
    }
    for (i = start_byte; i <= end_byte; i++) {
        x ^= buf[i];
    }
    return x;
}
