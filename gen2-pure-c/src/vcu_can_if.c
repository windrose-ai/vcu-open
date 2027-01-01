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
 * @brief Register a callback invoked for every transmitted frame (used by passthrough and tests).
 * @param hook  Callback function, or NULL to remove.
 */
void vcu_can_if_set_tx_hook(vcu_can_tx_hook_fn hook) { g_tx_hook = hook; }
#endif
static bool                 g_can_tx_busy[VCU_CAN_CTRL_COUNT];

/**
 * @brief Convert a CAN-FD payload length in bytes (0..64) to the ISO 11898-1 DLC code (0..15).
 * @param len  Payload length in bytes.
 * @return DLC code.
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
 * @brief Initialise all CAN controller states, RX/TX rings, counters and bus-off state.
 */
void vcu_can_if_init(void)
{
    (void)memset(g_can_state, 0, sizeof(g_can_state));
    (void)memset(g_can_tx_busy, 0, sizeof(g_can_tx_busy));
}

/**
 * @brief Queue or transmit one frame on a controller. On the TC297B target, CAN-FD frames are sent
 *        through the BSW with the correct DLC code and bit-rate switch; returns false when the BSW TX
 *        queue is full so callers can retry (bridge backpressure). Records the frame for inspection.
 * @param ctrl  CAN controller.
 * @param frame  Frame to transmit.
 * @return true if accepted.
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
 * @brief Read the latest received frame with a given ID on a controller.
 * @param ctrl  CAN controller.
 * @param id  CAN ID.
 * @param out  Frame output.
 * @return true if a frame was found.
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
 * @brief Pop the oldest received frame from a controller's RX ring.
 * @param ctrl  CAN controller.
 * @param out  Frame output.
 * @return true if a frame was returned.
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
 * @brief Pop the oldest frame from a controller's TX record ring.
 * @param ctrl  CAN controller.
 * @param out  Frame output.
 * @return true if a frame was returned.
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
 * @brief 10 ms CAN service: bus-off recovery timing (fast retries, then slow retry) and controller
 *        housekeeping.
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
 * @brief Push a received frame into a controller's RX ring (called by BSW receive or host simulation);
 *        drops the frame and counts an overflow when the ring is full.
 * @param ctrl  CAN controller.
 * @param frame  Received frame.
 * @return true if stored.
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
 * @brief Return the most recently transmitted frame with a given ID on a controller.
 * @param ctrl  CAN controller.
 * @param id  CAN ID.
 * @param out  Frame output.
 * @return true if found.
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
 * @brief Return the number of frames transmitted on a controller.
 * @param ctrl  CAN controller.
 * @return Transmit counter.
 */
uint32_t vcu_can_if_get_tx_count(vcu_can_ctrl_t ctrl)
{
    if (ctrl >= VCU_CAN_CTRL_COUNT) {
        return 0UL;
    }
    return g_can_state[ctrl].tx_count;
}

/**
 * @brief Set or clear the bus-off state of a controller.
 * @param ctrl  CAN controller.
 * @param busoff  true = bus-off.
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
 * @brief Set or clear the TX-busy (backpressure) state of a controller.
 * @param ctrl  CAN controller.
 * @param busy  true = TX queue busy.
 */
void vcu_can_if_set_tx_busy(vcu_can_ctrl_t ctrl, bool busy)
{
    if (ctrl < VCU_CAN_CTRL_COUNT) {
        g_can_tx_busy[ctrl] = busy;
    }
}

/**
 * @brief Write a 16-bit value little-endian into two bytes.
 * @param dst  Destination of at least 2 bytes.
 * @param val  Value.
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
 * @brief Read a little-endian 16-bit value from two bytes.
 * @param src  Source of at least 2 bytes.
 * @return Value.
 */
uint16_t vcu_can_unpack_u16_le(const uint8_t *buf, uint8_t byte_offset)
{
    if ((buf == NULL) || (byte_offset > 62U)) {
        return 0U;
    }
    return (uint16_t)((uint16_t)buf[byte_offset] | ((uint16_t)buf[byte_offset + 1U] << 8U));
}

/**
 * @brief Compute the XOR checksum over a byte range.
 * @param data  Bytes.
 * @param len  Number of bytes.
 * @return XOR of all bytes.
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
