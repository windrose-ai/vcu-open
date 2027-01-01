/**
 * @file    vcu_can_if.h
 * @brief   6-Controller CAN / CAN-FD Transport & Bus-Off Recovery Layer
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Maps directly to TC297B CAN_CTRL_A..F (Service_CAN.h / Abstraction_CAN.h) on target,
 * and deterministic RX/TX frame queues on host for end-to-end HIL testing.
 */
#ifndef VCU_CAN_IF_H
#define VCU_CAN_IF_H

#include "vcu_types.h"

typedef enum {
    VCU_CAN_CTRL_A = 0U, /* Chassis / Vehicle (EBS, EPB, CDCU, BDCU, UDS) */
    VCU_CAN_CTRL_B = 1U, /* Charge Gun 2 (Port B, Right) GB/T 27930 / EVCC */
    VCU_CAN_CTRL_C = 2U, /* Charge Gun 1 (Port A, Left)  GB/T 27930 / EVCC */
    VCU_CAN_CTRL_D = 3U, /* Powertrain (MCU1..4, TCU1..2, GSM) */
    VCU_CAN_CTRL_E = 4U, /* Aux HV / Thermal (WPTC1..2, PDU, DCDC, DCAC) */
    VCU_CAN_CTRL_F = 5U, /* Battery (BMS / CMU1..6) */
    VCU_CAN_CTRL_COUNT
} vcu_can_ctrl_t;

#define VCU_CAN_MAX_DATA_LEN     (64U) /* Maximum CAN-FD payload length in bytes */
#define VCU_CAN_RX_RING_DEPTH    (32U) /* Receive ring depth in frames, per controller */
#define VCU_CAN_TX_RING_DEPTH    (96U) /* Transmit ring depth in frames, per controller */
#define VCU_BUSOFF_FAST_RETRIES  (5U) /* Number of fast bus-off recovery attempts before switching to slow recovery */
#define VCU_BUSOFF_FAST_MS       (100U) /* Fast bus-off recovery interval in ms */
#define VCU_BUSOFF_SLOW_MS       (1000U) /* Slow bus-off recovery interval in ms */

typedef struct {
    uint32_t id;
    bool     extended;
    bool     canfd;
    bool     no_brs; /**< false (default) = CAN-FD BRS ON; true = BRS OFF */
    uint8_t  dlc;
    uint8_t  data[VCU_CAN_MAX_DATA_LEN];
} vcu_can_frame_t;

typedef struct {
    bool            bus_off;
    uint8_t         busoff_retries;
    uint16_t        busoff_timer_ms;
    uint32_t        tx_count;
    uint32_t        rx_count;
    vcu_can_frame_t rx_buf[VCU_CAN_RX_RING_DEPTH];
    bool            rx_valid[VCU_CAN_RX_RING_DEPTH];
    vcu_can_frame_t tx_buf[VCU_CAN_TX_RING_DEPTH];
    bool            tx_valid[VCU_CAN_TX_RING_DEPTH];
} vcu_can_ctrl_state_t;

/**
 * @brief Initialise all CAN controller states, RX/TX rings, counters and bus-off state.
 */
void vcu_can_if_init(void);
/**
 * @brief Queue or transmit one frame on a controller. On the TC297B target, CAN-FD frames are sent
 *        through the BSW with the correct DLC code and bit-rate switch; returns false when the BSW TX
 *        queue is full so callers can retry (bridge backpressure). Records the frame for inspection.
 * @param ctrl  CAN controller.
 * @param frame  Frame to transmit.
 * @return true if accepted.
 */
bool vcu_can_if_tx(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame);
/**
 * @brief Read the latest received frame with a given ID on a controller.
 * @param ctrl  CAN controller.
 * @param id  CAN ID.
 * @param out  Frame output.
 * @return true if a frame was found.
 */
bool vcu_can_if_rx_read(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out);
/**
 * @brief Pop the oldest received frame from a controller's RX ring.
 * @param ctrl  CAN controller.
 * @param out  Frame output.
 * @return true if a frame was returned.
 */
bool vcu_can_if_rx_pop_any(vcu_can_ctrl_t ctrl, vcu_can_frame_t *out);
/**
 * @brief 10 ms CAN service: bus-off recovery timing (fast retries, then slow retry) and controller
 *        housekeeping.
 */
void vcu_can_if_step_10ms(void);

/**
 * @brief Push a received frame into a controller's RX ring (called by BSW receive or host simulation);
 *        drops the frame and counts an overflow when the ring is full.
 * @param ctrl  CAN controller.
 * @param frame  Received frame.
 * @return true if stored.
 */
bool vcu_can_if_rx_push(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame);
/**
 * @brief Return the most recently transmitted frame with a given ID on a controller.
 * @param ctrl  CAN controller.
 * @param id  CAN ID.
 * @param out  Frame output.
 * @return true if found.
 */
bool vcu_can_if_tx_peek_last(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out);
/**
 * @brief Pop the oldest frame from a controller's TX record ring.
 * @param ctrl  CAN controller.
 * @param out  Frame output.
 * @return true if a frame was returned.
 */
bool vcu_can_if_tx_pop_any(vcu_can_ctrl_t ctrl, vcu_can_frame_t *out);
#ifndef VCU_TARGET_TC297B_BSW
typedef void (*vcu_can_tx_hook_fn)(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame);
/**
 * @brief Register a callback invoked for every transmitted frame (used by passthrough and tests).
 * @param hook  Callback function, or NULL to remove.
 */
void vcu_can_if_set_tx_hook(vcu_can_tx_hook_fn hook);
#endif
/**
 * @brief Return the number of frames transmitted on a controller.
 * @param ctrl  CAN controller.
 * @return Transmit counter.
 */
uint32_t vcu_can_if_get_tx_count(vcu_can_ctrl_t ctrl);
/**
 * @brief Set or clear the bus-off state of a controller.
 * @param ctrl  CAN controller.
 * @param busoff  true = bus-off.
 */
void vcu_can_if_set_busoff(vcu_can_ctrl_t ctrl, bool bus_off);
/**
 * @brief Set or clear the TX-busy (backpressure) state of a controller.
 * @param ctrl  CAN controller.
 * @param busy  true = TX queue busy.
 */
void vcu_can_if_set_tx_busy(vcu_can_ctrl_t ctrl, bool busy);
/**
 * @brief Convert a CAN-FD payload length in bytes (0..64) to the ISO 11898-1 DLC code (0..15).
 * @param len  Payload length in bytes.
 * @return DLC code.
 */
uint8_t vcu_canfd_len_to_dlc(uint8_t len);

/**
 * @brief Write a 16-bit value little-endian into two bytes.
 * @param dst  Destination of at least 2 bytes.
 * @param val  Value.
 */
void     vcu_can_pack_u16_le(uint8_t *buf, uint8_t byte_offset, uint16_t val);
/**
 * @brief Read a little-endian 16-bit value from two bytes.
 * @param src  Source of at least 2 bytes.
 * @return Value.
 */
uint16_t vcu_can_unpack_u16_le(const uint8_t *buf, uint8_t byte_offset);
/**
 * @brief Compute the XOR checksum over a byte range.
 * @param data  Bytes.
 * @param len  Number of bytes.
 * @return XOR of all bytes.
 */
uint8_t  vcu_can_xor_checksum(const uint8_t *buf, uint8_t start_byte, uint8_t end_byte);


/* Backward-compatible Phase-2 aliases */
#define VCU_CAN_A (VCU_CAN_CTRL_A)
#define VCU_CAN_B (VCU_CAN_CTRL_B) /* Alias of VCU_CAN_CTRL_B (charge gun 2, right) */
#define VCU_CAN_C (VCU_CAN_CTRL_C) /* Alias of VCU_CAN_CTRL_C (charge gun 1, left) */
#define VCU_CAN_D (VCU_CAN_CTRL_D) /* Alias of VCU_CAN_CTRL_D (powertrain MCU/TCU/GSM) */
#define VCU_CAN_E (VCU_CAN_CTRL_E) /* Alias of VCU_CAN_CTRL_E (aux HV / thermal) */
#define VCU_CAN_F (VCU_CAN_CTRL_F) /* Alias of VCU_CAN_CTRL_F (battery BMS/CMU) */
/**
 * @brief Compatibility wrapper: read the latest received frame with a given ID (calls vcu_can_if_rx_read).
 * @param ctrl  CAN controller.
 * @param id  CAN ID.
 * @param out  Frame output.
 * @return true if a frame was found.
 */
static inline bool vcu_can_if_rx_poll(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out) { return vcu_can_if_rx_read(ctrl, id, out); }
/**
 * @brief Compatibility wrapper: transmit one frame (calls vcu_can_if_tx).
 * @param ctrl  CAN controller.
 * @param frame  Frame.
 * @return true if accepted.
 */
static inline bool vcu_can_if_tx_send(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame) { return vcu_can_if_tx(ctrl, frame); }
/**
 * @brief Compatibility wrapper: run the 10 ms CAN service including bus-off recovery (calls vcu_can_if_step_10ms).
 */
static inline void vcu_can_if_busoff_service_10ms(void) { vcu_can_if_step_10ms(); }

#endif /* VCU_CAN_IF_H */
