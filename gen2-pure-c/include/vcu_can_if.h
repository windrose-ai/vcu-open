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

#define VCU_CAN_MAX_DATA_LEN     (64U)
#define VCU_CAN_RX_RING_DEPTH    (32U)
#define VCU_CAN_TX_RING_DEPTH    (96U)
#define VCU_BUSOFF_FAST_RETRIES  (5U)
#define VCU_BUSOFF_FAST_MS       (100U)
#define VCU_BUSOFF_SLOW_MS       (1000U)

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

void vcu_can_if_init(void);
bool vcu_can_if_tx(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame);
bool vcu_can_if_rx_read(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out);
bool vcu_can_if_rx_pop_any(vcu_can_ctrl_t ctrl, vcu_can_frame_t *out);
void vcu_can_if_step_10ms(void);

/* Injection & inspection helpers (also used by BSW RX ISR callback on TC297B) */
bool vcu_can_if_rx_push(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame);
bool vcu_can_if_tx_peek_last(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out);
bool vcu_can_if_tx_pop_any(vcu_can_ctrl_t ctrl, vcu_can_frame_t *out);
#ifndef VCU_TARGET_TC297B_BSW
typedef void (*vcu_can_tx_hook_fn)(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame);
void vcu_can_if_set_tx_hook(vcu_can_tx_hook_fn hook);
#endif
uint32_t vcu_can_if_get_tx_count(vcu_can_ctrl_t ctrl);
void vcu_can_if_set_busoff(vcu_can_ctrl_t ctrl, bool bus_off);
void vcu_can_if_set_tx_busy(vcu_can_ctrl_t ctrl, bool busy);
/** Encode ISO 11898-1 CAN-FD payload byte length (0..64) to 4-bit DLC code (0..15). */
uint8_t vcu_canfd_len_to_dlc(uint8_t len);

/* Little-endian safe bit/byte pack helpers */
void     vcu_can_pack_u16_le(uint8_t *buf, uint8_t byte_offset, uint16_t val);
uint16_t vcu_can_unpack_u16_le(const uint8_t *buf, uint8_t byte_offset);
uint8_t  vcu_can_xor_checksum(const uint8_t *buf, uint8_t start_byte, uint8_t end_byte);


/* Backward-compatible Phase-2 aliases */
#define VCU_CAN_A (VCU_CAN_CTRL_A)
#define VCU_CAN_B (VCU_CAN_CTRL_B)
#define VCU_CAN_C (VCU_CAN_CTRL_C)
#define VCU_CAN_D (VCU_CAN_CTRL_D)
#define VCU_CAN_E (VCU_CAN_CTRL_E)
#define VCU_CAN_F (VCU_CAN_CTRL_F)
static inline bool vcu_can_if_rx_poll(vcu_can_ctrl_t ctrl, uint32_t id, vcu_can_frame_t *out) { return vcu_can_if_rx_read(ctrl, id, out); }
static inline bool vcu_can_if_tx_send(vcu_can_ctrl_t ctrl, const vcu_can_frame_t *frame) { return vcu_can_if_tx(ctrl, frame); }
static inline void vcu_can_if_busoff_service_10ms(void) { vcu_can_if_step_10ms(); }

#endif /* VCU_CAN_IF_H */
