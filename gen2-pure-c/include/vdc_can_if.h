/**
 * @file    vdc_can_if.h
 * @brief   6-Controller CAN / CAN-FD Transport & Bus-Off Recovery Layer
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Maps directly to TC297B CAN_CTRL_A..F (Service_CAN.h / Abstraction_CAN.h) on target,
 * and deterministic RX/TX frame queues on host for end-to-end HIL testing.
 */
#ifndef VDC_CAN_IF_H
#define VDC_CAN_IF_H

#include "vdc_types.h"

typedef enum {
    VDC_CAN_CTRL_A = 0U, /* Chassis / Vehicle (EBS, EPB, CDCU, BDCU, UDS) */
    VDC_CAN_CTRL_B = 1U, /* Charge Gun 2 (Port B, Right) GB/T 27930 / EVCC */
    VDC_CAN_CTRL_C = 2U, /* Charge Gun 1 (Port A, Left)  GB/T 27930 / EVCC */
    VDC_CAN_CTRL_D = 3U, /* Powertrain (MCU1..4, TCU1..2, GSM) */
    VDC_CAN_CTRL_E = 4U, /* Aux HV / Thermal (WPTC1..2, PDU, DCDC, DCAC) */
    VDC_CAN_CTRL_F = 5U, /* Battery (BMS / CMU1..6) */
    VDC_CAN_CTRL_COUNT
} vdc_can_ctrl_t;

#define VDC_CAN_MAX_DATA_LEN     (64U)
#define VDC_CAN_RX_RING_DEPTH    (32U)
#define VDC_CAN_TX_RING_DEPTH    (96U)
#define VDC_BUSOFF_FAST_RETRIES  (5U)
#define VDC_BUSOFF_FAST_MS       (100U)
#define VDC_BUSOFF_SLOW_MS       (1000U)

typedef struct {
    uint32_t id;
    bool     extended;
    bool     canfd;
    bool     no_brs; /**< false (default) = CAN-FD BRS ON; true = BRS OFF */
    uint8_t  dlc;
    uint8_t  data[VDC_CAN_MAX_DATA_LEN];
} vdc_can_frame_t;

typedef struct {
    bool            bus_off;
    uint8_t         busoff_retries;
    uint16_t        busoff_timer_ms;
    uint32_t        tx_count;
    uint32_t        rx_count;
    vdc_can_frame_t rx_buf[VDC_CAN_RX_RING_DEPTH];
    bool            rx_valid[VDC_CAN_RX_RING_DEPTH];
    vdc_can_frame_t tx_buf[VDC_CAN_TX_RING_DEPTH];
    bool            tx_valid[VDC_CAN_TX_RING_DEPTH];
} vdc_can_ctrl_state_t;

void vdc_can_if_init(void);
bool vdc_can_if_tx(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame);
bool vdc_can_if_rx_read(vdc_can_ctrl_t ctrl, uint32_t id, vdc_can_frame_t *out);
bool vdc_can_if_rx_pop_any(vdc_can_ctrl_t ctrl, vdc_can_frame_t *out);
void vdc_can_if_step_10ms(void);

/* Injection & inspection helpers (also used by BSW RX ISR callback on TC297B) */
bool vdc_can_if_rx_push(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame);
bool vdc_can_if_tx_peek_last(vdc_can_ctrl_t ctrl, uint32_t id, vdc_can_frame_t *out);
bool vdc_can_if_tx_pop_any(vdc_can_ctrl_t ctrl, vdc_can_frame_t *out);
#ifndef VDC_TARGET_TC297B_BSW
typedef void (*vdc_can_tx_hook_fn)(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame);
void vdc_can_if_set_tx_hook(vdc_can_tx_hook_fn hook);
#endif
uint32_t vdc_can_if_get_tx_count(vdc_can_ctrl_t ctrl);
void vdc_can_if_set_busoff(vdc_can_ctrl_t ctrl, bool bus_off);
void vdc_can_if_set_tx_busy(vdc_can_ctrl_t ctrl, bool busy);
/** Encode ISO 11898-1 CAN-FD payload byte length (0..64) to 4-bit DLC code (0..15). */
uint8_t vdc_canfd_len_to_dlc(uint8_t len);

/* Little-endian safe bit/byte pack helpers */
void     vdc_can_pack_u16_le(uint8_t *buf, uint8_t byte_offset, uint16_t val);
uint16_t vdc_can_unpack_u16_le(const uint8_t *buf, uint8_t byte_offset);
uint8_t  vdc_can_xor_checksum(const uint8_t *buf, uint8_t start_byte, uint8_t end_byte);


/* Backward-compatible Phase-2 aliases */
#define VDC_CAN_A (VDC_CAN_CTRL_A)
#define VDC_CAN_B (VDC_CAN_CTRL_B)
#define VDC_CAN_C (VDC_CAN_CTRL_C)
#define VDC_CAN_D (VDC_CAN_CTRL_D)
#define VDC_CAN_E (VDC_CAN_CTRL_E)
#define VDC_CAN_F (VDC_CAN_CTRL_F)
static inline bool vdc_can_if_rx_poll(vdc_can_ctrl_t ctrl, uint32_t id, vdc_can_frame_t *out) { return vdc_can_if_rx_read(ctrl, id, out); }
static inline bool vdc_can_if_tx_send(vdc_can_ctrl_t ctrl, const vdc_can_frame_t *frame) { return vdc_can_if_tx(ctrl, frame); }
static inline void vdc_can_if_busoff_service_10ms(void) { vdc_can_if_step_10ms(); }

#endif /* VDC_CAN_IF_H */
