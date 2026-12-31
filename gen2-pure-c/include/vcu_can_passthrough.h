/**
 * @file    vcu_can_passthrough.h
 * @brief   Raw-Frame Store-and-Forward Passthrough to CANFD7 (CAN_CTRL_A / M_CAN7)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements offline-configured raw-frame mirroring from private VCU sub-buses
 * (PCAN3/CTRL_E, PCAN4/CTRL_D, Charging CTRL_B/C) onto CANFD7 (CTRL_A) under
 * original 29-bit extended IDs as classic CAN frames (DLC <= 8), so T-GW can
 * forward them to OBD M_CAN9 without ID clash.
 *
 * Groups (per SOF-28 feasibility evaluation 2026-12-29):
 *  - Default-ON  (6 ECUs, CTRL_E): BLR1, BLR2, WPTC1, WPTC2, TWV_L, TWV_R
 *  - Default-ON since v2026.12.30.1 (gateway load check 59.44% typical / 64.31% worst):
 *      DCDC_H (CTRL_E), TCU_A (CTRL_D or CTRL_E, 100 ms throttle)
 *      * TCU_A supports per-frame decimation / key-frame filtering to bound CANFD7 load
 *  - v2026.12.30.1 downstream raw frames, 100 ms per-ID throttle:
 *      MCU1-4 16 IDs (CTRL_D), PDU 2 + DCDC1-2 3 + DCAC/OIL1 4 (CTRL_E), EVCC SIF 1 (CTRL_B/C)
 *  - Charging-only (2 ECUs, CTRL_B/C): BMS (self-TX mirror) and Charger (RX mirror)
 *  - Excluded (2 ECUs): CMMWRL, CMMWRR (ADAS ADCANFD2/3 — physically unreachable by VCU)
 */
#ifndef VCU_CAN_PASSTHROUGH_H
#define VCU_CAN_PASSTHROUGH_H

#include "vcu_types.h"
#include "vcu_can_if.h"

#define VCU_PT_FIFO_DEPTH           (128U) /* usable 127: holds 26 new + 8 thermal + 2 DCDC_H + 7 TCU_A burst */
#define VCU_PT_DRAIN_MAX_PER_1MS    (8U)

/* Passthrough configuration flag bits (exposed via UDS DID 0xF026, byte 0) */
#define VCU_PT_CFG_THERMAL_EN       (0x01U) /* Default ON:  BLR1/2, WPTC1/2, TWV_L/R (CTRL_E) */
#define VCU_PT_CFG_DCDC_H_EN        (0x02U) /* Default ON:  DCDC_H 0x18012771/0x18022771 (CTRL_E) */
#define VCU_PT_CFG_TCU_A_EN         (0x04U) /* Default ON:  TCU_A 0x18012703..0x18072703 @ 100 ms (CTRL_D/CTRL_E) */
#define VCU_PT_CFG_CHARGING_EN      (0x08U) /* Default ON:  BMS self-TX + Charger RX (active only while charging) */
#define VCU_PT_CFG_MCU_EN           (0x10U) /* Default ON:  MCU1-4 0x180x2774..77 (16 IDs, CTRL_D) @ 100 ms */
#define VCU_PT_CFG_AUX_HV_EN        (0x20U) /* Default ON:  PDU / DCDC1-2 / DCAC / OIL1 (9 IDs, CTRL_E) @ 100 ms */
#define VCU_PT_CFG_EVCC_SIF_EN      (0x40U) /* Default ON:  EVCC SIF 0x1C3FF456 (1 ID, CTRL_B/CTRL_C) @ 100 ms */
#define VCU_PT_CFG_VALID_MASK       (0x7FU)

#define VCU_PT_CFG_DEFAULT_FLAGS    (VCU_PT_CFG_THERMAL_EN | VCU_PT_CFG_DCDC_H_EN | \
                                     VCU_PT_CFG_TCU_A_EN | VCU_PT_CFG_CHARGING_EN | \
                                     VCU_PT_CFG_MCU_EN | VCU_PT_CFG_AUX_HV_EN | \
                                     VCU_PT_CFG_EVCC_SIF_EN)

#define VCU_PT_RAW_THROTTLE_MS      (100U) /* Per-ID minimum interval for the 26 new raw IDs */

typedef enum {
    VCU_PT_TCU_MODE_ALL            = 0U, /* Full rate: 5x 10ms + 1x 1000ms (~501 fps, +15.13% load) */
    VCU_PT_TCU_MODE_THROTTLE_50MS  = 1U, /* 10ms frames rate-limited to 50ms (~101 fps, +3.05% load) */
    VCU_PT_TCU_MODE_THROTTLE_100MS = 2U, /* 10ms frames rate-limited to 100ms (~51 fps, +1.54% load) */
    VCU_PT_TCU_MODE_KEY_ONLY_100MS = 3U  /* Key shift/gear/fault IDs only @ 100ms (~21 fps, +0.63% load) */
} vcu_pt_tcu_mode_t;

typedef struct {
    uint8_t flags;     /* Bitmask of VCU_PT_CFG_* */
    uint8_t tcu_mode;  /* vcu_pt_tcu_mode_t */
} vcu_can_pt_cfg_t;

typedef struct {
    uint32_t enqueued_cnt;
    uint32_t forwarded_cnt;
    uint32_t dropped_fifo_cnt;
    uint32_t decimated_cnt;
    uint32_t thermal_cnt;
    uint32_t dcdc_h_cnt;
    uint32_t tcu_a_cnt;
    uint32_t charging_rx_cnt;
    uint32_t charging_tx_cnt;
    uint32_t mcu_cnt;
    uint32_t aux_hv_cnt;
    uint32_t evcc_sif_cnt;
} vcu_can_pt_stats_t;

void vcu_can_pt_init(void);
void vcu_can_pt_set_cfg(const vcu_can_pt_cfg_t *cfg);
void vcu_can_pt_get_cfg(vcu_can_pt_cfg_t *out);
void vcu_can_pt_set_charging_active(bool active);
bool vcu_can_pt_is_charging_active(void);

/* Called from vcu_can_if_rx_push (BSW RX ISR on TC297B and host injection) */
void vcu_can_pt_on_rx(vcu_can_ctrl_t src_ctrl, const vcu_can_frame_t *frame);

/* Called from vcu_can_if_tx for self-TX mirroring of GB/T 27930 BMS frames */
void vcu_can_pt_on_tx(vcu_can_ctrl_t src_ctrl, const vcu_can_frame_t *frame);

/* Called from 1 ms task (task_l1ms): advances 1ms clock and drains FIFO -> CAN_CTRL_A */
void vcu_can_pt_drain_1ms(void);

void vcu_can_pt_get_stats(vcu_can_pt_stats_t *out);

#endif /* VCU_CAN_PASSTHROUGH_H */
