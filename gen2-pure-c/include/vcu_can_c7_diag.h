/**
 * @file    vcu_can_c7_diag.h
 * @brief   Gen 2 VCU -> CANFD7 (M_CAN7) Diagnostic & Status Summary Frame Encoders
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements the complete Gen 1 Windrose_E700_CAN.dbc VCU->C7 summary frame set
 * plus the brand-new Gen 2 private-CAN diagnostic summary frame (0x18FF5A27
 * VCU_TGW5_Gen2_Diag, defined in dbc/VCU_Gen2_C7_Diag_Supplement.dbc).
 */
#ifndef VCU_CAN_C7_DIAG_H
#define VCU_CAN_C7_DIAG_H

#include "vcu_types.h"
#include "vcu_can_if.h"
#include "vcu_can_codec.h"
#include "vcu_safety_mon.h"
#include "vcu_power_hv.h"
#include "vcu_shift_tcu.h"
#include "vcu_torque_arb.h"
#include "vcu_mcu_ctrl.h"
#include "vcu_thermal.h"
#include "vcu_aux_chassis.h"
#include "vcu_charge_gun_detect.h"
#include "vcu_dc_charge.h"
#include "vcu_adaptive_cfg.h"

/* ---------- Gen 1 Windrose_E700_CAN.dbc VCU -> CANFD7 (CTRL_A) TX IDs ---------- */
#define VCU_C7_ID_ETC1                (0x0CF00203UL) /*  8B classic,   10 ms */
#define VCU_C7_ID_EEC1                (0x0CF00400UL) /*  8B classic,   20 ms */
#define VCU_C7_ID_TCO1                (0x0CFE6CEEUL) /*  8B classic,   50 ms */
#define VCU_C7_ID_TO_CDCU_CMD1        (0x18011727UL) /* 24B CAN-FD,   100 ms */
#define VCU_C7_ID_VEHICLE_STATUS      (0x18F00F27UL) /* 16B CAN-FD,   100 ms */
#define VCU_C7_ID_MCU                 (0x18F01127UL) /* 64B CAN-FD,    10 ms */
#define VCU_C7_ID_EXTREME_VALUE1      (0x18F01527UL) /* 16B CAN-FD,   200 ms */
#define VCU_C7_ID_FAULT_ALARM         (0x18F01927UL) /*  8B classic,  200 ms */
#define VCU_C7_ID_HSS1                (0x18FCC231UL) /*  8B classic,  100 ms */
#define VCU_C7_ID_ETC7                (0x18FE4A03UL) /*  8B classic,  100 ms */
#define VCU_C7_ID_EEC3                (0x18FEDF00UL) /*  8B classic,  250 ms */
#define VCU_C7_ID_FEED_SET_TO_TGW     (0x18FF1827UL) /*  8B classic,  200 ms */
#define VCU_C7_ID_TOCDCU              (0x18FF1A27UL) /* 24B CAN-FD,   100 ms */
#define VCU_C7_ID_CAMF                (0x18FF1D31UL) /*  8B classic,   20 ms */
#define VCU_C7_ID_EMRC1_EM1           (0x18FF20EFUL) /*  8B classic,   10 ms */
#define VCU_C7_ID_CMU_VOL             (0x18FF3B27UL) /* 64B CAN-FD,   100 ms */
#define VCU_C7_ID_CMU_TEMP            (0x18FF3C27UL) /* 64B CAN-FD,   100 ms */
#define VCU_C7_ID_CMU_STATUS          (0x18FF3D27UL) /* 48B CAN-FD,   100 ms */
#define VCU_C7_ID_TGW1                (0x18FF5627UL) /* 64B CAN-FD,   100 ms */
#define VCU_C7_ID_TGW2                (0x18FF5727UL) /* 64B CAN-FD,  1000 ms */
#define VCU_C7_ID_TGW3                (0x18FF5827UL) /* 64B CAN-FD,  1000 ms */
#define VCU_C7_ID_CMU_FRAME_NUM       (0x18FF5927UL) /* 48B CAN-FD,  1000 ms */
#define VCU_C7_ID_TGW4                (0x18FF7D27UL) /* 64B CAN-FD,   100 ms */

/* ---------- Brand-New Gen 2 Summary Frame (dbc/VCU_Gen2_C7_Diag_Supplement.dbc) ---------- */
#define VCU_C7_ID_TGW5_GEN2_DIAG      (0x18FF5A27UL) /* 64B CAN-FD, important status, VCU_STATUS_CYCLE_MS */
#define VCU_C7_ID_CRIT_THERM_G2       (0x18FF5B27UL) /* 16B CAN-FD, critical thermal, VCU_CRIT_THERM_CYCLE_MS */

/* Wen Han 2026-12-29 17:43/17:46: tier TX rate by criticality.
 * Critical thermal (motor temp, drive-loop water temp, MCU coolant, battery cell
 * max/min temp, MCU available-torque limit) -> dedicated fast frame.
 * Important slow-changing status (MCU SW version, PDU relays, charge-port/CCS,
 * CMU allowed power, gear) -> 1 Hz for now.
 * Both periods are compile-time tunable. */
#ifndef VCU_CRIT_THERM_CYCLE_MS
#define VCU_CRIT_THERM_CYCLE_MS       (20U)   /* tunable 10..100 ms, multiple of 10 */
#endif
#ifndef VCU_STATUS_CYCLE_MS
#define VCU_STATUS_CYCLE_MS           (1000U) /* tunable multiple of 100 ms */
#endif
#if (VCU_CRIT_THERM_CYCLE_MS < 10U) || (VCU_CRIT_THERM_CYCLE_MS > 100U) || ((VCU_CRIT_THERM_CYCLE_MS % 10U) != 0U)
#error "VCU_CRIT_THERM_CYCLE_MS must be 10..100 and a multiple of 10"
#endif
#if (VCU_STATUS_CYCLE_MS < 100U) || ((VCU_STATUS_CYCLE_MS % 100U) != 0U)
#error "VCU_STATUS_CYCLE_MS must be a multiple of 100 and at least 100"
#endif

typedef struct {
    const vcu_can_rx_state_t      *rx;
    const vcu_mcu_cmd_t           *mcu_cmd;     /* array[VCU_MCU_COUNT] */
    const vcu_mcu_sys_out_t       *mcu_sys;
    const vcu_shift_out_t         *shift;
    const vcu_hv_out_t            *hv;
    const vcu_safety_out_t        *safety;
    const vcu_torque_out_t        *torque;
    const vcu_thermal_out_t       *thermal;
    const vcu_aux_out_t           *aux;
    const ChgGun_Out              *chg_gun;
    const vcu_dc_charge_sys_t     *dc_charge;
    const vcu_f010_cfg_t          *f010;
    float                          k30_volt_v;
    float                          kl15_volt_v;
    uint8_t                        lv_flags;
    bool                           hvil_closed;
    bool                           key_on;
} vcu_c7_diag_ctx_t;

void vcu_can_c7_diag_init(void);
void vcu_can_c7_diag_tx_10ms(const vcu_c7_diag_ctx_t *ctx);
void vcu_can_c7_diag_tx_20ms(const vcu_c7_diag_ctx_t *ctx);
void vcu_can_c7_diag_tx_50ms(const vcu_c7_diag_ctx_t *ctx);
void vcu_can_c7_diag_tx_100ms(const vcu_c7_diag_ctx_t *ctx);
void vcu_can_c7_diag_tx_200ms(const vcu_c7_diag_ctx_t *ctx);
void vcu_can_c7_diag_tx_1000ms(const vcu_c7_diag_ctx_t *ctx);

/* Host-test observability: number of times each tiered frame was transmitted. */
uint32_t vcu_can_c7_diag_crit_therm_tx_count(void);
uint32_t vcu_can_c7_diag_status_tx_count(void);

/* Helper exposed for unit test verification */
void vcu_can_pack_le_bits(uint8_t *buf, uint16_t buf_len,
                          uint16_t start_bit, uint8_t bit_len, uint32_t raw);

#endif /* VCU_CAN_C7_DIAG_H */
