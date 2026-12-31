/**
 * @file    vdc_dc_charge.h
 * @brief   GB/T 27930 DC charge sequence (battery trucks) beyond gun detect + BHM
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Vehicle-side state machine sourced from factory WH11 GLB HandShake / QcParCfg
 * (IN_BHM / IN_BRM / IN_BCP / BRO / BCL). Payload packing from flSig2DataCnn10U
 * (BHM), flSig2DataOnly11U (BRM 49 B), flSig2DataCnn12U (BRO), flSig2DataCnn17U (BCL).
 * Fuel-cell/hydrogen frames are NOT implemented here.
 */
#ifndef VDC_DC_CHARGE_H
#define VDC_DC_CHARGE_H

#include "vdc_types.h"
#include "vdc_can_if.h"
#include "vdc_charge_gun_detect.h"

#define VDC_GBT_TX_BHM          (0x182756F4UL)
#define VDC_GBT_TX_BRO          (0x100956F4UL)
#define VDC_GBT_TX_BCL          (0x181056F4UL)
#define VDC_GBT_TX_BST          (0x101956F4UL)
#define VDC_GBT_TX_BEM          (0x081E56F4UL)
#define VDC_GBT_TX_BCS          (0x1C1156F4UL) /* GB/T 27930-2015 PGN 0x001100, 9-byte BAM */
#define VDC_GBT_TX_BSM          (0x181356F4UL) /* GB/T 27930-2015 PGN 0x001300, 7-byte single frame */
#define VDC_GBT_TX_BSD          (0x181C56F4UL)
#define VDC_GBT_TX_TP_CM        (0x1CEC56F4UL) /* J1939 BAM TP.CM from BMS (SA=0xF4 -> DA=0x56) */
#define VDC_GBT_TX_TP_DT        (0x1CEB56F4UL) /* J1939 BAM TP.DT from BMS (SA=0xF4 -> DA=0x56) */

/* Charger -> vehicle (GB/T 27930-2015 & GB_T_27930_2015_快充.dbc authoritative IDs) */
#define VDC_GBT_RX_CHM          (0x1826F456UL) /* PGN 0x002600: Charger Handshake */
#define VDC_GBT_RX_CRM          (0x1801F456UL) /* PGN 0x000100: Charger Recognition (P0-5 fix) */
#define VDC_GBT_RX_CTS          (0x1807F456UL) /* PGN 0x000700: Charger Time Sync */
#define VDC_GBT_RX_CML          (0x1808F456UL) /* PGN 0x000800: Charger Max Output (P0-5 fix) */
#define VDC_GBT_RX_CRO          (0x100AF456UL)
#define VDC_GBT_RX_CCS          (0x1812F456UL)
#define VDC_GBT_RX_CST          (0x101AF456UL)
#define VDC_GBT_RX_CSD          (0x181DF456UL)
#define VDC_GBT_RX_CEM          (0x081FF456UL)

#define VDC_GBT_BRM_LEN         (49U)
#define VDC_GBT_BCP_LEN         (13U)
#define VDC_GBT_BCS_LEN         (9U)

typedef enum {
    VDC_DC_ST_IDLE = 0U,
    VDC_DC_ST_BHM  = 1U, /* wait CRM after CHM */
    VDC_DC_ST_BRM  = 2U, /* wait CTS/CML */
    VDC_DC_ST_BCP  = 3U, /* wait CRO */
    VDC_DC_ST_BRO  = 4U, /* vehicle ready */
    VDC_DC_ST_BCL  = 5U, /* charging loop (BCL + observe CCS) */
    VDC_DC_ST_END  = 6U, /* CST/CSD observed */
    VDC_DC_ST_FAULT = 7U
} vdc_dc_charge_state_t;

typedef struct {
    bool     chm_fresh;
    uint8_t  chm_major;
    uint8_t  chm_minor;
    bool     crm_fresh;
    uint8_t  crm_recognition; /* 0x00 = not recognized, 0xAA = recognized (GB/T) */
    bool     cml_fresh;
    float    cml_max_volt_v;
    float    cml_min_volt_v;
    float    cml_max_curr_a;
    bool     cro_fresh;
    uint8_t  cro_ready; /* 0xAA ready */
    bool     ccs_fresh;
    float    ccs_volt_v;
    float    ccs_curr_a;
    bool     ccs_permissible;
    bool     cst_fresh;
    bool     csd_fresh;
    bool     cem_fresh;
} vdc_dc_charger_rx_t;

typedef struct {
    float    req_volt_max_v;   /* QCM_stReqChrgVoltMax */
    float    req_curr_a;       /* BCL current command, offset -400, 0.1 A/bit */
    float    rated_capacity_ah; /* from bat type table (factory MultiportSwitch2) */
    float    rated_volt_v;      /* MultiportSwitch1 */
    uint8_t  bat_type_gbt;      /* MultiportSwitch_fq2: 3 or 6 */
    uint8_t  bat_type_enum;     /* VehConfig_BatType_eunm */
    uint8_t  vin[17];
    uint8_t  bro_ready;         /* BRO_SPN2829: 0xAA when ready */
} vdc_dc_vehicle_param_t;

typedef struct {
    vdc_dc_charge_state_t state;
    vdc_dc_charger_rx_t   rx;
    vdc_dc_vehicle_param_t veh;
    uint32_t              state_time_ms;
    uint32_t              tx_count;
    bool                  bhm_en;
    bool                  brm_en;
    bool                  bcp_en;
    bool                  bro_en;
    bool                  bcl_en;
    bool                  bst_en;
    bool                  bsd_en;
    bool                  bem_en;
    bool                  bcs_en;
    uint8_t               bst_reason;
    float                 bsd_soc_pct;
    float                 bsd_max_cell_v;
    float                 bsd_min_cell_v;
    float                 bsd_max_cell_t_c;
    float                 bsd_min_cell_t_c;
    bool                  active;
    bool                  drive_inhibit; /* true while gun connected / charging */
} vdc_dc_charge_port_t;

typedef struct {
    vdc_dc_charge_port_t port[CHG_GUN_NUM_PORTS];
} vdc_dc_charge_sys_t;

void vdc_dc_charge_init(vdc_dc_charge_sys_t *sys);
void vdc_dc_charge_set_vehicle_params(vdc_dc_charge_sys_t *sys, const vdc_dc_vehicle_param_t *veh);

/* Feed one charger RX frame (already on correct CTRL) */
void vdc_dc_charge_on_rx(vdc_dc_charge_sys_t *sys, uint8_t port, const vdc_can_frame_t *f);

/* 10 ms step: state transitions + TX enables */
void vdc_dc_charge_step_10ms(vdc_dc_charge_sys_t *sys, const ChgGun_Out *gun);

/* Emit enabled TX frames for one port onto ctrl B or C */
void vdc_dc_charge_tx(vdc_dc_charge_sys_t *sys, uint8_t port, vdc_can_ctrl_t ctrl);

bool vdc_dc_charge_any_drive_inhibit(const vdc_dc_charge_sys_t *sys);

#endif /* VDC_DC_CHARGE_H */
