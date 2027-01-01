/**
 * @file    vcu_dc_charge.h
 * @brief   GB/T 27930 DC charge sequence (battery trucks) beyond gun detect + BHM
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Vehicle-side state machine sourced from factory WH11 GLB HandShake / QcParCfg
 * (IN_BHM / IN_BRM / IN_BCP / BRO / BCL). Payload packing from flSig2DataCnn10U
 * (BHM), flSig2DataOnly11U (BRM 49 B), flSig2DataCnn12U (BRO), flSig2DataCnn17U (BCL).
 * Fuel-cell/hydrogen frames are NOT implemented here.
 */
#ifndef VCU_DC_CHARGE_H
#define VCU_DC_CHARGE_H

#include "vcu_types.h"
#include "vcu_can_if.h"
#include "vcu_charge_gun_detect.h"

#define VCU_GBT_TX_BHM          (0x182756F4UL) /* GB/T 27930 BHM vehicle handshake, vehicle -> charger */
#define VCU_GBT_TX_BRO          (0x100956F4UL) /* GB/T 27930 BRO vehicle ready, vehicle -> charger */
#define VCU_GBT_TX_BCL          (0x181056F4UL) /* GB/T 27930 BCL battery charging demand, vehicle -> charger */
#define VCU_GBT_TX_BST          (0x101956F4UL) /* GB/T 27930 BST vehicle stop, vehicle -> charger */
#define VCU_GBT_TX_BEM          (0x081E56F4UL) /* GB/T 27930 BEM vehicle error, vehicle -> charger */
#define VCU_GBT_TX_BCS          (0x1C1156F4UL) /* GB/T 27930-2015 PGN 0x001100, 9-byte BAM */
#define VCU_GBT_TX_BSM          (0x181356F4UL) /* GB/T 27930-2015 PGN 0x001300, 7-byte single frame */
#define VCU_GBT_TX_BSD          (0x181C56F4UL) /* GB/T 27930 BSD vehicle statistics, vehicle -> charger */
#define VCU_GBT_TX_TP_CM        (0x1CEC56F4UL) /* J1939 BAM TP.CM from BMS (SA=0xF4 -> DA=0x56) */
#define VCU_GBT_TX_TP_DT        (0x1CEB56F4UL) /* J1939 BAM TP.DT from BMS (SA=0xF4 -> DA=0x56) */

/* Charger -> vehicle (GB/T 27930-2015 & GB_T_27930_2015_快充.dbc authoritative IDs) */
#define VCU_GBT_RX_CHM          (0x1826F456UL) /* PGN 0x002600: Charger Handshake */
#define VCU_GBT_RX_CRM          (0x1801F456UL) /* PGN 0x000100: Charger Recognition (P0-5 fix) */
#define VCU_GBT_RX_CTS          (0x1807F456UL) /* PGN 0x000700: Charger Time Sync */
#define VCU_GBT_RX_CML          (0x1808F456UL) /* PGN 0x000800: Charger Max Output (P0-5 fix) */
#define VCU_GBT_RX_CRO          (0x100AF456UL) /* GB/T 27930 CRO charger ready, charger -> vehicle */
#define VCU_GBT_RX_CCS          (0x1812F456UL) /* GB/T 27930 CCS charger charging status, charger -> vehicle */
#define VCU_GBT_RX_CST          (0x101AF456UL) /* GB/T 27930 CST charger stop, charger -> vehicle */
#define VCU_GBT_RX_CSD          (0x181DF456UL) /* GB/T 27930 CSD charger statistics, charger -> vehicle */
#define VCU_GBT_RX_CEM          (0x081FF456UL) /* GB/T 27930 CEM charger error, charger -> vehicle */

#define VCU_GBT_BRM_LEN         (49U) /* GB/T 27930 BRM payload length, bytes */
#define VCU_GBT_BCP_LEN         (13U) /* GB/T 27930 BCP payload length, bytes */
#define VCU_GBT_BCS_LEN         (9U) /* GB/T 27930 BCS payload length, bytes */

typedef enum {
    VCU_DC_ST_IDLE = 0U,
    VCU_DC_ST_BHM  = 1U, /* wait CRM after CHM */
    VCU_DC_ST_BRM  = 2U, /* wait CTS/CML */
    VCU_DC_ST_BCP  = 3U, /* wait CRO */
    VCU_DC_ST_BRO  = 4U, /* vehicle ready */
    VCU_DC_ST_BCL  = 5U, /* charging loop (BCL + observe CCS) */
    VCU_DC_ST_END  = 6U, /* CST/CSD observed */
    VCU_DC_ST_FAULT = 7U
} vcu_dc_charge_state_t;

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
} vcu_dc_charger_rx_t;

typedef struct {
    float    req_volt_max_v;   /* QCM_stReqChrgVoltMax */
    float    req_curr_a;       /* BCL current command, offset -400, 0.1 A/bit */
    float    rated_capacity_ah; /* from bat type table (factory MultiportSwitch2) */
    float    rated_volt_v;      /* MultiportSwitch1 */
    uint8_t  bat_type_gbt;      /* MultiportSwitch_fq2: 3 or 6 */
    uint8_t  bat_type_enum;     /* VehConfig_BatType_eunm */
    uint8_t  vin[17];
    uint8_t  bro_ready;         /* BRO_SPN2829: 0xAA when ready */
} vcu_dc_vehicle_param_t;

typedef struct {
    vcu_dc_charge_state_t state;
    vcu_dc_charger_rx_t   rx;
    vcu_dc_vehicle_param_t veh;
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
} vcu_dc_charge_port_t;

typedef struct {
    vcu_dc_charge_port_t port[CHG_GUN_NUM_PORTS];
} vcu_dc_charge_sys_t;

/**
 * @brief Initialise the GB/T 27930 DC-charge system: both ports idle, receive flags cleared, default
 *        vehicle parameters.
 * @param sys  DC-charge system (NULL ignored).
 */
void vcu_dc_charge_init(vcu_dc_charge_sys_t *sys);
/**
 * @brief Set the vehicle parameters announced in BRM/BCP (battery type from the factory table, rated
 *        capacity, rated voltage, limits, VIN).
 * @param sys  DC-charge system.
 * @param veh  Vehicle parameters.
 */
void vcu_dc_charge_set_vehicle_params(vcu_dc_charge_sys_t *sys, const vcu_dc_vehicle_param_t *veh);

/**
 * @brief Handle a charger frame received on one port: CHM, CRM, CTS, CML, CRO, CCS, CST, CSD, CEM;
 *        stores values and sets freshness flags for the state machine.
 * @param sys  DC-charge system.
 * @param port  Port index.
 * @param f  Received frame.
 */
void vcu_dc_charge_on_rx(vcu_dc_charge_sys_t *sys, uint8_t port, const vcu_can_frame_t *f);

/**
 * @brief 10 ms GB/T 27930 state machine per port: handshake, parameter configuration, charging
 *        (BCL/BCS), stop and statistics, with timeouts; uses charge-gun detection results.
 * @param sys  DC-charge system.
 * @param gun  Charge-gun detection output.
 */
void vcu_dc_charge_step_10ms(vcu_dc_charge_sys_t *sys, const ChgGun_Out *gun);

/**
 * @brief Transmit the messages enabled for one port in this cycle (BHM, BRM, BCP, BRO, BCL, BCS, BSM,
 *        BST, BSD, BEM).
 * @param sys  DC-charge system.
 * @param port  Port index.
 * @param ctrl  CAN controller of the port.
 */
void vcu_dc_charge_tx(vcu_dc_charge_sys_t *sys, uint8_t port, vcu_can_ctrl_t ctrl);

/**
 * @brief Tell whether any charge port requires the drive-away inhibit (gun connected or charging).
 * @param sys  DC-charge system.
 * @return true if drive must be inhibited.
 */
bool vcu_dc_charge_any_drive_inhibit(const vcu_dc_charge_sys_t *sys);

#endif /* VCU_DC_CHARGE_H */
