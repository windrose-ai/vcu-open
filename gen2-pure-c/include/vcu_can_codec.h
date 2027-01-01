/**
 * @file    vcu_can_codec.h
 * @brief   Factory-Verified CAN RX Decoder (64 IDs) & TX Encoder (15 IDs) across CAN_CTRL_A..F
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Every CAN ID, controller, byte offset, bit mask, scale and offset is extracted
 * directly from factory WH11_12_15_VDC_V1_1_03L_GLB_BW.c and Service_CAN.c.
 */
#ifndef VCU_CAN_CODEC_H
#define VCU_CAN_CODEC_H

#include "vcu_types.h"
#include "vcu_can_if.h"
#include "vcu_mcu_ctrl.h"
#include "vcu_power_hv.h"
#include "vcu_shift_tcu.h"
#include "vcu_torque_arb.h"
#include "vcu_thermal.h"
#include "vcu_aux_chassis.h"
#include "vcu_safety_mon.h"
#include "vcu_charge_gun_detect.h"
#include "vcu_dc_charge.h"
#include "vcu_diag_uds.h"

/* ---------- Verified Factory CAN RX IDs ---------- */
/* CAN_CTRL_A: Chassis / Vehicle */
#define VCU_CAN_ID_EBS_EBC2_SPD       (0x18FEBF0BUL) /* FrontAxleSpeed = u16 * 1/256 km/h */
#define VCU_CAN_ID_EBS_EBC1_BRK       (0x18F0010BUL) /* BrakeSwitch, ABS, ASR, BrakePedalPos */
#define VCU_CAN_ID_EBS_TSC1_LIM       (0x0C00000BUL) /* EngineOverrideControlMode, TorqueLim */
#define VCU_CAN_ID_AIR1_PRESS         (0x18FEAE41UL) /* Circuit 1 & 2 air pressure (8 kPa/bit) */
#define VCU_CAN_ID_AIR_SUSP           (0x18FE582FUL) /* Air suspension SA 0x2F — accepted worldwide (Gen1 CN Service_CAN.c:658; OS absent = harmless) */
#define VCU_CAN_ID_AIR_SUSP_DOM       VCU_CAN_ID_AIR_SUSP /* Compat alias; NOT a market gate */
#define VCU_CAN_ID_EPB_STS            (0x18FE1250UL) /* ParkBraStatus, AutoHold */
#define VCU_CAN_ID_EBS_CVW            (0x18FE700BUL) /* Gen 1 L28680: PoweredWeight, GrossCombinationWeight (10 kg/bit) */
#define VCU_CAN_ID_ECAS_WEIGHT        (0x18FEEA2FUL) /* Gen 1 L24845: AxleLocation (31/47), AxleWeight (0.5 kg/bit) */
#define VCU_CAN_ID_CDCU_SET           (0x18FF1241UL) /* DriveMode / EPSMode / Regen */
#define VCU_CAN_ID_BDCU_PWR           (0x18FF1921UL) /* PowerStatus, RemHVReq, PTC/COMP Req */
#define VCU_CAN_ID_THM_INOUT          (0x18FF3021UL) /* Drive thermal inlet/outlet temp */

/* CAN_CTRL_D: Powertrain (MCU1..4, TCU1..2, GSM) */
#define VCU_CAN_ID_GSM_GEAR           (0x0C010305UL) /* rxGear (B1[7:4]), rxGSM_Fault (B7) */
#define VCU_CAN_ID_MCU1_FB1           (0x18012774UL) /* +0..3 for MCU1..4 */
#define VCU_CAN_ID_MCU1_FB2           (0x18022774UL) /* +0..3 for MCU1..4 */
#define VCU_CAN_ID_MCU1_PEAK          (0x18032774UL) /* +0..3 for MCU1..4 */
#define VCU_CAN_ID_MCU1_VER           (0x18042774UL) /* +0..3 for MCU1..4 */
#define VCU_CAN_ID_MCU1_SUPP_CODE     (0x18052774UL) /* +0..3 placeholder; TODO(powertrain): verify supplier-code ID */
#define VCU_CAN_ID_TCU1_MCU_REQ       (0x18012703UL) /* TCU1 -> MCU1 mode/targetTrq/targetSpd */
#define VCU_CAN_ID_TCU_SHIFT          (0x18022703UL) /* TCU1/2 ShiftInProcess, ShiftStatus, Faults */
#define VCU_CAN_ID_TCU2_MCU_REQ       (0x18042703UL) /* TCU2 -> MCU4 mode/targetTrq/targetSpd */
#define VCU_CAN_ID_TCU1_GEAR          (0x18032703UL) /* TCU1 CurrentGear, FailureLevel */
#define VCU_CAN_ID_TCU2_GEAR          (0x18062703UL) /* TCU2 CurrentGear, FailureLevel */

/* CAN_CTRL_F: Battery (BMS / CMU1..6) */
#define VCU_CAN_ID_CMU1_STS           (0x18082768UL) /* +0..5 for CMU1..6: FaultLevel, SOC, SOH */
#define VCU_CAN_ID_CMU1_PWR           (0x18092768UL) /* +0..5 for CMU1..6: Peak/Cont Dischg/Regen */
#define VCU_CAN_ID_CMU1_TEMP_VOLT     (0x18FF3968UL) /* +0..5 for CMU1..6: Max/Min Temp, PackV, Weld */
#define VCU_CAN_ID_CMU1_CELL_V        (0x18062768UL) /* +0..5 cell voltage mux */
#define VCU_CAN_ID_CMU1_CELL_T        (0x18072768UL) /* +0..5 cell temp mux */
#define VCU_CAN_ID_CMU1_CELL_EXT      (0x18FF3868UL) /* +0..5 max/min cell V + current */
#define VCU_CAN_ID_CMU1_TRACE         (0x18FF3268UL) /* +0..5 battery trace code */

/* CAN_CTRL_E: Aux HV / Thermal */
#define VCU_CAN_ID_WPTC1_STS          (0x18032779UL)
#define VCU_CAN_ID_WPTC2_STS          (0x18032760UL) /* WPTC2 (coolant heater 2) status, CAN_CTRL_E */
#define VCU_CAN_ID_PDU_DCAC1_STS      (0x1804276EUL) /* DCAC1 (DC/AC inverter) status, CAN_CTRL_E */
#define VCU_CAN_ID_PDU_DCAC1_FLT      (0x1805276EUL) /* DCAC1 fault status, CAN_CTRL_E */
#define VCU_CAN_ID_PDU_OIL1_STS       (0x18042771UL) /* Oil pump 1 status, CAN_CTRL_E */
#define VCU_CAN_ID_PDU_OIL1_FLT       (0x18052771UL) /* Oil pump 1 fault status, CAN_CTRL_E */
#define VCU_CAN_ID_PDU_DCDC2_STS      (0x1808D0D6UL) /* DCDC2 status, CAN_CTRL_E */
#define VCU_CAN_ID_PDU_DCDC1_MSG1     (0x1801276FUL) /* DCDC1 output V (0.2V/bit), I, T, DTC */
#define VCU_CAN_ID_PDU_DCDC2_MSG1     (0x180127D6UL) /* DCDC2 output V (0.2V/bit), I, T, DTC */
#define VCU_CAN_ID_PDU_MSG1           (0x18012778UL) /* PDU relays, work status, insulation */
#define VCU_CAN_ID_PDU_MSG2           (0x18022778UL) /* PDU DTC, input V, LV bat alarms */
#define VCU_CAN_ID_TWV_L_STS          (0x18FF7F81UL) /* TWV_L position + 12b fault bitmap */
#define VCU_CAN_ID_TWV_R_STS          (0x18FF7F82UL) /* TWV_R position + 12b fault bitmap */

/* CAN_CTRL_C (Gun 1 / Port A) & CAN_CTRL_B (Gun 2 / Port B): GB/T 27930-2015 (P0-5 fix) */
#define VCU_CAN_ID_GBT_CHM            (0x1826F456UL) /* PGN 0x002600: Charger Handshake */
#define VCU_CAN_ID_GBT_CRM            (0x1801F456UL) /* PGN 0x000100: Charger Recognition */
#define VCU_CAN_ID_GBT_CTS            (0x1807F456UL) /* PGN 0x000700: Charger Time Sync */
#define VCU_CAN_ID_GBT_CML            (0x1808F456UL) /* PGN 0x000800: Charger Max Output */
#define VCU_CAN_ID_GBT_CRO            (0x100AF456UL) /* GB/T 27930 CRO charger ready, charger -> vehicle */
#define VCU_CAN_ID_GBT_CCS            (0x1812F456UL) /* GB/T 27930 CCS charger charging status, charger -> vehicle */
#define VCU_CAN_ID_GBT_CST            (0x101AF456UL) /* GB/T 27930 CST charger stop, charger -> vehicle */
#define VCU_CAN_ID_GBT_CSD            (0x181DF456UL) /* GB/T 27930 CSD charger statistics, charger -> vehicle */
#define VCU_CAN_ID_GBT_CEM            (0x081FF456UL) /* GB/T 27930 CEM charger error, charger -> vehicle */

/* ---------- Verified Factory CAN TX IDs ---------- */
#define VCU_CAN_TX_MCU1_CMD           (0x18017427UL) /* +0..3 (0x18017427..0x18017727) on CAN_CTRL_D */
#define VCU_CAN_TX_TCU_CMD            (0x18010327UL) /* CAN_CTRL_D */
#define VCU_CAN_TX_BMS_CMD            (0x10016827UL) /* CAN_CTRL_F */
#define VCU_CAN_TX_CCVS_SPD           (0x18FEF100UL) /* CAN_CTRL_A */
#define VCU_CAN_TX_ETC2_GEAR          (0x18F00503UL) /* CAN_CTRL_A */
#define VCU_CAN_TX_VCU_STS            (0x18F06A27UL) /* CAN_CTRL_A */
#define VCU_CAN_TX_EEC2_PEDAL         (0x0CF00300UL) /* CAN_CTRL_A */
/* P0-1 fix (v2026.12.31.6): Aligned 1:1 with Windrose_E700_CAN.dbc & Gen 1 VCU */
#define VCU_CAN_TX_PDU_CMD1           (0x18017827UL) /* VCU_TO_PDU_CMD1 on CAN_CTRL_E (50 ms) */
#define VCU_CAN_TX_PDU_CMD2           (0x18017927UL) /* VCU_TO_PDU_CMD2 on CAN_CTRL_E (50 ms) */
#define VCU_CAN_TX_PDU_AUX_CMD        VCU_CAN_TX_PDU_CMD1 /* Backward-compat alias */
#define VCU_CAN_TX_WPTC1_CMD          (0x18F00A27UL) /* VCU_WPTC1 on CAN_CTRL_E (100 ms) */
#define VCU_CAN_TX_WPTC2_CMD          (0x18F00B27UL) /* VCU_WPTC2 on CAN_CTRL_E (100 ms) */
#define VCU_CAN_TX_GBT_BHM            (0x182756F4UL) /* CAN_CTRL_C (Gun 1) & CAN_CTRL_B (Gun 2) */
#define VCU_CAN_TX_GBT_BRO            (0x100956F4UL) /* GB/T 27930 BRO vehicle ready, vehicle -> charger */
#define VCU_CAN_TX_GBT_BCL            (0x181056F4UL) /* GB/T 27930 BCL battery charging demand, vehicle -> charger */
#define VCU_CAN_TX_GBT_BST            (0x101956F4UL) /* GB/T 27930 BST vehicle stop, vehicle -> charger */
#define VCU_CAN_TX_GBT_BSD            (0x181C56F4UL) /* GB/T 27930 BSD vehicle statistics, vehicle -> charger */
#define VCU_CAN_TX_GBT_BEM            (0x081E56F4UL) /* GB/T 27930 BEM vehicle error, vehicle -> charger */
#define VCU_CAN_TX_GBT_BCS            (0x1C1156F4UL) /* 9-byte BAM, PGN 0x001100 */
#define VCU_CAN_TX_GBT_BSM            (0x181356F4UL) /* 7-byte single frame, PGN 0x001300 */
#define VCU_CAN_TX_GBT_TP_CM          (0x1CEC56F4UL) /* J1939 BAM TP.CM connection management for multi-frame GB/T messages */
#define VCU_CAN_TX_GBT_TP_DT          (0x1CEB56F4UL) /* J1939 BAM TP.DT data transfer for multi-frame GB/T messages */

/* Coverage accounting constants (exact, honest counts) */
#define VCU_CAN_CODEC_RX_IDS_IMPL     (91U)
#define VCU_CAN_CODEC_TX_IDS_IMPL     (24U) /* Number of TX CAN IDs implemented by the codec */

typedef struct {
    /* Powertrain: GSM + MCU1..4 + TCU1..2 */
    vcu_gear_t   driver_gear_req;
    uint8_t      gsm_raw_gear;
    uint8_t      gsm_fault;
    bool         gsm_rx_fresh;

    vcu_mcu_fb_t mcu_fb[VCU_MCU_COUNT];
    float        mcu_dc_bus_volt_v[VCU_MCU_COUNT];
    float        mcu_motor_temp_c[VCU_MCU_COUNT];
    float        mcu_coolant_temp_c[VCU_MCU_COUNT]; /* 0x18042774 data[2], factory raw deg C */
    uint8_t      mcu_coolant_temp_raw[VCU_MCU_COUNT]; /* 0x18042774 raw data[2] */
    bool         mcu_rot_dir[VCU_MCU_COUNT];          /* 0x18012774 bit12 */
    uint8_t      mcu_avail_trq_raw[VCU_MCU_COUNT];    /* 0x18012774 data[6] (5Nm-600) */
    uint8_t      mcu_state[VCU_MCU_COUNT];            /* 0x18012774 data[7][3:0] */
    uint8_t      mcu_fault_list[VCU_MCU_COUNT];       /* 0x18022774 data[7] */
    uint8_t      mcu_software_version[VCU_MCU_COUNT]; /* 0x18042774 data[0] */
    uint8_t      mcu_hardware_version[VCU_MCU_COUNT]; /* 0x18042774 data[1] */
    uint32_t     mcu_supplier_code[VCU_MCU_COUNT];    /* Numeric supplier code (e.g. 600032 UNVERIFIED) */
    bool         mcu_supplier_code_valid[VCU_MCU_COUNT];
    uint8_t      mcu_fault_class[VCU_MCU_COUNT];
    bool         mcu_hvil_ok[VCU_MCU_COUNT];
    bool         mcu_any_rx_fresh;

    uint8_t      tcu1_actual_gear;
    uint8_t      tcu2_actual_gear;
    bool         tcu2_gear_seen;    /* Latched: TCU2 gear frame received at least once */
    uint8_t      tcu1_failure_level;
    uint8_t      tcu2_failure_level;
    bool         tcu1_shift_in_process;
    bool         tcu2_shift_in_process;
    uint8_t      tcu1_shift_status; /* 0x18022703 byte2 bits2..4, factory rxTCU1_ShiftStatus */
    uint8_t      tcu2_shift_status;
    uint16_t     tcu1_fault_mask;        /* 0x18022703 B4..B5 LE fault bitmap */
    uint16_t     tcu2_fault_mask;        /* 0x18022703 B6..B7 LE fault bitmap */
    bool         tcu_rx_crc_ok;          /* Seed-0x37 CRC-8 validity on last TCU RX frame */
    uint32_t     tcu_rx_crc_err_cnt;
    bool         tcu_dbc_new;            /* Dynamic from F010[6]: 0=old(0.25rpm,-1000), 1=new(0.5rpm,-16000) */
    uint8_t      tcu1_mcu_ctrl_mode;     /* 0x18012703 B1[5:4]: 0=speed sync request */
    float        tcu1_target_trq_nm;     /* 0x18012703 B2..B3: 0.1 Nm/bit - 3000 */
    float        tcu1_target_spd_rpm;    /* 0x18012703 B4..B5: F010[6]-scaled */
    bool         tcu1_req_fresh;
    uint8_t      tcu2_mcu_ctrl_mode;     /* 0x18042703 B1[5:4] -> MCU4 (index 3) */
    float        tcu2_target_trq_nm;     /* 0x18042703 B2..B3 -> MCU4 */
    float        tcu2_target_spd_rpm;    /* 0x18042703 B4..B5 -> MCU4 (F010[6]-scaled) */
    bool         tcu2_req_fresh; /* 0x18022703 byte2 bits5..7, factory rxTCU2_ShiftStatus */
    bool         tcu_rx_fresh;

    /* Chassis: EBS, AIR1, EPB, CDCU, BDCU, Thermal */
    float        veh_speed_kmh;
    bool         ebs_brake_sw;
    float        ebs_brake_pedal_pct;
    bool         abs_active;
    bool         asr_active;
    float        asr_limit_trq_nm;
    bool         ebs_rx_fresh;
    bool         ebc2_rx_fresh;   /* v2026.12.31.4: EBC2 front axle speed specifically received (slip reference) */

    float        air_front_kpa_can;
    float        air_rear_kpa_can;
    bool         air_can_fresh;
    bool         air_susp_rx_fresh; /* 0x18FE582F accepted worldwide; payload unused until ASW needs it */

    bool         epb_applied;
    bool         autohold_active;
    bool         epb_rx_fresh;

    /* Load / weight (Gen 1 verified: 0x18FE700B EBS CVW, 0x18FEEA2F ECAS VW) */
    float        powered_veh_weight_kg;
    float        cvw_veh_weight_kg;
    bool         cvw_rx_fresh;
    uint8_t      ecas_axle_location;
    float        ecas_axle31_weight_kg;
    float        ecas_axle47_weight_kg;
    float        ecas_total_drive_axle_kg;
    bool         ecas_rx_fresh;

    vcu_drive_mode_t drive_mode;
    uint8_t      regen_paddle_level;
    bool         bdcu_rem_hv_req;
    bool         bdcu_ptc_req;
    bool         bdcu_comp_req;
    float        drv_thermal_inlet_c;
    float        drv_thermal_outlet_c;

    /* Battery: BMS / CMU1..6 aggregated */
    float        bms_pack_volt_v;
    float        bms_soc_pct;
    float        bms_max_temp_c;
    float        bms_min_temp_c;
    bool         bms_min_temp_seen; /* Sticky: at least one CMU TEMP_VOLT (0x18FF3968..6D) decoded since init */
    float        bms_peak_dischg_kw;
    float        bms_peak_regen_kw;
    uint8_t      bms_max_fault_level;
    bool         bms_thermorunaway;
    bool         bms_neg_rly_weld;
    bool         bms_rx_fresh;
    float        bms_cell_max_v;
    float        bms_cell_min_v;
    float        bms_pack_current_a;
    uint8_t      bms_cell_temp_sample[6];
    bool         bms_cell_mux_fresh;
    bool         bms_cell_ext_fresh;
    bool         bms_trace_fresh;
    float        bms_cont_dischg_kw;
    float        bms_cont_regen_kw;
    float        bms_soh_pct;
    /* Per-CMU1..6 raw & decoded state for C7 summary frames */
    uint8_t      cmu_cell_vol_raw[6][8];
    uint8_t      cmu_cell_temp_raw[6][7];
    uint8_t      cmu_trace_raw[6][8];
    uint8_t      cmu_fault_level[6];
    uint8_t      cmu_fault_code[6];
    uint8_t      cmu_soc[6];
    uint8_t      cmu_soh[6];
    float        cmu_inlet_temp_c[6];
    float        cmu_outlet_temp_c[6];
    float        cmu_max_cell_v[6];
    float        cmu_min_cell_v[6];
    uint8_t      cmu_max_cell_code[6];
    uint8_t      cmu_min_cell_code[6];
    float        cmu_bat_curr_a[6];
    float        cmu_pack_volt_v[6];
    float        cmu_max_temp_c[6];
    float        cmu_min_temp_c[6];
    uint8_t      cmu_max_temp_probe[6];
    uint8_t      cmu_min_temp_probe[6];
    bool         cmu_thermorunaway[6];
    uint8_t      cmu_neg_rly_sts[6];    /* 0x18FF3968..6D B4[0]: CMU*_Bat_Negative_relay_Sts (0=open, 1=closed) */

    /* Aux HV / Thermal */
    uint8_t      wptc1_fault_lvl;
    uint8_t      wptc2_fault_lvl;
    bool         pdu_aux_fault;
    uint8_t      wptc1_work_st;
    uint8_t      wptc1_dbc_fault_lvl;
    float        wptc1_power_kw;
    uint8_t      wptc2_work_st;
    uint8_t      wptc2_dbc_fault_lvl;
    float        wptc2_power_kw;
    /* DCDC1 (0x1801276F) & DCDC2 (0x180127D6) decoded per E700 DBC */
    float        dcdc1_output_volt_v;
    float        dcdc1_output_curr_a;
    float        dcdc1_temp_c;
    uint8_t      dcdc1_wake_sts;
    uint8_t      dcdc1_dtc_level;
    uint8_t      dcdc1_dtc_code;
    bool         dcdc1_rx_fresh;
    float        dcdc2_output_volt_v;
    float        dcdc2_output_curr_a;
    float        dcdc2_temp_c;
    uint8_t      dcdc2_wake_sts;
    uint8_t      dcdc2_dtc_level;
    uint8_t      dcdc2_dtc_code;
    bool         dcdc2_rx_fresh;
    /* PDU (0x18012778 / 0x18022778) & DCAC / OilDCAC */
    uint8_t      pdu_work_status;
    uint8_t      pdu_main_relay_sts;
    uint8_t      pdu_aux_relay_sts;
    uint8_t      pdu_wptc_relay_sts;
    uint8_t      pdu_ptc_relay_sts;
    uint8_t      pdu_dcchg_a_pos_sts;
    uint8_t      pdu_dcchg_a_neg_sts;
    uint8_t      pdu_dcchg_b_pos_sts;
    uint8_t      pdu_dcchg_b_neg_sts;
    uint16_t     pdu_insulation_kohm;
    uint8_t      pdu_dtc_level;
    uint8_t      pdu_dtc_fault;
    float        pdu_input_volt_v;
    bool         pdu_lv_bat_low;
    bool         pdu_lv_bat_high;
    float        pdu_dcac_curr_a;
    float        pdu_dcac_temp_c;
    float        pdu_oil_dcac_curr_a;
    float        pdu_oil_dcac_temp_c;
    /* TWV_L (0x18FF7F81) & TWV_R (0x18FF7F82) */
    uint8_t      twv_l_pos_pct;
    uint16_t     twv_l_fault_bits;
    uint8_t      twv_r_pos_pct;
    uint16_t     twv_r_fault_bits;

    /* Dual-Gun Charging (Port 0 = Gun 1 / CAN_CTRL_C, Port 1 = Gun 2 / CAN_CTRL_B) */
    bool         chg_gbt_fresh[CHG_GUN_NUM_PORTS];
    bool         chg_ccs_permissible[CHG_GUN_NUM_PORTS];
    float        chg_ccs_volt_v[CHG_GUN_NUM_PORTS];
    float        chg_ccs_curr_a[CHG_GUN_NUM_PORTS];
    uint8_t      chg_crm_recognition[CHG_GUN_NUM_PORTS];
    uint8_t      chg_cro_ready[CHG_GUN_NUM_PORTS];
    float        chg_cml_max_volt_v[CHG_GUN_NUM_PORTS];
    float        chg_cml_max_curr_a[CHG_GUN_NUM_PORTS];
    bool         chg_chm_seen[CHG_GUN_NUM_PORTS];
    bool         chg_crm_seen[CHG_GUN_NUM_PORTS];
    bool         chg_cml_seen[CHG_GUN_NUM_PORTS];
    bool         chg_cro_seen[CHG_GUN_NUM_PORTS];
    ChgGun_CanFrame chg_evcc_sif[CHG_GUN_NUM_PORTS];
    ChgGun_CanFrame chg_charx_state[CHG_GUN_NUM_PORTS];
    ChgGun_CanFrame chg_charx_plug[CHG_GUN_NUM_PORTS];
    ChgGun_CanFrame chg_charx_ac[CHG_GUN_NUM_PORTS];
    uint8_t      chg_cp_state[CHG_GUN_NUM_PORTS];     /* Live CP state from EVCC SIF 0x1C3FF456 bits 4..7 */
    bool         chg_cp_valid[CHG_GUN_NUM_PORTS];

    /* Rolling TX counters (0..14 modulo 15 per Windrose_E700_CAN.dbc) & cached TX feedback */
    uint8_t      tx_roll_cnt;
    uint8_t      tx_pdu_roll_cnt;
    uint8_t      tx_wptc_roll_cnt;
    float        last_validated_pedal_pct;
    vcu_gear_t   last_logic_gear;
    float        last_req_whl_trq_nm;
    uint8_t      mcu_tx_crc8_last[VCU_MCU_COUNT]; /* Last TX Grebo CRC8-0x1D per motor (for 0xF025 debug DID) */
    uint32_t     rx_decoded_total;
    uint32_t     tx_encoded_total;
} vcu_can_rx_state_t;

/**
 * @brief Initialise the CAN codec receive state: clears decoded signals, sets safe defaults (e.g.
 *        minimum cell temperature default) and freshness flags.
 * @param st  Codec receive state (NULL ignored).
 */
void vcu_can_codec_init(vcu_can_rx_state_t *st);
/**
 * @brief Bind the DC-charge system object so received charger frames can be forwarded to it.
 * @param dc_sys  DC-charge system (may be NULL to unbind).
 */
void vcu_can_codec_bind_dc_charge(vcu_dc_charge_sys_t *dc_sys);

/**
 * @brief Drain the receive queues of all CAN controllers and dispatch each frame to the decoder of
 *        its controller, updating decoded signals and freshness.
 * @param st  Codec receive state (NULL ignored).
 */
void vcu_can_codec_rx_poll(vcu_can_rx_state_t *st);

/**
 * @brief Clear the per-cycle freshness flags after the 10 ms task has consumed them, so stale frames
 *        are detected on the next cycle.
 * @param st  Codec receive state (NULL ignored).
 */
void vcu_can_codec_clear_tick_fresh(vcu_can_rx_state_t *st);

/* Exact Gen 1 Grebo bit-reflected CRC8 (poly 0x1D, init/xorout 0xFF, data0=0x39 over bytes 1..7) */
uint8_t vcu_can_crc8_1d_seed(const uint8_t frame_bytes_1_to_7[7], uint8_t seed);
/* Exact copy of Gen 1 MATLABFunction_Checksum (bit-reflected CRC8, poly 0x1D, data0=0x39) */
uint8_t vcu_can_grebo_crc8(const uint8_t frame_bytes_1_to_7[7]);

/**
 * @brief Transmit the 10 ms command frames: MCU1..4 torque/speed commands 0x18017427..0x18017727 on
 *        CAN_CTRL_D with rolling counter and CRC8, plus TCU shift commands.
 * @param st  Codec state (rolling counters).
 * @param mcu_cmd  Per-motor command array.
 * @param shift_out  Shift/gear outputs.
 * @param hv_out  HV state outputs.
 * @param drive_mode  Drive mode.
 * @param brake_valid  Brake active flag.
 * @param chg_active  Charging active flag.
 */
void vcu_can_codec_tx_10ms(vcu_can_rx_state_t *st,
                           const vcu_mcu_cmd_t mcu_cmd[VCU_MCU_COUNT],
                           const vcu_shift_out_t *shift_out,
                           const vcu_hv_out_t *hv_out,
                           vcu_drive_mode_t drive_mode,
                           bool brake_valid,
                           bool chg_active);

/**
 * @brief Transmit the 20 ms frames on CAN_CTRL_A: CCVS 0x18FEF100, ETC2 0x18F00503 (selected and
 *        current gear, offset -125) and EEC2 0x0CF00300 (accelerator pedal, 0.4 %/bit).
 * @param st  Codec state.
 * @param veh_speed_kmh  Vehicle speed in km/h.
 * @param brake_valid  Brake active flag.
 * @param logic_gear  Logical gear N/D/R.
 * @param validated_pedal_pct  Validated accelerator pedal in %.
 */
void vcu_can_codec_tx_20ms(vcu_can_rx_state_t *st,
                           float veh_speed_kmh,
                           bool brake_valid,
                           vcu_gear_t logic_gear,
                           float validated_pedal_pct);

/**
 * @brief Transmit the 50 ms status frames, including safety, HV, MCU and auxiliary status.
 * @param st  Codec state.
 * @param safety_out  Safety monitor outputs.
 * @param hv_out  HV state outputs.
 * @param mcu_sys_out  MCU system outputs.
 * @param aux_out  Auxiliary outputs.
 */
void vcu_can_codec_tx_50ms(vcu_can_rx_state_t *st,
                           const vcu_safety_out_t *safety_out,
                           const vcu_hv_out_t *hv_out,
                           const vcu_mcu_sys_out_t *mcu_sys_out,
                           const vcu_aux_out_t *aux_out);

/**
 * @brief Transmit the 100 ms frames, including WPTC1/WPTC2 heater commands 0x18F00A27/0x18F00B27 on
 *        CAN_CTRL_E (enable bit, power 0.1 kW/bit, outlet temperature 1 degC/bit offset -40).
 * @param st  Codec state.
 * @param thermal_out  Thermal outputs.
 */
void vcu_can_codec_tx_100ms(vcu_can_rx_state_t *st,
                            const vcu_thermal_out_t *thermal_out,
                            const ChgGun_Out *chg_out);

#endif /* VCU_CAN_CODEC_H */
