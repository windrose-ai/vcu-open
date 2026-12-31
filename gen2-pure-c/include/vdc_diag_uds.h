/**
 * @file    vdc_diag_uds.h
 * @brief   UDS application bridge: session, security (factory algos), DID R/W, CAN-FD ISO-TP
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Physical request  0x18DA27F1 / response 0x18DAF127 / functional 0x18DBFFF1
 * on CAN_CTRL_A — matches factory F_Service_UDS_Init.
 *
 * Seed-key: exact copy of factory UDS_Security_Algorithm_Lvl1/Lvl2 from Service_UDS.c
 * (NOT invented). Target link may call into libECOUDS; host runs this application server.
 */
#ifndef VDC_DIAG_UDS_H
#define VDC_DIAG_UDS_H

#include "vdc_types.h"
#include "vdc_safety_mon.h"
#include "vdc_can_if.h"
#include "vdc_nvm_eeprom.h"

#define VDC_UDS_DID_VIN           (0xF190U)
#define VDC_UDS_DID_HW_VER        (0xF193U)
#define VDC_UDS_DID_SW_VER        (0xF195U)
#define VDC_UDS_DID_PART_NO       (0xF187U)
#define VDC_UDS_DID_CFG_VIN       (0xF802U) /* factory: 17-byte VIN EEPROM DID */
#define VDC_UDS_DID_CFG_WORD      VDC_UDS_DID_CFG_VIN /* legacy alias */
#define VDC_UDS_DID_F010_EOL      (0xF010U) /* 20-byte EOL / charging configuration */
#define VDC_UDS_DID_SYS_NAME      (0xF197U)
#define VDC_UDS_DID_SUPPLIER      (0xF18AU)
#define VDC_UDS_DID_BT_TRY        (0xF120U)
#define VDC_UDS_DID_BT_OK         (0xF121U)
/* Extended & Gen 2 Adaptive-HEX DIDs */
#define VDC_UDS_DID_ECU_SW_NUM    (0xF189U)
#define VDC_UDS_DID_ECU_HW_NUM    (0xF191U)
#define VDC_UDS_DID_PROG_DATE     (0xF199U)
#define VDC_UDS_DID_ODX_ID        (0xF19EU)
#define VDC_UDS_DID_ADAPT_MARKET  (0xF011U) /* 8 B: market region, speed cap, port1/2 std, policy, dual-gun */
#define VDC_UDS_DID_ADAPT_MCU     (0xF012U) /* 12 B: veh_state, inhibit, 4x(state, brand) */
#define VDC_UDS_DID_ADAPT_CHGGUN  (0xF013U) /* 8 B: per-port gun type, state, source, CP state */
#define VDC_UDS_DID_MOTOR_MASK    (0xF014U) /* 1 B R/W: explicit 4-bit per-motor active mask (bit0=M1..bit3=M4, 0x01..0x0F) */
#define VDC_UDS_DID_LIVE_HV       (0xF020U) /* 8 B: pack V (0.1V), SOC (0.5%), curr (0.1A+1000) */
#define VDC_UDS_DID_LIVE_DRIVE    (0xF021U) /* 8 B: speed (0.1km/h), gear, grade (0.1%+50), trq */
#define VDC_UDS_DID_LIVE_BMS_PWR  (0xF022U) /* 8 B: dischg kW, chg kW, limited flags */
#define VDC_UDS_DID_BUILD_META    (0xF023U) /* 16 B: compile date + adaptive HEX tag */
#define VDC_UDS_DID_NVM_HEALTH    (0xF024U) /* 4 B: NVM integrity bitmask + DTC setting + comm ctrl */
#define VDC_UDS_DID_BUILD_ID      (0xFD10U) /* 16 B read-only: Build ID (compile date + adaptive rev) */
#define VDC_UDS_DID_LIVE_DEBUG    (0xF025U)
#define VDC_UDS_DID_LIVE_LV       (0xF027U)
#define VDC_UDS_DID_MCU_BRAND     (0xF028U)
#define VDC_UDS_DID_PT_CONFIG     (0xF026U) /* 4 B R/W: raw-frame passthrough config [flags, tcu_mode, 0, 0] */ /* 16 B read-only: EP1-3 live debug (mask/QCM/spd-xchk/CRC8) */

/* Extended fault bits for adaptive / system DTCs (bits 16..23) */
#define VDC_FLT_EXT_SUPP_UNKNOWN  (1UL << 16)
#define VDC_FLT_EXT_SUPP_CONFLICT (1UL << 17)
#define VDC_FLT_EXT_SUPP_TIMEOUT  (1UL << 18)
#define VDC_FLT_EXT_CHGGUN_CONFL  (1UL << 19)
#define VDC_FLT_EXT_BMS_PWR_ZERO  (1UL << 20)
#define VDC_FLT_EXT_NVM_CRC_FAIL  (1UL << 21)
#define VDC_FLT_EXT_HILLHOLD_FAIL (1UL << 22)
#define VDC_FLT_EXT_CAN_BUSOFF    (1UL << 23)
#define VDC_FLT_EXT_SPD_PLAUS     (1UL << 24) /* EBS vs motor-derived speed plausibility fault */
#define VDC_FLT_EXT_QCM_VOLT_DIFF (1UL << 25) /* QCM_BatCompareVOverflag (single global threshold) */

/* Routine Identifiers (Service 0x31) */
#define VDC_UDS_RID_CHECK_PROG_PRECOND  (0x0201U)
#define VDC_UDS_RID_RESET_SUPP_DETECT   (0x0202U)
#define VDC_UDS_RID_SELFTEST_HVIL       (0x0203U)
#define VDC_UDS_RID_READ_CHGGUN_LIVE    (0x0204U)
#define VDC_UDS_RID_NVM_VERIFY          (0x0205U)
#define VDC_UDS_RID_WORKSHOP_HV_ON      (0x0301U)
#define VDC_UDS_RID_WORKSHOP_HV_OFF     (0x0302U)
#define VDC_UDS_RID_ERASE_MEM_STUB      (0xFF00U)
#define VDC_UDS_RID_CHECK_PROG_DEP_STUB (0xFF01U)
#define VDC_FACTORY_DTC_COUNT     (274U)
#define VDC_UDS_RID_COUNT         (18U)
#define VDC_UDS_FACTORY_SVC_COUNT (12U)
#define VDC_UDS_FACTORY_DID_COUNT (30U)
#define VDC_UDS_MAX_DTCS          (275U)
#define VDC_VIN_LEN               (17U)
#define VDC_F010_LEN              (20U)

#define VDC_UDS_REQ_PHYS_ID       (0x18DA27F1UL)
#define VDC_UDS_RESP_ID           (0x18DAF127UL)
#define VDC_UDS_REQ_FUNC_ID       (0x18DBFFF1UL)

#define VDC_UNMASKABLE_SAFETY_MASK (VDC_FLT_HVIL_OPEN | VDC_FLT_AIR_BRAKE_LOW | \
                                    VDC_FLT_BMS_CRITICAL | VDC_FLT_ISOLATION_LV3 | \
                                    VDC_FLT_PEDAL_BOTH_FAIL)

typedef enum {
    VDC_UDS_SESS_DEFAULT  = 0x01U,
    VDC_UDS_SESS_PROGRAM  = 0x02U,
    VDC_UDS_SESS_EXTENDED = 0x03U
} vdc_uds_session_t;

typedef enum {
    VDC_UDS_SEC_LOCKED = 0U,
    VDC_UDS_SEC_LEVEL1 = 1U,
    VDC_UDS_SEC_LEVEL2 = 2U
} vdc_uds_sec_level_t;

typedef struct {
    uint32_t dtc_code;
    uint32_t safety_bit;
    bool     unmaskable;
    bool     active;
    bool     confirmed;
    uint16_t occurrence_cnt;
} vdc_dtc_entry_t;

typedef struct {
    vdc_uds_session_t   session;
    vdc_uds_sec_level_t sec_level;
    uint32_t            seed_lvl1;
    uint32_t            seed_lvl2;
    bool                seed_pending_lvl1;
    bool                seed_pending_lvl2;
    uint8_t             sa_fault_cnt_lvl1;
    uint8_t             sa_fault_cnt_lvl2;
    uint32_t            sa_lockout_ms_lvl1; /* 0x27 L1 brute-force cooldown timer (ms) */
    uint32_t            sa_lockout_ms_lvl2; /* 0x27 L2 brute-force cooldown timer (ms) */
    uint32_t            s3_timeout_ms;
    uint32_t            rx_count;
    uint32_t            tx_count;
    uint32_t            neg_resp_count;
    bool                bridge_lib_linked; /* true only if libECOUDS symbols resolved at link */
    bool                dtc_setting_on;    /* 0x85 ControlDTCSetting (unmaskable safety DTCs unaffected) */
    uint8_t             comm_ctrl_mode;    /* 0x28 CommunicationControl */
    uint16_t            last_rid;          /* Last executed 0x31 RoutineControl ID */
    uint8_t             io_ctrl_pump_pct;  /* 0x2F short-term cooling pump override */
    bool                io_ctrl_pump_active;
} vdc_uds_server_t;

typedef struct {
    uint8_t  market_region;
    uint8_t  max_speed_kmh;
    uint8_t  port1_chg_std;
    uint8_t  port2_chg_std;
    uint8_t  mcu_policy;
    uint8_t  dual_gun_enable;
    uint8_t  supp_veh_state;
    uint8_t  supp_torque_inhibit;
    uint8_t  supp_motor_state[4];
    uint8_t  supp_motor_brand[4];
    uint8_t  chg_gun_type[2];
    uint8_t  chg_gun_state[2];
    uint8_t  chg_gun_source[2];
    uint8_t  chg_cp_state[2];
    float    pack_volt_v;
    float    soc_pct;
    float    pack_curr_a;
    float    veh_speed_kmh;
    uint8_t  logic_gear;
    float    grade_pct;
    float    target_trq_nm;
    float    bms_dischg_kw;
    float    bms_chg_kw;
    bool     bms_dischg_lim;
    bool     bms_regen_lim;
    bool     hvil_closed;
    bool     hv_ready;
    /* 0xF025 Live Debug fields (EP1-3 field bring-up) */
    uint8_t  motor_active_mask;
    uint8_t  eff_mot_type;
    uint8_t  mcu_online_mask;
    uint8_t  mcu_fault_mask;
    float    qcm_spread_v;
    bool     qcm_over_flag;
    float    spd_xchk_delta_kmh;
    bool     spd_xchk_fault;
    bool     hill_hold_active;
    bool     first_power_on;
    uint16_t tire_radius_mm;
    uint8_t  lt_snsr;
    uint8_t  can_threewv;
    uint8_t  mcu_tx_crc8[4];
    float    k30_volt_v;
    float    kl15_volt_v;
    bool     key_on;
    bool     lv_uv_warn;
    bool     lv_uv_severe;
    bool     dcdc_boost_active;
    bool     dcdc_boost_inhibited;
    uint8_t  lv_soc_est_pct;
    uint8_t  dcdc1_out_raw;
    uint8_t  dcdc2_out_raw;
    bool     epb_applied;
    bool     isolation_lv3_fault;
    bool     bms_critical_fault;
} vdc_uds_live_snap_t;

void vdc_diag_uds_set_live_snapshot(const vdc_uds_live_snap_t *snap);
bool vdc_diag_uds_exec_routine(uint16_t rid, uint8_t subfn, uint8_t *out_status);
bool vdc_diag_uds_exec_routine_ex(uint16_t rid, uint8_t subfn,
                                  const uint8_t *opt_data, uint16_t opt_len,
                                  uint8_t *out_resp, uint8_t *out_resp_len,
                                  uint8_t *out_nrc);
bool vdc_diag_uds_workshop_hv_request_active(void);
bool vdc_diag_uds_take_workshop_force_off(void);
void vdc_diag_uds_on_s3_timeout(void);
uint8_t vdc_diag_uds_workshop_last_nrc(void);

void vdc_diag_uds_init(void);
void vdc_diag_uds_update_dtcs_100ms(uint32_t safety_fault_mask);
bool vdc_diag_uds_read_did(uint16_t did, uint8_t *buf, uint16_t *len);
bool vdc_diag_uds_write_did(uint16_t did, const uint8_t *buf, uint16_t len);
bool vdc_diag_uds_write_did_ex(uint16_t did, const uint8_t *buf, uint16_t len, uint8_t *out_nrc);
uint8_t vdc_diag_uds_get_motor_mask_override(void);
void vdc_diag_uds_reset_motor_mask_override(void);
bool vdc_diag_uds_clear_dtcs(uint32_t current_safety_mask);
uint16_t vdc_diag_uds_get_active_dtc_count(void);
bool vdc_diag_uds_is_dtc_active(uint32_t dtc_code);
bool vdc_diag_uds_attempt_mask(uint32_t safety_bit, bool mask_enable);

/* Factory-sourced security algorithms (Service_UDS.c) */
uint32_t vdc_uds_security_algorithm_lvl1(uint32_t seed);
uint32_t vdc_uds_security_algorithm_lvl2(uint32_t seed);

/* CAN-FD UDS server: poll RX on CTRL_A, emit responses */
void vdc_diag_uds_can_poll_10ms(void);
void vdc_diag_uds_on_rx_frame(const vdc_can_frame_t *frame);
const vdc_uds_server_t *vdc_diag_uds_get_server(void);

/* Set only when nm/map proves libECOUDS symbols are in the ELF */
void vdc_diag_uds_mark_bridge_linked(bool linked);

/* Persist confirmed DTC snapshot into NVM */
bool vdc_diag_uds_persist_confirmed_dtcs(void);
uint16_t vdc_diag_uds_count_dtc_by_status(uint8_t status_mask);
uint16_t vdc_diag_uds_report_dtc_by_status(uint8_t status_mask, uint8_t *out, uint16_t max_bytes);
/* UDS 0x19 0x04 freeze-frame snapshot readback (ISO 14229-1).
 * Writes [DTC_HI, DTC_MID, DTC_LO, status, (if stored: recNo, numDids, DID/data...)] into out.
 * Returns false if DTC is unknown or record_no unsupported (NRC 0x31). */
bool vdc_diag_uds_read_dtc_snapshot(uint32_t dtc_code, uint8_t record_no, uint8_t *out, uint16_t *len);
typedef struct {
    uint8_t services_impl;
    uint8_t services_factory;
    uint8_t dids_impl;
    uint8_t dids_factory;
    uint8_t rids_impl;
    uint8_t rids_factory;
    uint16_t dtcs_table;
    uint16_t dtcs_mapped;
    uint16_t dtcs_factory;
} vdc_diag_coverage_t;
vdc_diag_coverage_t vdc_diag_uds_coverage(void);

#endif /* VDC_DIAG_UDS_H */
