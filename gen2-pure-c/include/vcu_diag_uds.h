/**
 * @file    vcu_diag_uds.h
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
#ifndef VCU_DIAG_UDS_H
#define VCU_DIAG_UDS_H

#include "vcu_types.h"
#include "vcu_safety_mon.h"
#include "vcu_can_if.h"
#include "vcu_nvm_eeprom.h"

#define VCU_UDS_DID_VIN           (0xF190U) /* DID 0xF190 vehicle identification number */
#define VCU_UDS_DID_HW_VER        (0xF193U) /* DID 0xF193 hardware version */
#define VCU_UDS_DID_SW_VER        (0xF195U) /* DID 0xF195 software version (application version) */
#define VCU_UDS_DID_PART_NO       (0xF187U) /* DID 0xF187 spare part number */
#define VCU_UDS_DID_CFG_VIN       (0xF802U) /* factory: 17-byte VIN EEPROM DID */
#define VCU_UDS_DID_CFG_WORD      VCU_UDS_DID_CFG_VIN /* legacy alias */
#define VCU_UDS_DID_F010_EOL      (0xF010U) /* 20-byte EOL / charging configuration */
#define VCU_UDS_DID_SYS_NAME      (0xF197U) /* DID 0xF197 system name */
#define VCU_UDS_DID_SUPPLIER      (0xF18AU) /* DID 0xF18A supplier identifier */
#define VCU_UDS_DID_BT_TRY        (0xF120U) /* DID 0xF120 bootloader attempt counter */
#define VCU_UDS_DID_BT_OK         (0xF121U) /* DID 0xF121 bootloader success counter */
/* Extended & Gen 2 Adaptive-HEX DIDs */
#define VCU_UDS_DID_ECU_SW_NUM    (0xF189U)
#define VCU_UDS_DID_ECU_HW_NUM    (0xF191U) /* DID 0xF191 ECU hardware number */
#define VCU_UDS_DID_PROG_DATE     (0xF199U) /* DID 0xF199 programming date */
#define VCU_UDS_DID_ODX_ID        (0xF19EU) /* DID 0xF19E ODX file identifier */
#define VCU_UDS_DID_ADAPT_MARKET  (0xF011U) /* 8 B: market region, speed cap, port1/2 std, policy, dual-gun */
#define VCU_UDS_DID_ADAPT_MCU     (0xF012U) /* 12 B: veh_state, inhibit, 4x(state, brand) */
#define VCU_UDS_DID_ADAPT_CHGGUN  (0xF013U) /* 8 B: per-port gun type, state, source, CP state */
#define VCU_UDS_DID_MOTOR_MASK    (0xF014U) /* 1 B R/W: explicit 4-bit per-motor active mask (bit0=M1..bit3=M4, 0x01..0x0F) */
#define VCU_UDS_DID_LIVE_HV       (0xF020U) /* 8 B: pack V (0.1V), SOC (0.5%), curr (0.1A+1000) */
#define VCU_UDS_DID_LIVE_DRIVE    (0xF021U) /* 8 B: speed (0.1km/h), gear, grade (0.1%+50), trq */
#define VCU_UDS_DID_LIVE_BMS_PWR  (0xF022U) /* 8 B: dischg kW, chg kW, limited flags */
#define VCU_UDS_DID_BUILD_META    (0xF023U) /* 16 B: compile date + adaptive HEX tag */
#define VCU_UDS_DID_NVM_HEALTH    (0xF024U) /* 4 B: NVM integrity bitmask + DTC setting + comm ctrl */
#define VCU_UDS_DID_BUILD_ID      (0xFD10U) /* 16 B read-only: Build ID (compile date + adaptive rev) */
#define VCU_UDS_DID_LIVE_DEBUG    (0xF025U) /* DID 0xF025 live debug: motor mask, QCM spread, speed cross-check, flags */
#define VCU_UDS_DID_LIVE_LV       (0xF027U) /* DID 0xF027 live low-voltage: K30/KL15 mV, LV flags, SOC estimate, DCDC outputs */
#define VCU_UDS_DID_MCU_BRAND     (0xF028U) /* DID 0xF028 per-motor MCU brand codes and mixed/unknown flags */
#define VCU_UDS_DID_PT_CONFIG     (0xF026U) /* 4 B R/W: raw-frame passthrough config [flags, tcu_mode, 0, 0] */ /* 16 B read-only: EP1-3 live debug (mask/QCM/spd-xchk/CRC8) */

/* Extended fault bits for adaptive / system DTCs (bits 16..23) */
#define VCU_FLT_EXT_SUPP_UNKNOWN  (1UL << 16)
#define VCU_FLT_EXT_SUPP_CONFLICT (1UL << 17) /* Extended fault: MCU supplier identification conflict */
#define VCU_FLT_EXT_SUPP_TIMEOUT  (1UL << 18) /* Extended fault: MCU supplier identification timeout */
#define VCU_FLT_EXT_CHGGUN_CONFL  (1UL << 19) /* Extended fault: charge gun standard conflict */
#define VCU_FLT_EXT_BMS_PWR_ZERO  (1UL << 20) /* Extended fault: BMS reported zero available power */
#define VCU_FLT_EXT_NVM_CRC_FAIL  (1UL << 21) /* Extended fault: NVM CRC check failed */
#define VCU_FLT_EXT_HILLHOLD_FAIL (1UL << 22) /* Extended fault: hill-hold failed */
#define VCU_FLT_EXT_CAN_BUSOFF    (1UL << 23) /* Extended fault: CAN bus-off */
#define VCU_FLT_EXT_SPD_PLAUS     (1UL << 24) /* EBS vs motor-derived speed plausibility fault */
#define VCU_FLT_EXT_QCM_VOLT_DIFF (1UL << 25) /* QCM_BatCompareVOverflag (single global threshold) */

/* Routine Identifiers (Service 0x31) */
#define VCU_UDS_RID_CHECK_PROG_PRECOND  (0x0201U)
#define VCU_UDS_RID_RESET_SUPP_DETECT   (0x0202U) /* Routine 0x0202 reset MCU supplier detection */
#define VCU_UDS_RID_SELFTEST_HVIL       (0x0203U) /* Routine 0x0203 HVIL self-test */
#define VCU_UDS_RID_READ_CHGGUN_LIVE    (0x0204U) /* Routine 0x0204 read live charge-gun state */
#define VCU_UDS_RID_NVM_VERIFY          (0x0205U) /* Routine 0x0205 verify NVM integrity */
#define VCU_UDS_RID_WORKSHOP_HV_ON      (0x0301U) /* Routine 0x0301 workshop HV on request */
#define VCU_UDS_RID_WORKSHOP_HV_OFF     (0x0302U) /* Routine 0x0302 workshop HV off request */
#define VCU_UDS_RID_ERASE_MEM_STUB      (0xFF00U) /* Routine 0xFF00 erase memory (programming stub) */
#define VCU_UDS_RID_CHECK_PROG_DEP_STUB (0xFF01U) /* Routine 0xFF01 check programming dependencies (stub) */
#define VCU_FACTORY_DTC_COUNT     (274U) /* Number of factory DTC entries */
#define VCU_UDS_RID_COUNT         (18U) /* Number of supported routine identifiers */
#define VCU_UDS_FACTORY_SVC_COUNT (12U) /* Number of factory UDS services */
#define VCU_UDS_FACTORY_DID_COUNT (30U) /* Number of factory DIDs */
#define VCU_UDS_MAX_DTCS          (275U) /* Maximum DTC records stored */
#define VCU_VIN_LEN               (17U) /* VIN length in bytes */
#define VCU_F010_LEN              (20U) /* F010 EOL configuration length in bytes */

#define VCU_UDS_REQ_PHYS_ID       (0x18DA27F1UL) /* Physical UDS request CAN ID to the VCU */
#define VCU_UDS_RESP_ID           (0x18DAF127UL) /* UDS response CAN ID from the VCU */
#define VCU_UDS_REQ_FUNC_ID       (0x18DBFFF1UL) /* Functional UDS request CAN ID */

#define VCU_UNMASKABLE_SAFETY_MASK (VCU_FLT_HVIL_OPEN | VCU_FLT_AIR_BRAKE_LOW | \
                                    VCU_FLT_BMS_CRITICAL | VCU_FLT_ISOLATION_LV3 | \
                                    VCU_FLT_PEDAL_BOTH_FAIL) /* Safety faults that cannot be masked: HVIL open, low air brake, BMS critical, isolation level 3, both pedal sensors failed */

typedef enum {
    VCU_UDS_SESS_DEFAULT  = 0x01U,
    VCU_UDS_SESS_PROGRAM  = 0x02U,
    VCU_UDS_SESS_EXTENDED = 0x03U
} vcu_uds_session_t;

typedef enum {
    VCU_UDS_SEC_LOCKED = 0U,
    VCU_UDS_SEC_LEVEL1 = 1U,
    VCU_UDS_SEC_LEVEL2 = 2U
} vcu_uds_sec_level_t;

typedef struct {
    uint32_t dtc_code;
    uint32_t safety_bit;
    bool     unmaskable;
    bool     active;
    bool     confirmed;
    uint16_t occurrence_cnt;
} vcu_dtc_entry_t;

typedef struct {
    vcu_uds_session_t   session;
    vcu_uds_sec_level_t sec_level;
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
} vcu_uds_server_t;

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
} vcu_uds_live_snap_t;

/**
 * @brief Store the live vehicle snapshot used by live DIDs and DTC snapshots.
 * @param snap  Snapshot (NULL ignored).
 */
void vcu_diag_uds_set_live_snapshot(const vcu_uds_live_snap_t *snap);
/**
 * @brief Run a routine without option data (wrapper of vcu_diag_uds_exec_routine_ex).
 * @param rid  Routine ID.
 * @param subfn  Sub-function.
 * @param out_status  Status output.
 * @return true if executed.
 */
bool vcu_diag_uds_exec_routine(uint16_t rid, uint8_t subfn, uint8_t *out_status);
/**
 * @brief Run a routine (0x31) with option data: programming checks, supplier-detect reset, HVIL
 *        self-test, charge-gun live read, NVM verify, workshop HV on/off, and the protected diagnostic
 *        bridge routines 0xF0B0/0xF0B1 (flash/write) and 0xF0B2/0xF0B3 (read-only).
 * @param rid  Routine ID.
 * @param subfn  1 start, 2 stop, 3 request results.
 * @param opt_data  Option record.
 * @param opt_len  Option length.
 * @param out_resp  Response buffer.
 * @param out_resp_len  Response length.
 * @param out_nrc  NRC on failure.
 * @return true if executed.
 */
bool vcu_diag_uds_exec_routine_ex(uint16_t rid, uint8_t subfn,
                                  const uint8_t *opt_data, uint16_t opt_len,
                                  uint8_t *out_resp, uint8_t *out_resp_len,
                                  uint8_t *out_nrc);
/**
 * @brief Return whether the workshop routine requested HV on (0x31 0x0301).
 * @return true if active.
 */
bool vcu_diag_uds_workshop_hv_request_active(void);
/**
 * @brief Return and clear the workshop HV-off request (0x31 0x0302).
 * @return true if a force-off was pending.
 */
bool vcu_diag_uds_take_workshop_force_off(void);
/**
 * @brief Handle S3 server timeout: return to the default session and lock security.
 */
void vcu_diag_uds_on_s3_timeout(void);
/**
 * @brief Return the NRC of the last workshop routine request (0 if accepted).
 * @return NRC.
 */
uint8_t vcu_diag_uds_workshop_last_nrc(void);

/**
 * @brief Initialise the UDS server: default session, security locked, load VIN/F010 from NVM image,
 *        initialise DTC table and diagnostic state.
 */
void vcu_diag_uds_init(void);
/**
 * @brief 100 ms update of the DTC table from the safety fault mask: sets active/confirmed status bits.
 * @param safety_fault_mask  Current safety fault bitmask.
 */
void vcu_diag_uds_update_dtcs_100ms(uint32_t safety_fault_mask);
/**
 * @brief Read a data identifier (0x22): VIN F190, versions F193/F195, part number F187, F010, live
 *        debug DIDs F025/F027/F028, build ID FD10 and others.
 * @param did  Data identifier.
 * @param buf  Output buffer.
 * @param len  In: buffer size; out: bytes written.
 * @return true if the DID is supported and read.
 */
bool vcu_diag_uds_read_did(uint16_t did, uint8_t *buf, uint16_t *len);
/**
 * @brief Write a data identifier without NRC output (wrapper of vcu_diag_uds_write_did_ex).
 * @param did  Data identifier.
 * @param buf  Data.
 * @param len  Length.
 * @return true if written.
 */
bool vcu_diag_uds_write_did(uint16_t did, const uint8_t *buf, uint16_t len);
/**
 * @brief Write a data identifier (0x2E): VIN F190/F802, F010 configuration, motor-mask override.
 *        VIN characters are validated; the motor mask rejects 0x00 and reserved bits and is allowed
 *        only at standstill with drive inactive. Stores to EEPROM and reports the NRC on failure.
 * @param did  Data identifier.
 * @param buf  Data to write.
 * @param len  Data length.
 * @param out_nrc  Optional output NRC on failure (may be NULL).
 * @return true if written.
 */
bool vcu_diag_uds_write_did_ex(uint16_t did, const uint8_t *buf, uint16_t len, uint8_t *out_nrc);
/**
 * @brief Return the motor-mask override written by diagnostics (0 = none).
 * @return Motor bitmask override.
 */
uint8_t vcu_diag_uds_get_motor_mask_override(void);
/**
 * @brief Clear the diagnostic motor-mask override.
 */
void vcu_diag_uds_reset_motor_mask_override(void);
/**
 * @brief Clear DTCs (0x14): clears stored DTC status except currently active safety faults.
 * @param current_safety_mask  Currently active safety faults.
 * @return true if cleared.
 */
bool vcu_diag_uds_clear_dtcs(uint32_t current_safety_mask);
/**
 * @brief Count DTCs that are currently active.
 * @return Active DTC count.
 */
uint16_t vcu_diag_uds_get_active_dtc_count(void);
/**
 * @brief Tell whether a DTC is currently active.
 * @param dtc_code  DTC code.
 * @return true if active.
 */
bool vcu_diag_uds_is_dtc_active(uint32_t dtc_code);
/**
 * @brief Enable or disable masking of one non-safety fault bit; safety bits cannot be masked.
 * @param safety_bit  Fault bit.
 * @param mask_enable  true to mask.
 * @return true if applied.
 */
bool vcu_diag_uds_attempt_mask(uint32_t safety_bit, bool mask_enable);

/* Factory-sourced security algorithms (Service_UDS.c) */
uint32_t vcu_uds_security_algorithm_lvl1(uint32_t seed);
/**
 * @brief Compute the SecurityAccess level 2 key from a seed. The production algorithm is not part of
 *        the public release; the public build uses a non-secret test stub.
 * @param seed  Seed from the ECU.
 * @return Key.
 */
uint32_t vcu_uds_security_algorithm_lvl2(uint32_t seed);

/**
 * @brief 10 ms diagnostic poll: reads diagnostic frames from the CAN interface, handles S3 session
 *        timeout and ISO-TP timeouts.
 */
void vcu_diag_uds_can_poll_10ms(void);
/**
 * @brief Handle one received diagnostic CAN/CAN-FD frame: ISO-TP single, first, consecutive and flow
 *        control frames; reassembles multi-frame requests and calls the request dispatcher.
 * @param frame  Received frame.
 */
void vcu_diag_uds_on_rx_frame(const vcu_can_frame_t *frame);
/**
 * @brief Return the UDS server state (session, security, timers).
 * @return Pointer to the server state.
 */
const vcu_uds_server_t *vcu_diag_uds_get_server(void);

/**
 * @brief Record whether the BSW UDS library bridge is linked, so the application server knows who
 *        answers diagnostic requests.
 * @param linked  true if linked.
 */
void vcu_diag_uds_mark_bridge_linked(bool linked);

/**
 * @brief Store confirmed DTCs to EEPROM (write skipped by NVM layer when unchanged).
 * @return true if stored.
 */
bool vcu_diag_uds_persist_confirmed_dtcs(void);
/**
 * @brief Count DTCs whose status matches a status mask (0x19 0x01).
 * @param status_mask  Status mask.
 * @return Count.
 */
uint16_t vcu_diag_uds_count_dtc_by_status(uint8_t status_mask);
/**
 * @brief Write DTCs matching a status mask as 4-byte records (0x19 0x02).
 * @param status_mask  Status mask.
 * @param out  Output buffer.
 * @param max_bytes  Buffer size.
 * @return Bytes written.
 */
uint16_t vcu_diag_uds_report_dtc_by_status(uint8_t status_mask, uint8_t *out, uint16_t max_bytes);
/**
 * @brief Build the DTC snapshot record (0x19 0x04): record number, 6 DIDs (speed, target torque, SOC,
 *        gear, HVIL, pack voltage) captured with the DTC.
 * @param dtc_code  DTC code.
 * @param record_no  Snapshot record number.
 * @param out  Output buffer.
 * @param len  Output length.
 * @return true if the snapshot exists.
 */
bool vcu_diag_uds_read_dtc_snapshot(uint32_t dtc_code, uint8_t record_no, uint8_t *out, uint16_t *len);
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
} vcu_diag_coverage_t;
/**
 * @brief Return diagnostic coverage counters (services, DIDs, routines implemented vs factory).
 * @return Coverage structure.
 */
vcu_diag_coverage_t vcu_diag_uds_coverage(void);

#endif /* VCU_DIAG_UDS_H */
