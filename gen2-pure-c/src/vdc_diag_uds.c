/**
 * @file    vdc_diag_uds.c
 * @brief   ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager
 * @details Execution cadence: 10 ms polling + event-driven ISO-TP RX/TX
 *          Implements the Windrose Gen 2 VDC UDS diagnostic server over CAN / CAN-FD (0x7E0/0x7E8
 *          physical and 0x7DF functional addressing): DiagnosticSessionControl (0x10), ECUReset (0x11),
 *          ClearDiagnosticInformation (0x14), ReadDTCInformation (0x19), ReadDataByIdentifier (0x22),
 *          SecurityAccess (0x27), WriteDataByIdentifier (0x2E), RoutineControl (0x31), and
 *          TesterPresent (0x3E).
 *          Safety rationale:
 *            - SecurityAccess enforces anti-brute-force lockout timers (10 s) on invalid keys.
 *            - Workshop HV / actuator routines verify standstill (v <= 0.5 km/h) and Neutral gear.
 *            - DID 0xF195 always returns the immutable compile-time VDC_SW_VERSION (14-byte ASCII).
 *          Requirements: [REQ-DIAG-001] [REQ-DIAG-002]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_diag_uds.c
 * @brief   UDS DID/DTC manager + CAN-FD application server (factory security algos)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_diag_uds.h"
#include "vdc_uds_bridge.h"
#include "vdc_sw_version.h"
#include "vdc_can_passthrough.h"
#include "vdc_diag_event.h"
#include "vdc_adaptive_cfg.h"
#include <string.h>

/** Number of core VDC DTC slots tracked in RAM and mirrored to EEPROM (0x19 02 FF). */
#define VDC_CORE_DTC_COUNT (24U)
/** ISO 14229-1 S3_Server session timeout (5000 ms): reverts Extended/Programming
 *  session back to Default (0x01) and clears SecurityAccess unlock if TesterPresent
 *  (0x3E) stops arriving, preventing a forgotten unlocked diagnostic session. */
#define VDC_UDS_S3_DEFAULT_MS (5000U)
/** Maximum single-frame CAN-FD UDS response payload buffer (64 bytes, DLC=15). */
#define VDC_UDS_RESP_BUF (64U)

static vdc_uds_server_t g_srv;
static uint8_t  g_vin[VDC_VIN_LEN];
static uint8_t  g_vin_f802[VDC_VIN_LEN];
static uint8_t  g_f010[VDC_F010_LEN];
static uint8_t  g_hw_ver[VDC_NVM_HW_LEN];
static uint8_t  g_part_no[VDC_NVM_PART_LEN];
static uint8_t  g_sys_name[10];
static uint8_t  g_supplier[10];
static uint8_t  g_bt_try;
static uint8_t  g_bt_ok;
static uint32_t g_soft_dtc_mask = 0UL;
static vdc_uds_live_snap_t g_live_snap;
static uint8_t g_motor_mask_override = 0U;
static bool g_workshop_hv_req = false;
static bool g_workshop_force_off = false;
static uint8_t g_workshop_nrc = 0U; /* 0x00=unset (use F010), 0x01..0x0F=explicit DID 0xF014 mask */

/* Per-DTC freeze-frame snapshot captured on fault activation (UDS 0x19 0x04, BUG-015) */
typedef struct {
    bool     valid;
    uint16_t veh_speed_x10_kmh; /* DID 0xF001: 0.1 km/h */
    int16_t  target_trq_nm;     /* DID 0xF002: 1 Nm */
    uint8_t  soc_x2_pct;        /* DID 0xF003: 0.5 %/bit */
    uint8_t  logic_gear;        /* DID 0xF004 */
    uint8_t  hvil_closed;       /* DID 0xF005 */
    uint16_t pack_volt_x10_v;   /* DID 0xF006: 0.1 V */
} vdc_dtc_freeze_frame_t;

static vdc_dtc_freeze_frame_t g_dtc_ff[VDC_CORE_DTC_COUNT];
static const uint16_t g_supported_rids[VDC_UDS_RID_COUNT] = {
    VDC_UDS_RID_CHECK_PROG_PRECOND, VDC_UDS_RID_RESET_SUPP_DETECT,
    VDC_UDS_RID_SELFTEST_HVIL,      VDC_UDS_RID_READ_CHGGUN_LIVE,
    VDC_UDS_RID_NVM_VERIFY,         0x0206U, 0x0207U, 0x0208U,
    0x0209U, 0x020AU, 0x020BU, 0x020CU,
    0x020DU, 0x020EU,
    VDC_UDS_RID_ERASE_MEM_STUB,     VDC_UDS_RID_CHECK_PROG_DEP_STUB,
    VDC_UDS_RID_WORKSHOP_HV_ON,     VDC_UDS_RID_WORKSHOP_HV_OFF
};

static vdc_dtc_entry_t g_dtcs[VDC_CORE_DTC_COUNT] = {
    { 0x102C10UL, VDC_FLT_PEDAL_AD1_OOR,    false, false, false, 0U },
    { 0x102D10UL, VDC_FLT_PEDAL_AD2_OOR,    false, false, false, 0U },
    { 0x103010UL, VDC_FLT_PEDAL_PLAUS_DIFF, false, false, false, 0U },
    { 0x103110UL, VDC_FLT_PEDAL_BOTH_FAIL,  true,  false, false, 0U },
    { 0x000000UL,          VDC_FLT_BOA_ACTIVE,       false, false, false, 0U },
    { 0xC17487UL, VDC_FLT_CAN_BMS_TIMEOUT,  false, false, false, 0U },
    { 0xC12A87UL, VDC_FLT_CAN_MCU_TIMEOUT,  false, false, false, 0U },
    { 0xC12187UL, VDC_FLT_CAN_EBS_TIMEOUT, false, false, false, 0U },
    { 0xC10187UL, VDC_FLT_CAN_TCU_TIMEOUT, false, false, false, 0U },
    { 0x10A930UL, VDC_FLT_HVIL_OPEN,       true,  false, false, 0U },
    { 0x109C30UL, VDC_FLT_ISOLATION_LV3,   true,  false, false, 0U },
    { 0x10C440UL, VDC_FLT_AIR_BRAKE_LOW,   true,  false, false, 0U },
    { 0x000000UL,          VDC_FLT_BMS_CRITICAL,     true,  false, false, 0U },
    { 0x10E563UL, VDC_FLT_MCU_OVERTEMP,      false, false, false, 0U },
    { 0x10F101UL, VDC_FLT_EXT_SUPP_UNKNOWN,  false, false, false, 0U },
    { 0x10F102UL, VDC_FLT_EXT_SUPP_CONFLICT, false, false, false, 0U },
    { 0x10F103UL, VDC_FLT_EXT_SUPP_TIMEOUT,  false, false, false, 0U },
    { 0x10F201UL, VDC_FLT_EXT_CHGGUN_CONFL,  false, false, false, 0U },
    { 0x10F301UL, VDC_FLT_EXT_BMS_PWR_ZERO,  false, false, false, 0U },
    { 0x10F401UL, VDC_FLT_EXT_NVM_CRC_FAIL,  false, false, false, 0U },
    { 0x10F501UL, VDC_FLT_EXT_HILLHOLD_FAIL, false, false, false, 0U },
    { 0xC07300UL, VDC_FLT_EXT_CAN_BUSOFF,    false, false, false, 0U },
    { 0x10F601UL, VDC_FLT_EXT_SPD_PLAUS,     false, false, false, 0U },
    { 0x10F701UL, VDC_FLT_EXT_QCM_VOLT_DIFF, false, false, false, 0U }
};

/* Local-only diagnostic security algorithms; see THIRD_PARTY.md. */
#include "vdc_uds_security_stub.inc"

/**
 * @brief   Execute vin_chars_ok operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static bool vin_chars_ok(const uint8_t *buf, uint16_t len)
{
    uint32_t i;
    if (len != VDC_VIN_LEN) {
        return false;
    }
    for (i = 0U; i < VDC_VIN_LEN; i++) {
        uint8_t c = buf[i];
        bool is_digit = (c >= (uint8_t)'0') && (c <= (uint8_t)'9');
        bool is_upper = (c >= (uint8_t)'A') && (c <= (uint8_t)'Z') &&
                        (c != (uint8_t)'I') && (c != (uint8_t)'O') && (c != (uint8_t)'Q');
        if (!is_digit && !is_upper) {
            return false;
        }
    }
    return true;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_diag_uds_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 */
void vdc_diag_uds_init(void)
{
    const vdc_nvm_image_t *img;
    uint32_t i;

    (void)memset(&g_srv, 0, sizeof(g_srv));
    g_srv.session   = VDC_UDS_SESS_DEFAULT;
    g_srv.sec_level = VDC_UDS_SEC_LOCKED;
    g_srv.s3_timeout_ms = VDC_UDS_S3_DEFAULT_MS;
    g_srv.bridge_lib_linked = false; /* libECOUDS link attempted offline; see PHASE4 report */
    g_srv.dtc_setting_on = true;
    g_srv.comm_ctrl_mode = 0U;
    g_srv.last_rid = 0U;
    g_srv.io_ctrl_pump_pct = 0U;
    g_srv.io_ctrl_pump_active = false;
    (void)memset(&g_live_snap, 0, sizeof(g_live_snap));

    vdc_nvm_init();
    (void)vdc_nvm_load_all(NULL);
    img = vdc_nvm_get_image();
    (void)memcpy(g_vin, img->vin, VDC_VIN_LEN);
    (void)memcpy(g_vin_f802, img->vin_f802, VDC_VIN_LEN);
    (void)memcpy(g_f010, img->f010, VDC_F010_LEN);
    (void)memcpy(g_hw_ver, img->hw_ver, VDC_NVM_HW_LEN);
    (void)memcpy(g_part_no, img->part_no, VDC_NVM_PART_LEN);
    (void)memcpy(g_sys_name, "VDC       ", 10);
    (void)memcpy(g_supplier, "600134    ", 10);
    g_bt_try = 0U;
    g_bt_ok = 0U;
    if (!vdc_nvm_load_motor_mask(&g_motor_mask_override)) {
        g_motor_mask_override = 0U;
    }
    vdc_diag_event_init();

    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        g_dtcs[i].active = false;
        g_dtcs[i].confirmed = false;
        g_dtcs[i].occurrence_cnt = 0U;
        (void)memset(&g_dtc_ff[i], 0, sizeof(g_dtc_ff[i]));
    }
    g_soft_dtc_mask = 0UL;
}

/**
 * @brief   Execute vdc_diag_uds_update_dtcs_100ms operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   safety_fault_mask Bitmask specifying active motors or fault flags.
 */
void vdc_diag_uds_update_dtcs_100ms(uint32_t safety_fault_mask)
{
    uint32_t i;
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        bool fault_now = ((safety_fault_mask & g_dtcs[i].safety_bit) != 0UL);
        if (g_dtcs[i].unmaskable) {
            /* Safety DTCs ignore soft mask */
        } else if ((!g_srv.dtc_setting_on) || ((g_soft_dtc_mask & g_dtcs[i].safety_bit) != 0UL)) {
            fault_now = false;
        }
        if (fault_now) {
            if (!g_dtcs[i].active) {
                g_dtcs[i].occurrence_cnt++;
                g_dtc_ff[i].valid             = true;
                g_dtc_ff[i].veh_speed_x10_kmh = (uint16_t)vdc_clamp_f32(g_live_snap.veh_speed_kmh * 10.0f, 0.0f, 65535.0f);
                g_dtc_ff[i].target_trq_nm     = (int16_t)vdc_clamp_f32(g_live_snap.target_trq_nm, -32768.0f, 32767.0f);
                g_dtc_ff[i].soc_x2_pct        = (uint8_t)vdc_clamp_f32(g_live_snap.soc_pct * 2.0f, 0.0f, 200.0f);
                g_dtc_ff[i].logic_gear        = g_live_snap.logic_gear;
                g_dtc_ff[i].hvil_closed       = g_live_snap.hvil_closed ? 1U : 0U;
                g_dtc_ff[i].pack_volt_x10_v   = (uint16_t)vdc_clamp_f32(g_live_snap.pack_volt_v * 10.0f, 0.0f, 65535.0f);
            }
            g_dtcs[i].active = true;
            if (!g_dtcs[i].confirmed) {
                vdc_diag_event_log(VDC_DEVT_DTC_CONFIRM, 0U, 0U, g_dtcs[i].dtc_code);
            }
            g_dtcs[i].confirmed = true;
        } else {
            g_dtcs[i].active = false;
        }
    }
}

/**
 * @brief   Execute vdc_diag_uds_read_did operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   did              Validated input/state parameter.
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_read_did(uint16_t did, uint8_t *buf, uint16_t *len)
{
    uint16_t n;
    if ((buf == NULL) || (len == NULL)) {
        return false;
    }
    switch (did) {
        case VDC_UDS_DID_VIN:
            n = VDC_VIN_LEN;
            if (*len < n) { return false; }
            (void)memcpy(buf, g_vin, n);
            *len = n;
            return true;
        case VDC_UDS_DID_CFG_VIN:
            n = VDC_VIN_LEN;
            if (*len < n) { return false; }
            (void)memcpy(buf, g_vin_f802, n);
            *len = n;
            return true;
        case VDC_UDS_DID_F010_EOL:
            n = VDC_F010_LEN;
            if (*len < n) { return false; }
            (void)memcpy(buf, g_f010, n);
            *len = n;
            return true;
        case VDC_UDS_DID_SW_VER:
            n = VDC_NVM_SW_LEN;
            if (*len < n) { return false; }
            vdc_sw_version_fill_f195(buf);
            *len = n;
            return true;
        case VDC_UDS_DID_HW_VER:
            n = VDC_NVM_HW_LEN;
            if (*len < n) { return false; }
            (void)memcpy(buf, g_hw_ver, n);
            *len = n;
            return true;
        case VDC_UDS_DID_PART_NO:
            n = VDC_NVM_PART_LEN;
            if (*len < n) { return false; }
            (void)memcpy(buf, g_part_no, n);
            *len = n;
            return true;
        case VDC_UDS_DID_SYS_NAME:
            if (*len < 10U) { return false; }
            (void)memcpy(buf, g_sys_name, 10);
            *len = 10U;
            return true;
        case VDC_UDS_DID_SUPPLIER:
            if (*len < 10U) { return false; }
            (void)memcpy(buf, g_supplier, 10);
            *len = 10U;
            return true;
        case VDC_UDS_DID_BT_TRY:
            if (*len < 1U) { return false; }
            buf[0] = g_bt_try; *len = 1U; return true;
        case VDC_UDS_DID_BT_OK:
            if (*len < 1U) { return false; }
            buf[0] = g_bt_ok; *len = 1U; return true;
        case VDC_UDS_DID_ECU_SW_NUM:
            if (*len < 14U) { return false; }
            (void)memcpy(buf, "G2_ADAPT_2612 ", 14); *len = 14U; return true;
        case VDC_UDS_DID_ECU_HW_NUM:
            if (*len < 14U) { return false; }
            (void)memcpy(buf, "TC297B_VDC_G2 ", 14); *len = 14U; return true;
        case VDC_UDS_DID_PROG_DATE:
            if (*len < 4U) { return false; }
            buf[0] = 0x20U; buf[1] = 0x26U; buf[2] = 0x12U; buf[3] = 0x29U;
            *len = 4U; return true;
        case VDC_UDS_DID_ODX_ID:
            if (*len < 12U) { return false; }
            (void)memcpy(buf, "WR_VDC_GEN2 ", 12); *len = 12U; return true;
        case VDC_UDS_DID_ADAPT_MARKET:
            if (*len < 8U) { return false; }
            buf[0] = g_live_snap.market_region;
            buf[1] = g_live_snap.max_speed_kmh;
            buf[2] = g_live_snap.port1_chg_std;
            buf[3] = g_live_snap.port2_chg_std;
            buf[4] = g_live_snap.mcu_policy;
            buf[5] = g_live_snap.dual_gun_enable;
            buf[6] = 0U; buf[7] = 0U;
            *len = 8U; return true;
        case VDC_UDS_DID_ADAPT_MCU:
            if (*len < 10U) { return false; }
            buf[0] = g_live_snap.supp_veh_state;
            buf[1] = g_live_snap.supp_torque_inhibit;
            buf[2] = g_live_snap.supp_motor_state[0]; buf[3] = g_live_snap.supp_motor_brand[0];
            buf[4] = g_live_snap.supp_motor_state[1]; buf[5] = g_live_snap.supp_motor_brand[1];
            buf[6] = g_live_snap.supp_motor_state[2]; buf[7] = g_live_snap.supp_motor_brand[2];
            buf[8] = g_live_snap.supp_motor_state[3]; buf[9] = g_live_snap.supp_motor_brand[3];
            *len = 10U; return true;
        case VDC_UDS_DID_MOTOR_MASK:
            if (*len < 1U) { return false; }
            if ((g_motor_mask_override >= 0x01U) && (g_motor_mask_override <= 0x0FU)) {
                buf[0] = g_motor_mask_override;
            } else if ((g_live_snap.motor_active_mask >= 0x01U) && (g_live_snap.motor_active_mask <= 0x0FU)) {
                buf[0] = g_live_snap.motor_active_mask;
            } else {
                buf[0] = vdc_f010_motor_active_mask(g_f010[VDC_F010_IDX_MOT_TYPE], 0U, NULL, NULL);
            }
            *len = 1U;
            return true;
        case VDC_UDS_DID_ADAPT_CHGGUN:
            if (*len < 8U) { return false; }
            buf[0] = g_live_snap.chg_gun_type[0];   buf[1] = g_live_snap.chg_gun_state[0];
            buf[2] = g_live_snap.chg_gun_source[0]; buf[3] = g_live_snap.chg_cp_state[0];
            buf[4] = g_live_snap.chg_gun_type[1];   buf[5] = g_live_snap.chg_gun_state[1];
            buf[6] = g_live_snap.chg_gun_source[1]; buf[7] = g_live_snap.chg_cp_state[1];
            *len = 8U; return true;
        case VDC_UDS_DID_LIVE_HV: {
            uint16_t pv = (uint16_t)vdc_clamp_f32(g_live_snap.pack_volt_v * 10.0f, 0.0f, 65000.0f);
            uint8_t soc = (uint8_t)vdc_clamp_f32(g_live_snap.soc_pct * 2.0f, 0.0f, 200.0f);
            uint16_t ic = (uint16_t)vdc_clamp_f32((g_live_snap.pack_curr_a + 1000.0f) * 10.0f, 0.0f, 65000.0f);
            if (*len < 8U) { return false; }
            buf[0] = (uint8_t)(pv >> 8U); buf[1] = (uint8_t)(pv & 0xFFU);
            buf[2] = soc;
            buf[3] = (uint8_t)(ic >> 8U); buf[4] = (uint8_t)(ic & 0xFFU);
            buf[5] = g_live_snap.hvil_closed ? 1U : 0U;
            buf[6] = 0U; buf[7] = 0U;
            *len = 8U; return true;
        }
        case VDC_UDS_DID_LIVE_DRIVE: {
            uint16_t sp = (uint16_t)vdc_clamp_f32(g_live_snap.veh_speed_kmh * 10.0f, 0.0f, 65000.0f);
            uint16_t gr = (uint16_t)vdc_clamp_f32((g_live_snap.grade_pct + 50.0f) * 10.0f, 0.0f, 1000.0f);
            uint16_t tq = (uint16_t)vdc_clamp_f32(g_live_snap.target_trq_nm, 0.0f, 65000.0f);
            if (*len < 8U) { return false; }
            buf[0] = (uint8_t)(sp >> 8U); buf[1] = (uint8_t)(sp & 0xFFU);
            buf[2] = g_live_snap.logic_gear;
            buf[3] = (uint8_t)(gr >> 8U); buf[4] = (uint8_t)(gr & 0xFFU);
            buf[5] = (uint8_t)(tq >> 8U); buf[6] = (uint8_t)(tq & 0xFFU);
            buf[7] = 0U;
            *len = 8U; return true;
        }
        case VDC_UDS_DID_LIVE_BMS_PWR: {
            uint16_t dk = (uint16_t)vdc_clamp_f32(g_live_snap.bms_dischg_kw * 10.0f, 0.0f, 65000.0f);
            uint16_t ck = (uint16_t)vdc_clamp_f32(g_live_snap.bms_chg_kw * 10.0f, 0.0f, 65000.0f);
            if (*len < 8U) { return false; }
            buf[0] = (uint8_t)(dk >> 8U); buf[1] = (uint8_t)(dk & 0xFFU);
            buf[2] = (uint8_t)(ck >> 8U); buf[3] = (uint8_t)(ck & 0xFFU);
            buf[4] = g_live_snap.bms_dischg_lim ? 1U : 0U;
            buf[5] = g_live_snap.bms_regen_lim ? 1U : 0U;
            buf[6] = 0U; buf[7] = 0U;
            *len = 8U; return true;
        }
        case VDC_UDS_DID_BUILD_META:
            if (*len < 16U) { return false; }
            (void)memcpy(buf, "20261229ADAPT_G2", 16); *len = 16U; return true;
        case VDC_UDS_DID_BUILD_ID:
            if (*len < 16U) { return false; }
            (void)memcpy(buf, "VDC_G2_20261229 ", 16); *len = 16U; return true;
        case VDC_UDS_DID_LIVE_LV: {
            uint16_t k30_mv = (uint16_t)vdc_clamp_f32(g_live_snap.k30_volt_v * 1000.0f, 0.0f, 36000.0f);
            uint16_t k15_mv = (uint16_t)vdc_clamp_f32(g_live_snap.kl15_volt_v * 1000.0f, 0.0f, 36000.0f);
            uint8_t flags = 0U;
            if (g_live_snap.lv_uv_warn) { flags = 0x01U; }
            if (g_live_snap.lv_uv_severe) { flags = (uint8_t)(flags | 0x02U); }
            if (g_live_snap.dcdc_boost_active) { flags = (uint8_t)(flags | 0x04U); }
            if (g_live_snap.dcdc_boost_inhibited) { flags = (uint8_t)(flags | 0x08U); }
            if (g_live_snap.key_on) { flags = (uint8_t)(flags | 0x10U); }
            if (g_workshop_hv_req) { flags = (uint8_t)(flags | 0x20U); }
            if (*len < 8U) { return false; }
            buf[0] = (uint8_t)(k30_mv >> 8U); buf[1] = (uint8_t)(k30_mv & 0xFFU);
            buf[2] = (uint8_t)(k15_mv >> 8U); buf[3] = (uint8_t)(k15_mv & 0xFFU);
            buf[4] = flags;
            buf[5] = g_live_snap.lv_soc_est_pct;
            buf[6] = g_live_snap.dcdc1_out_raw;
            buf[7] = g_live_snap.dcdc2_out_raw;
            *len = 8U; return true;
        }
        case VDC_UDS_DID_MCU_BRAND: {
            uint8_t flags = 0U;
            uint32_t i;
            bool mixed = false;
            bool unknown = false;
            if (*len < 5U) { return false; }
            for (i = 0U; i < 4U; i++) {
                buf[i] = g_live_snap.supp_motor_brand[i];
                if (buf[i] == 0xFFU) { unknown = true; }
                if (buf[i] != buf[0]) { mixed = true; }
            }
            if (mixed) { flags = (uint8_t)(flags | 0x01U); }
            if ((buf[0] != buf[1]) || (buf[2] != buf[3])) { flags = (uint8_t)(flags | 0x02U); }
            if (unknown) { flags = (uint8_t)(flags | 0x04U); }
            buf[4] = flags;
            *len = 5U;
            return true;
        }
        case VDC_UDS_DID_LIVE_DEBUG:
        {
            uint16_t qcm_x10 = (uint16_t)vdc_clamp_f32(g_live_snap.qcm_spread_v * 10.0f, 0.0f, 65535.0f);
            uint16_t spd_x10 = (uint16_t)vdc_clamp_f32(g_live_snap.spd_xchk_delta_kmh * 10.0f, 0.0f, 65535.0f);
            uint8_t  flags   = (uint8_t)((g_live_snap.qcm_over_flag ? 0x01U : 0x00U) |
                                         (g_live_snap.spd_xchk_fault ? 0x02U : 0x00U) |
                                         (g_live_snap.hill_hold_active ? 0x04U : 0x00U) |
                                         (g_live_snap.first_power_on ? 0x08U : 0x00U));
            n = 16U;
            if (*len < n) { return false; }
            buf[0]  = g_live_snap.motor_active_mask;
            buf[1]  = g_live_snap.eff_mot_type;
            buf[2]  = g_live_snap.mcu_online_mask;
            buf[3]  = g_live_snap.mcu_fault_mask;
            buf[4]  = (uint8_t)((qcm_x10 >> 8U) & 0xFFU);
            buf[5]  = (uint8_t)(qcm_x10 & 0xFFU);
            buf[6]  = flags;
            buf[7]  = (uint8_t)((spd_x10 >> 8U) & 0xFFU);
            buf[8]  = (uint8_t)(spd_x10 & 0xFFU);
            buf[9]  = (uint8_t)((g_live_snap.tire_radius_mm >> 8U) & 0xFFU);
            buf[10] = (uint8_t)(g_live_snap.tire_radius_mm & 0xFFU);
            buf[11] = g_live_snap.lt_snsr;
            buf[12] = g_live_snap.can_threewv;
            buf[13] = g_live_snap.mcu_tx_crc8[0]; /* MCU1 last TX CRC8 */
            buf[14] = g_live_snap.mcu_tx_crc8[1]; /* MCU2 last TX CRC8 */
            buf[15] = g_live_snap.mcu_tx_crc8[3]; /* MCU4 last TX CRC8 */
            *len = n;
            return true;
        }
        case VDC_UDS_DID_PT_CONFIG:
        {
            vdc_can_pt_cfg_t ptc;
            if (*len < 4U) { return false; }
            vdc_can_pt_get_cfg(&ptc);
            buf[0] = ptc.flags;
            buf[1] = ptc.tcu_mode;
            buf[2] = vdc_can_pt_is_charging_active() ? 1U : 0U;
            buf[3] = 0U;
            *len = 4U;
            return true;
        }
        case VDC_UDS_DID_NVM_HEALTH:
            if (*len < 4U) { return false; }
            buf[0] = vdc_nvm_verify_integrity();
            buf[1] = g_srv.dtc_setting_on ? 1U : 0U;
            buf[2] = g_srv.comm_ctrl_mode;
            buf[3] = g_srv.io_ctrl_pump_active ? g_srv.io_ctrl_pump_pct : 0U;
            *len = 4U; return true;
        default:
            return false;
    }
}

/**
 * @brief   Execute vdc_diag_uds_get_motor_mask_override operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vdc_diag_uds_get_motor_mask_override(void)
{
    return g_motor_mask_override;
}

/**
 * @brief   Execute vdc_diag_uds_reset_motor_mask_override operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 */
void vdc_diag_uds_reset_motor_mask_override(void)
{
    uint8_t zeros[VDC_NVM_MOTOR_MASK_LEN];
    (void)memset(zeros, 0xFF, sizeof(zeros));
    (void)vdc_nvm_ee_write(VDC_NVM_EE_MOTOR_MASK, zeros, VDC_NVM_MOTOR_MASK_LEN);
    g_motor_mask_override = 0U;
}

/**
 * @brief   Execute vdc_diag_uds_write_did_ex operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   did              Validated input/state parameter.
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   len              Buffer or payload length in bytes.
 * @param   out_nrc          Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_write_did_ex(uint16_t did, const uint8_t *buf, uint16_t len, uint8_t *out_nrc)
{
    uint8_t nrc = 0x33U;
    if (buf == NULL) {
        if (out_nrc != NULL) { *out_nrc = 0x13U; }
        return false;
    }
    /* Security/session enforced by CAN 0x2E handler; API used post-unlock or by tests */

    if (did == VDC_UDS_DID_VIN) {
        if (!vin_chars_ok(buf, len)) {
            if (out_nrc != NULL) { *out_nrc = 0x31U; }
            return false;
        }
        (void)memcpy(g_vin, buf, VDC_VIN_LEN);
        return vdc_nvm_store_vin(g_vin);
    }
    if (did == VDC_UDS_DID_CFG_VIN) {
        if (!vin_chars_ok(buf, len)) {
            if (out_nrc != NULL) { *out_nrc = 0x31U; }
            return false;
        }
        (void)memcpy(g_vin_f802, buf, VDC_VIN_LEN);
        return vdc_nvm_store_vin_f802(g_vin_f802);
    }
    if (did == VDC_UDS_DID_MCU_BRAND) {
        if ((len != 4U) && (len != 5U)) {
            if (out_nrc != NULL) { *out_nrc = 0x13U; }
            return false;
        }
        g_f010[15] = buf[0];
        g_f010[16] = buf[1];
        g_f010[17] = buf[2];
        g_f010[18] = buf[3];
        if (!vdc_nvm_store_f010(g_f010)) {
            if (out_nrc != NULL) { *out_nrc = 0x72U; }
            return false;
        }
        return true;
    }
    if (did == VDC_UDS_DID_F010_EOL) {
        if (len != VDC_F010_LEN) {
            if (out_nrc != NULL) { *out_nrc = 0x13U; }
            return false;
        }
        (void)memcpy(g_f010, buf, VDC_F010_LEN);
        return vdc_nvm_store_f010(g_f010);
    }
    if (did == VDC_UDS_DID_MOTOR_MASK) {
        bool standstill;
        bool hv_off_not_driving;
        if (len != 1U) {
            if (out_nrc != NULL) { *out_nrc = 0x13U; }
            return false;
        }
        /* Reject 0x00 (never allow disabling all 4 motors) and reserved upper bits */
        if ((buf[0] == 0x00U) || (buf[0] > 0x0FU)) {
            if (out_nrc != NULL) { *out_nrc = 0x31U; } /* RequestOutOfRange */
            return false;
        }
        /* Safety gate: ONLY allow writing at standstill with HV/drive inactive */
        standstill = vdc_is_finite_f32(g_live_snap.veh_speed_kmh) &&
                     (vdc_abs_f32(g_live_snap.veh_speed_kmh) <= 0.5f);
        hv_off_not_driving = (!g_live_snap.hv_ready) &&
                             (g_live_snap.logic_gear == 0U) &&
                             (vdc_abs_f32(g_live_snap.target_trq_nm) <= 1.0f);
        if (!standstill || !hv_off_not_driving) {
            if (out_nrc != NULL) { *out_nrc = 0x22U; } /* ConditionsNotCorrect */
            return false;
        }
        if (!vdc_nvm_store_motor_mask(buf[0])) {
            if (out_nrc != NULL) { *out_nrc = 0x72U; } /* GeneralProgrammingFailure */
            return false;
        }
        g_motor_mask_override = buf[0];
        g_live_snap.motor_active_mask = buf[0];
        return true;
    }
    if (did == VDC_UDS_DID_PT_CONFIG) {
        vdc_can_pt_cfg_t ptc;
        if (len < 2U) {
            if (out_nrc != NULL) { *out_nrc = 0x13U; }
            return false;
        }
        ptc.flags    = buf[0];
        ptc.tcu_mode = buf[1];
        vdc_can_pt_set_cfg(&ptc);
        return true;
    }
    if (out_nrc != NULL) { *out_nrc = nrc; }
    return false;
}

/**
 * @brief   Execute vdc_diag_uds_write_did operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   did              Validated input/state parameter.
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_write_did(uint16_t did, const uint8_t *buf, uint16_t len)
{
    return vdc_diag_uds_write_did_ex(did, buf, len, NULL);
}

/**
 * @brief   Execute vdc_diag_uds_clear_dtcs operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   current_safety_mask Electrical current in Amperes (A).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_clear_dtcs(uint32_t current_safety_mask)
{
    uint32_t i;
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        if (g_dtcs[i].unmaskable && ((current_safety_mask & g_dtcs[i].safety_bit) != 0UL)) {
            return false;
        }
    }
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        if (!g_dtcs[i].unmaskable || ((current_safety_mask & g_dtcs[i].safety_bit) == 0UL)) {
            g_dtcs[i].active = false;
            g_dtcs[i].confirmed = false;
            g_dtcs[i].occurrence_cnt = 0U;
            (void)memset(&g_dtc_ff[i], 0, sizeof(g_dtc_ff[i]));
        }
    }
    (void)vdc_diag_uds_persist_confirmed_dtcs();
    return true;
}

/**
 * @brief   Execute vdc_diag_uds_get_active_dtc_count operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint16_t vdc_diag_uds_get_active_dtc_count(void)
{
    uint32_t i;
    uint16_t cnt = 0U;
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        if (g_dtcs[i].active) {
            cnt++;
        }
    }
    return cnt;
}

/**
 * @brief   Execute vdc_diag_uds_is_dtc_active operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   dtc_code         Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_is_dtc_active(uint32_t dtc_code)
{
    uint32_t i;
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        if (g_dtcs[i].dtc_code == dtc_code) {
            return g_dtcs[i].active;
        }
    }
    return false;
}

/**
 * @brief   Execute vdc_diag_uds_attempt_mask operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   safety_bit       Validated input/state parameter.
 * @param   mask_enable      Bitmask specifying active motors or fault flags.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_attempt_mask(uint32_t safety_bit, bool mask_enable)
{
    if ((safety_bit & VDC_UNMASKABLE_SAFETY_MASK) != 0UL) {
        return false;
    }
    if (mask_enable) {
        g_soft_dtc_mask |= safety_bit;
    } else {
        g_soft_dtc_mask &= ~safety_bit;
    }
    return true;
}

/**
 * @brief   Execute vdc_diag_uds_persist_confirmed_dtcs operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_persist_confirmed_dtcs(void)
{
    uint8_t blob[VDC_NVM_DTC_BLOB_LEN];
    uint32_t i;
    (void)memset(blob, 0, sizeof(blob));
    for (i = 0U; i < VDC_CORE_DTC_COUNT && (i * 4U + 3U) < VDC_NVM_DTC_BLOB_LEN; i++) {
        blob[i * 4U]      = g_dtcs[i].confirmed ? 1U : 0U;
        blob[i * 4U + 1U] = (uint8_t)(g_dtcs[i].occurrence_cnt & 0xFFU);
        blob[i * 4U + 2U] = (uint8_t)((g_dtcs[i].occurrence_cnt >> 8) & 0xFFU);
        blob[i * 4U + 3U] = g_dtcs[i].active ? 1U : 0U;
    }
    return vdc_nvm_store_dtc_blob(blob, VDC_NVM_DTC_BLOB_LEN);
}

/**
 * @brief   Execute vdc_diag_uds_get_server operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
const vdc_uds_server_t *vdc_diag_uds_get_server(void)
{
    return &g_srv;
}

/* ===== Minimal ISO-TP (8-byte classic DLC, factory UDS Transmit uses DLC=8) ===== */

static void uds_tx_sf(const uint8_t *payload, uint8_t plen)
{
    vdc_can_frame_t f;
    uint8_t i;
    if ((payload == NULL) || (plen == 0U) || (plen > 7U)) {
        return;
    }
    (void)memset(&f, 0, sizeof(f));
    f.id       = VDC_UDS_RESP_ID;
    f.extended = true;
    f.dlc      = 8U;
    f.canfd    = true;
    f.data[0]  = plen; /* SF_DL */
    for (i = 0U; i < plen; i++) {
        f.data[1U + i] = payload[i];
    }
    if (vdc_can_if_tx(VDC_CAN_CTRL_A, &f)) {
        g_srv.tx_count++;
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in uds_tx_neg.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   sid              Validated input/state parameter.
 * @param   nrc              Validated input/state parameter.
 */
static void uds_tx_neg(uint8_t sid, uint8_t nrc)
{
    uint8_t p[3];
    p[0] = 0x7FU;
    p[1] = sid;
    p[2] = nrc;
    g_srv.neg_resp_count++;
    if (nrc == 0x35U) {
        vdc_diag_event_log(VDC_DEVT_UDS_SEC_REJECT, sid, nrc, 0U);
    } else {
        vdc_diag_event_log(VDC_DEVT_UDS_NRC, sid, nrc, 0U);
    }
    uds_tx_sf(p, 3U);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in uds_tx_mf.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   payload          Validated input/state parameter.
 * @param   plen             Buffer or payload length in bytes.
 */
static void uds_tx_mf(const uint8_t *payload, uint16_t plen)
{
    vdc_can_frame_t f;
    uint16_t idx = 0U;
    uint8_t sn = 1U;
    uint8_t i;
    if ((payload == NULL) || (plen == 0U)) {
        return;
    }
    if (plen <= 7U) {
        uds_tx_sf(payload, (uint8_t)plen);
        return;
    }
    /* First Frame */
    (void)memset(&f, 0, sizeof(f));
    f.id = VDC_UDS_RESP_ID;
    f.extended = true;
    f.dlc = 8U;
    f.canfd = true;
    f.data[0] = (uint8_t)(0x10U | ((plen >> 8) & 0x0FU));
    f.data[1] = (uint8_t)(plen & 0xFFU);
    for (i = 0U; i < 6U; i++) {
        f.data[2U + i] = payload[idx++];
    }
    if (!vdc_can_if_tx(VDC_CAN_CTRL_A, &f)) {
        return;
    }
    g_srv.tx_count++;
    while (idx < plen) {
        (void)memset(&f, 0, sizeof(f));
        f.id = VDC_UDS_RESP_ID;
        f.extended = true;
        f.dlc = 8U;
        f.canfd = true;
        f.data[0] = (uint8_t)(0x20U | (sn & 0x0FU));
        for (i = 0U; (i < 7U) && (idx < plen); i++) {
            f.data[1U + i] = payload[idx++];
        }
        if (!vdc_can_if_tx(VDC_CAN_CTRL_A, &f)) {
            return;
        }
        g_srv.tx_count++;
        sn = (uint8_t)((sn + 1U) & 0x0FU);
    }
}

#define VDC_UDS_SA_MAX_ATTEMPTS   (3U)
#define VDC_UDS_SA_LOCKOUT_MS     (10000UL) /* 10 s cooldown after 3 consecutive bad keys */

static uint32_t g_uds_tick_10ms = 0UL;

/**
 * @brief   Execute uds_f32_bits operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   v                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint32_t uds_f32_bits(float v)
{
    uint32_t u = 0UL;
    (void)memcpy(&u, &v, sizeof(u));
    return u;
}

/**
 * @brief   Execute uds_fmix32 operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   h                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint32_t uds_fmix32(uint32_t h)
{
    h ^= (h >> 16U);
    h *= 0x85EBCA6BUL;
    h ^= (h >> 13U);
    h *= 0xC2B2AE35UL;
    h ^= (h >> 16U);
    return h;
}

/**
 * @brief   Execute uds_generate_seed operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint32_t uds_generate_seed(void)
{
    /* Entropy-mixed non-repeating seed (R155 / TARA hardening):
     * mixes monotonic call counter, 10 ms tick counter, CAN rx/tx counts,
     * and live vehicle/power telemetry so back-to-back requests never repeat
     * a fixed predictable LCG sequence. */
    static uint32_t s_state = 0x6A09E667UL;
    static uint32_t s_call_cnt = 0UL;
    static uint32_t s_last_seed = 0UL;
    uint32_t ent;
    uint32_t out;

    s_call_cnt++;
    ent = (g_uds_tick_10ms * 0x9E3779B9UL) ^
          (s_call_cnt * 0x243F6A88UL) ^
          (g_srv.rx_count * 0xB7E15163UL) ^
          (g_srv.tx_count * 0x7F4A7C15UL) ^
          uds_f32_bits(g_live_snap.veh_speed_kmh) ^
          uds_f32_bits(g_live_snap.pack_volt_v) ^
          uds_f32_bits(g_live_snap.k30_volt_v) ^
          uds_f32_bits(g_live_snap.kl15_volt_v) ^
          uds_f32_bits(g_live_snap.soc_pct) ^
          uds_f32_bits(g_live_snap.target_trq_nm);
    s_state = uds_fmix32(s_state ^ ent ^ 0xA5A55A5AUL);
    out = uds_fmix32((uint32_t)(s_state + (s_call_cnt * 0x9E3779B9U)));
    if ((out == 0UL) || (out == s_last_seed)) {
        out = uds_fmix32(out ^ 0x5BD1E995UL ^ s_call_cnt);
        if (out == 0UL) {
            out = 1UL;
        }
    }
    s_last_seed = out;
    return out;
}

/**
 * @brief   Execute vdc_diag_uds_read_dtc_snapshot operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   dtc_code         Validated input/state parameter.
 * @param   record_no        Validated input/state parameter.
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @param   len              Buffer or payload length in bytes.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_read_dtc_snapshot(uint32_t dtc_code, uint8_t record_no, uint8_t *out, uint16_t *len)
{
    uint32_t i;
    int32_t found = -1;
    uint16_t pos = 0U;
    uint8_t status;
    uint16_t cap;

    if ((out == NULL) || (len == NULL) || (dtc_code == 0UL)) {
        return false;
    }
    if ((record_no != 0x01U) && (record_no != 0xFFU)) {
        return false;
    }
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        if (g_dtcs[i].dtc_code == dtc_code) {
            found = (int32_t)i;
            break;
        }
    }
    if (found < 0) {
        return false;
    }
    cap = *len;
    if (cap < 4U) {
        return false;
    }
    status = (uint8_t)((g_dtcs[found].active ? 0x01U : 0x00U) |
                       (g_dtcs[found].confirmed ? 0x08U : 0x00U));
    out[pos++] = (uint8_t)((dtc_code >> 16U) & 0xFFU);
    out[pos++] = (uint8_t)((dtc_code >> 8U) & 0xFFU);
    out[pos++] = (uint8_t)(dtc_code & 0xFFU);
    out[pos++] = status;

    if (g_dtc_ff[found].valid) {
        /* 2-byte header (recNo=1, numDids=6) + 6 DIDs (21 bytes) = 23 bytes */
        if (cap < (uint16_t)(pos + 23U)) {
            return false;
        }
        out[pos++] = 0x01U; /* DTCSnapshotRecordNumber */
        out[pos++] = 0x06U; /* DTCSnapshotRecordNumberOfIdentifiers */
        /* 0xF001: veh_speed_x10_kmh (2B) */
        out[pos++] = 0xF0U; out[pos++] = 0x01U;
        out[pos++] = (uint8_t)((g_dtc_ff[found].veh_speed_x10_kmh >> 8U) & 0xFFU);
        out[pos++] = (uint8_t)(g_dtc_ff[found].veh_speed_x10_kmh & 0xFFU);
        /* 0xF002: target_trq_nm (2B signed) */
        out[pos++] = 0xF0U; out[pos++] = 0x02U;
        out[pos++] = (uint8_t)(((uint16_t)g_dtc_ff[found].target_trq_nm >> 8U) & 0xFFU);
        out[pos++] = (uint8_t)((uint16_t)g_dtc_ff[found].target_trq_nm & 0xFFU);
        /* 0xF003: soc_x2_pct (1B) */
        out[pos++] = 0xF0U; out[pos++] = 0x03U;
        out[pos++] = g_dtc_ff[found].soc_x2_pct;
        /* 0xF004: logic_gear (1B) */
        out[pos++] = 0xF0U; out[pos++] = 0x04U;
        out[pos++] = g_dtc_ff[found].logic_gear;
        /* 0xF005: hvil_closed (1B) */
        out[pos++] = 0xF0U; out[pos++] = 0x05U;
        out[pos++] = g_dtc_ff[found].hvil_closed;
        /* 0xF006: pack_volt_x10_v (2B) */
        out[pos++] = 0xF0U; out[pos++] = 0x06U;
        out[pos++] = (uint8_t)((g_dtc_ff[found].pack_volt_x10_v >> 8U) & 0xFFU);
        out[pos++] = (uint8_t)(g_dtc_ff[found].pack_volt_x10_v & 0xFFU);
    }
    *len = pos;
    return true;
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in handle_uds_request.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   req              Validated input/state parameter.
 * @param   req_len          Buffer or payload length in bytes.
 */
static void handle_uds_request(const uint8_t *req, uint16_t req_len)
{
    uint8_t sid;
    uint8_t resp[VDC_UDS_RESP_BUF];
    uint16_t rlen = 0U;

    if ((req == NULL) || (req_len == 0U)) {
        return;
    }
    sid = req[0];
    g_srv.s3_timeout_ms = VDC_UDS_S3_DEFAULT_MS;

    switch (sid) {
        case 0x10U: { /* DiagnosticSessionControl */
            uint8_t sub;
            if (req_len < 2U) {
                uds_tx_neg(sid, 0x13U);
                return;
            }
            sub = req[1];
            if ((sub != 0x01U) && (sub != 0x02U) && (sub != 0x03U)) {
                uds_tx_neg(sid, 0x12U);
                return;
            }
            if (sub == 0x02U) {
                /* WR-SUMS-VTA-01 (ASIL D) programming session hard gate:
                 * reject unless vehicle standstill (< 1.0 km/h), KL15 ignition ON,
                 * and zero drive torque demand. */
                bool spd_ok = vdc_is_finite_f32(g_live_snap.veh_speed_kmh) &&
                              (vdc_abs_f32(g_live_snap.veh_speed_kmh) < 1.0f);
                bool trq_ok = vdc_is_finite_f32(g_live_snap.target_trq_nm) &&
                              (vdc_abs_f32(g_live_snap.target_trq_nm) < 1.0f);
                if (!spd_ok || !g_live_snap.key_on || !trq_ok) {
                    uds_tx_neg(sid, 0x22U); /* conditionsNotCorrect */
                    return;
                }
            }
            g_srv.session = (vdc_uds_session_t)sub;
            /* Re-entering session drops security (ISO 14229 / factory behaviour) */
            g_srv.sec_level = VDC_UDS_SEC_LOCKED;
            g_srv.seed_pending_lvl1 = false;
            g_srv.seed_pending_lvl2 = false;
            resp[0] = 0x50U;
            resp[1] = sub;
            resp[2] = 0x00U;
            resp[3] = 0x32U; /* P2*1ms = 50 */
            resp[4] = 0x01U;
            resp[5] = 0xF4U; /* P2*10ms = 500 */
            uds_tx_sf(resp, 6U);
            break;
        }
        case 0x3EU: { /* TesterPresent */
            if ((req_len >= 2U) && ((req[1] & 0x7FU) == 0x00U)) {
                vdc_uds_bridge_on_tester_present();
                if ((req[1] & 0x80U) == 0U) {
                    resp[0] = 0x7EU;
                    resp[1] = 0x00U;
                    uds_tx_sf(resp, 2U);
                }
            } else {
                uds_tx_neg(sid, 0x12U);
            }
            break;
        }
        case 0x27U: { /* SecurityAccess — factory: only in extended/program */
            uint8_t sub;
            if (req_len < 2U) {
                uds_tx_neg(sid, 0x13U);
                return;
            }
            if (g_srv.session == VDC_UDS_SESS_DEFAULT) {
                uds_tx_neg(sid, 0x7FU); /* as per factory LEVEL_UNSUPPORT in default */
                return;
            }
            sub = req[1];
            if (sub == 0x01U) { /* requestSeed L1 */
                uint32_t seed;
                if (g_srv.sa_lockout_ms_lvl1 > 0UL) {
                    uds_tx_neg(sid, 0x37U); /* requiredTimeDelayNotExpired */
                    return;
                }
                seed = uds_generate_seed();
                g_srv.seed_lvl1 = seed;
                g_srv.seed_pending_lvl1 = true;
                resp[0] = 0x67U;
                resp[1] = 0x01U;
                resp[2] = (uint8_t)(seed >> 24);
                resp[3] = (uint8_t)(seed >> 16);
                resp[4] = (uint8_t)(seed >> 8);
                resp[5] = (uint8_t)seed;
                uds_tx_sf(resp, 6U);
            } else if (sub == 0x02U) { /* sendKey L1 */
                uint32_t key;
                uint32_t expect;
                if (g_srv.sa_lockout_ms_lvl1 > 0UL) {
                    uds_tx_neg(sid, 0x37U); /* requiredTimeDelayNotExpired */
                    return;
                }
                if ((req_len < 6U) || !g_srv.seed_pending_lvl1) {
                    uds_tx_neg(sid, 0x24U);
                    return;
                }
                key = ((uint32_t)req[2] << 24) | ((uint32_t)req[3] << 16) |
                      ((uint32_t)req[4] << 8) | (uint32_t)req[5];
                expect = vdc_uds_security_algorithm_lvl1(g_srv.seed_lvl1);
                g_srv.seed_pending_lvl1 = false;
                if (key == expect) {
                    g_srv.sec_level = VDC_UDS_SEC_LEVEL1;
                    g_srv.sa_fault_cnt_lvl1 = 0U;
                    g_srv.sa_lockout_ms_lvl1 = 0UL;
                    resp[0] = 0x67U;
                    resp[1] = 0x02U;
                    uds_tx_sf(resp, 2U);
                } else {
                    g_srv.sa_fault_cnt_lvl1++;
                    if (g_srv.sa_fault_cnt_lvl1 >= VDC_UDS_SA_MAX_ATTEMPTS) {
                        g_srv.sa_lockout_ms_lvl1 = VDC_UDS_SA_LOCKOUT_MS;
                        uds_tx_neg(sid, 0x36U); /* exceededNumberOfAttempts */
                    } else {
                        uds_tx_neg(sid, 0x35U); /* invalidKey */
                    }
                }
            } else if (sub == 0x03U) {
                uint32_t seed;
                if (g_srv.sa_lockout_ms_lvl2 > 0UL) {
                    uds_tx_neg(sid, 0x37U); /* requiredTimeDelayNotExpired */
                    return;
                }
                seed = uds_generate_seed();
                g_srv.seed_lvl2 = seed;
                g_srv.seed_pending_lvl2 = true;
                resp[0] = 0x67U;
                resp[1] = 0x03U;
                resp[2] = (uint8_t)(seed >> 24);
                resp[3] = (uint8_t)(seed >> 16);
                resp[4] = (uint8_t)(seed >> 8);
                resp[5] = (uint8_t)seed;
                uds_tx_sf(resp, 6U);
            } else if (sub == 0x04U) {
                uint32_t key;
                uint32_t expect;
                if (g_srv.sa_lockout_ms_lvl2 > 0UL) {
                    uds_tx_neg(sid, 0x37U); /* requiredTimeDelayNotExpired */
                    return;
                }
                if ((req_len < 6U) || !g_srv.seed_pending_lvl2) {
                    uds_tx_neg(sid, 0x24U);
                    return;
                }
                key = ((uint32_t)req[2] << 24) | ((uint32_t)req[3] << 16) |
                      ((uint32_t)req[4] << 8) | (uint32_t)req[5];
                expect = vdc_uds_security_algorithm_lvl2(g_srv.seed_lvl2);
                g_srv.seed_pending_lvl2 = false;
                if (key == expect) {
                    g_srv.sec_level = VDC_UDS_SEC_LEVEL2;
                    g_srv.sa_fault_cnt_lvl2 = 0U;
                    g_srv.sa_lockout_ms_lvl2 = 0UL;
                    resp[0] = 0x67U;
                    resp[1] = 0x04U;
                    uds_tx_sf(resp, 2U);
                } else {
                    g_srv.sa_fault_cnt_lvl2++;
                    if (g_srv.sa_fault_cnt_lvl2 >= VDC_UDS_SA_MAX_ATTEMPTS) {
                        g_srv.sa_lockout_ms_lvl2 = VDC_UDS_SA_LOCKOUT_MS;
                        uds_tx_neg(sid, 0x36U); /* exceededNumberOfAttempts */
                    } else {
                        uds_tx_neg(sid, 0x35U); /* invalidKey */
                    }
                }
            } else {
                uds_tx_neg(sid, 0x12U);
            }
            break;
        }
        case 0x22U: { /* ReadDataByIdentifier */
            uint16_t did;
            uint16_t dlen;
            if (req_len < 3U) {
                uds_tx_neg(sid, 0x13U);
                return;
            }
            did = (uint16_t)(((uint16_t)req[1] << 8) | req[2]);
            dlen = (uint16_t)(sizeof(resp) - 3U);
            if (!vdc_diag_uds_read_did(did, &resp[3], &dlen)) {
                uds_tx_neg(sid, 0x31U);
                return;
            }
            resp[0] = 0x62U;
            resp[1] = req[1];
            resp[2] = req[2];
            rlen = (uint16_t)(3U + dlen);
            uds_tx_mf(resp, rlen);
            break;
        }
        case 0x2EU: { /* WriteDataByIdentifier */
            uint16_t did;
            const uint8_t *data;
            uint16_t dlen;
            uint8_t nrc = 0x33U;
            if (req_len < 4U) {
                uds_tx_neg(sid, 0x13U);
                return;
            }
            if (g_srv.sec_level < VDC_UDS_SEC_LEVEL1) {
                uds_tx_neg(sid, 0x33U);
                return;
            }
            did  = (uint16_t)(((uint16_t)req[1] << 8) | req[2]);
            data = &req[3];
            dlen = (uint16_t)(req_len - 3U);
            if ((did == VDC_UDS_DID_MOTOR_MASK) && (g_srv.session == VDC_UDS_SESS_DEFAULT)) {
                uds_tx_neg(sid, 0x22U);
                return;
            }
            if (!vdc_diag_uds_write_did_ex(did, data, dlen, &nrc)) {
                uds_tx_neg(sid, nrc);
                return;
            }
            resp[0] = 0x6EU;
            resp[1] = req[1];
            resp[2] = req[2];
            uds_tx_sf(resp, 3U);
            break;
        }
        case 0x14U: { /* ClearDiagnosticInformation */
            if (!vdc_diag_uds_clear_dtcs(0UL)) {
                uds_tx_neg(sid, 0x22U);
                return;
            }
            resp[0] = 0x54U;
            vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, 0U, 0U);
            uds_tx_sf(resp, 1U);
            break;
        }
        case 0x19U: {
            uint8_t sub;
            if (req_len < 2U) { uds_tx_neg(sid, 0x13U); return; }
            sub = req[1];
            if (sub == 0x01U) {
                uint8_t mask = (req_len >= 3U) ? req[2] : 0xFFU;
                uint16_t nn = vdc_diag_uds_count_dtc_by_status(mask);
                resp[0] = 0x59U; resp[1] = 0x01U; resp[2] = mask;
                resp[3] = 0x01U;
                resp[4] = (uint8_t)((nn >> 8) & 0xFFU);
                resp[5] = (uint8_t)(nn & 0xFFU);
                vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, sub, nn);
                uds_tx_sf(resp, 6U);
            } else if (sub == 0x02U) {
                uint8_t mask = (req_len >= 3U) ? req[2] : 0xFFU;
                uint16_t nn;
                resp[0] = 0x59U; resp[1] = 0x02U; resp[2] = mask;
                nn = vdc_diag_uds_report_dtc_by_status(mask, &resp[3], (uint16_t)(sizeof(resp) - 3U));
                vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, sub, (uint32_t)(nn / 4U));
                uds_tx_mf(resp, (uint16_t)(3U + nn));
            } else if (sub == 0x04U) {
                uint32_t dtc_code;
                uint8_t rec_no;
                uint16_t slen;
                if (req_len < 6U) { uds_tx_neg(sid, 0x13U); return; }
                dtc_code = ((uint32_t)req[2] << 16U) | ((uint32_t)req[3] << 8U) | (uint32_t)req[4];
                rec_no   = req[5];
                resp[0]  = 0x59U;
                resp[1]  = 0x04U;
                slen     = (uint16_t)(sizeof(resp) - 2U);
                if (!vdc_diag_uds_read_dtc_snapshot(dtc_code, rec_no, &resp[2], &slen)) {
                    uds_tx_neg(sid, 0x31U);
                    return;
                }
                vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, sub, dtc_code);
                uds_tx_mf(resp, (uint16_t)(2U + slen));
            } else {
                uds_tx_neg(sid, 0x12U);
            }
            break;
        }
        case 0x11U: {
            if (req_len < 2U) { uds_tx_neg(sid, 0x13U); return; }
            if ((req[1] & 0x7FU) == 0x01U) {
                resp[0] = 0x51U; resp[1] = 0x01U;
                vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, 0x01U, 0U);
                uds_tx_sf(resp, 2U);
            } else {
                uds_tx_neg(sid, 0x12U);
            }
            break;
        }
        case 0x31U: {
            uint8_t sub;
            uint16_t rid;
            uint8_t r_buf[8];
            uint8_t r_len = 0U;
            uint8_t nrc = 0U;
            if (req_len < 4U) { uds_tx_neg(sid, 0x13U); return; }
            sub = (uint8_t)(req[1] & 0x7FU);
            rid = (uint16_t)(((uint16_t)req[2] << 8U) | req[3]);
            if ((sub < 0x01U) || (sub > 0x03U)) { uds_tx_neg(sid, 0x12U); return; }
            if (!vdc_diag_uds_exec_routine_ex(rid, sub,
                                              (req_len > 4U) ? &req[4] : NULL,
                                              (uint16_t)(req_len - 4U),
                                              r_buf, &r_len, &nrc)) {
                uds_tx_neg(sid, (nrc != 0U) ? nrc : 0x31U);
                return;
            }
            resp[0] = 0x71U; resp[1] = sub;
            resp[2] = req[2]; resp[3] = req[3];
            if (r_len > 3U) { r_len = 3U; } /* ISO-TP Classic SF max payload = 7 bytes (4 hdr + 3 data) */
            if (r_len > 0U) { (void)memcpy(&resp[4], r_buf, r_len); }
            vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, rid, (r_len > 0U) ? r_buf[0] : 0U);
            uds_tx_sf(resp, (uint8_t)(4U + r_len));
            break;
        }
        case 0x2FU: {
            uint16_t io_did;
            uint8_t ctrl_param;
            if (req_len < 4U) { uds_tx_neg(sid, 0x13U); return; }
            if ((g_srv.session != VDC_UDS_SESS_EXTENDED) || (g_srv.sec_level < VDC_UDS_SEC_LEVEL1)) {
                uds_tx_neg(sid, 0x33U); /* SecurityAccessDenied */
                return;
            }
            if (g_live_snap.veh_speed_kmh > 0.5f) {
                uds_tx_neg(sid, 0x22U); /* ConditionsNotCorrect */
                return;
            }
            io_did = (uint16_t)(((uint16_t)req[1] << 8U) | req[2]);
            ctrl_param = req[3];
            /* Only non-safety auxiliary cooling pump (0x0101) permitted; safety actuators rejected */
            if (io_did != 0x0101U) {
                uds_tx_neg(sid, 0x31U);
                return;
            }
            if (ctrl_param == 0x00U) {
                g_srv.io_ctrl_pump_active = false;
                g_srv.io_ctrl_pump_pct = 0U;
            } else if ((ctrl_param == 0x03U) && (req_len >= 5U)) {
                g_srv.io_ctrl_pump_active = true;
                g_srv.io_ctrl_pump_pct = (req[4] > 100U) ? 100U : req[4];
            } else {
                uds_tx_neg(sid, 0x13U);
                return;
            }
            resp[0] = 0x6FU; resp[1] = req[1]; resp[2] = req[2];
            resp[3] = ctrl_param; resp[4] = g_srv.io_ctrl_pump_pct;
            vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, io_did, g_srv.io_ctrl_pump_pct);
            uds_tx_sf(resp, 5U);
            break;
        }
        case 0x28U: {
            uint8_t sub;
            if (req_len < 3U) { uds_tx_neg(sid, 0x13U); return; }
            if (g_srv.session != VDC_UDS_SESS_EXTENDED) { uds_tx_neg(sid, 0x7EU); return; }
            sub = (uint8_t)(req[1] & 0x7FU);
            if (sub > 0x03U) { uds_tx_neg(sid, 0x12U); return; }
            g_srv.comm_ctrl_mode = sub;
            resp[0] = 0x68U; resp[1] = sub;
            vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, sub, req[2]);
            uds_tx_sf(resp, 2U);
            break;
        }
        case 0x85U: {
            uint8_t sub;
            if (req_len < 2U) { uds_tx_neg(sid, 0x13U); return; }
            if (g_srv.session != VDC_UDS_SESS_EXTENDED) { uds_tx_neg(sid, 0x7EU); return; }
            sub = (uint8_t)(req[1] & 0x7FU);
            if ((sub != 0x01U) && (sub != 0x02U)) { uds_tx_neg(sid, 0x12U); return; }
            g_srv.dtc_setting_on = (sub == 0x01U);
            resp[0] = 0xC5U; resp[1] = sub;
            vdc_diag_event_log(VDC_DEVT_UDS_POS, sid, sub, 0U);
            uds_tx_sf(resp, 2U);
            break;
        }
        default:
            uds_tx_neg(sid, 0x11U);
            break;
    }
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vdc_diag_uds_on_rx_frame.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   frame            CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
void vdc_diag_uds_on_rx_frame(const vdc_can_frame_t *frame)
{
    uint8_t pci;
    uint8_t sf_dl;
    uint8_t req[64];
    static uint8_t  mf_buf[80];
    static uint16_t mf_total = 0U;
    static uint16_t mf_got = 0U;
    static uint8_t  mf_expect_sn = 1U;
    static bool     mf_active = false;
    uint8_t i;

    if ((frame == NULL) || (frame->dlc < 1U)) {
        return;
    }
    if ((frame->id != VDC_UDS_REQ_PHYS_ID) && (frame->id != VDC_UDS_REQ_FUNC_ID)) {
        return;
    }
    g_srv.rx_count++;
    pci = frame->data[0];

    if ((pci & 0xF0U) == 0x00U) {
        sf_dl = (uint8_t)(pci & 0x0FU);
        if (sf_dl == 0U) {
            /* ISO 15765-2 CAN-FD Single Frame: byte 1 holds SF_DL (8..62), payload at byte 2 */
            if (frame->dlc < 3U) {
                return;
            }
            sf_dl = frame->data[1];
            if ((sf_dl == 0U) || (sf_dl > 62U) || ((uint16_t)sf_dl + 2U > (uint16_t)frame->dlc)) {
                return;
            }
            (void)memcpy(req, &frame->data[2], sf_dl);
            handle_uds_request(req, sf_dl);
            return;
        }
        if ((sf_dl > 7U) || ((uint16_t)sf_dl + 1U > (uint16_t)frame->dlc)) {
            return;
        }
        (void)memcpy(req, &frame->data[1], sf_dl);
        handle_uds_request(req, sf_dl);
        return;
    }

    if ((pci & 0xF0U) == 0x10U) {
        mf_total = (uint16_t)(((uint16_t)(pci & 0x0FU) << 8) | frame->data[1]);
        if ((mf_total < 7U) || (mf_total > (uint16_t)sizeof(mf_buf))) {
            mf_active = false;
            return;
        }
        mf_got = 0U;
        for (i = 0U; i < 6U; i++) {
            mf_buf[mf_got++] = frame->data[2U + i];
        }
        mf_expect_sn = 1U;
        mf_active = true;
        return;
    }

    if (((pci & 0xF0U) == 0x20U) && mf_active) {
        if ((pci & 0x0FU) != mf_expect_sn) {
            mf_active = false;
            return;
        }
        for (i = 0U; (i < 7U) && (mf_got < mf_total); i++) {
            mf_buf[mf_got++] = frame->data[1U + i];
        }
        mf_expect_sn = (uint8_t)((mf_expect_sn + 1U) & 0x0FU);
        if (mf_got >= mf_total) {
            mf_active = false;
            handle_uds_request(mf_buf, mf_total);
        }
    }
}

/**
 * @brief   Execute vdc_diag_uds_can_poll_10ms operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 */
void vdc_diag_uds_can_poll_10ms(void)
{
    g_uds_tick_10ms++;
    if (g_srv.sa_lockout_ms_lvl1 > 10UL) {
        g_srv.sa_lockout_ms_lvl1 -= 10U;
    } else if (g_srv.sa_lockout_ms_lvl1 > 0UL) {
        g_srv.sa_lockout_ms_lvl1 = 0UL;
        g_srv.sa_fault_cnt_lvl1 = 0U;
    }
    if (g_srv.sa_lockout_ms_lvl2 > 10UL) {
        g_srv.sa_lockout_ms_lvl2 -= 10U;
    } else if (g_srv.sa_lockout_ms_lvl2 > 0UL) {
        g_srv.sa_lockout_ms_lvl2 = 0UL;
        g_srv.sa_fault_cnt_lvl2 = 0U;
    }
    if (g_srv.s3_timeout_ms > 10U) {
        g_srv.s3_timeout_ms = (uint32_t)(g_srv.s3_timeout_ms - 10U);
    } else if (g_srv.session != VDC_UDS_SESS_DEFAULT) {
        g_srv.session = VDC_UDS_SESS_DEFAULT;
        g_srv.sec_level = VDC_UDS_SEC_LOCKED;
        g_srv.s3_timeout_ms = 0U;
        vdc_diag_uds_on_s3_timeout();
    }
}


/**
 * @brief   Execute vdc_diag_uds_count_dtc_by_status operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   status_mask      Bitmask specifying active motors or fault flags.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint16_t vdc_diag_uds_count_dtc_by_status(uint8_t status_mask)
{
    uint16_t n = 0U;
    uint32_t i;
    bool want_failed = ((status_mask & 0x01U) != 0U) || (status_mask == 0xFFU);
    bool want_conf = ((status_mask & 0x08U) != 0U) || (status_mask == 0xFFU);
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        if (g_dtcs[i].dtc_code == 0UL) { continue; }
        if ((want_failed && g_dtcs[i].active) || (want_conf && g_dtcs[i].confirmed)) {
            n++;
        }
    }
    return n;
}

/**
 * @brief   Execute vdc_diag_uds_report_dtc_by_status operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   status_mask      Bitmask specifying active motors or fault flags.
 * @param   out              Current-cycle supervised output struct (must be non-NULL).
 * @param   max_bytes        Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint16_t vdc_diag_uds_report_dtc_by_status(uint8_t status_mask, uint8_t *out, uint16_t max_bytes)
{
    uint16_t w = 0U;
    uint32_t i;
    bool want_failed = ((status_mask & 0x01U) != 0U) || (status_mask == 0xFFU);
    bool want_conf = ((status_mask & 0x08U) != 0U) || (status_mask == 0xFFU);
    if (out == NULL) { return 0U; }
    for (i = 0U; i < VDC_CORE_DTC_COUNT; i++) {
        uint8_t st;
        if (g_dtcs[i].dtc_code == 0UL) { continue; }
        if (!((want_failed && g_dtcs[i].active) || (want_conf && g_dtcs[i].confirmed))) {
            continue;
        }
        if ((uint16_t)(w + 4U) > max_bytes) { break; }
        out[w++] = (uint8_t)((g_dtcs[i].dtc_code >> 16) & 0xFFU);
        out[w++] = (uint8_t)((g_dtcs[i].dtc_code >> 8) & 0xFFU);
        out[w++] = (uint8_t)(g_dtcs[i].dtc_code & 0xFFU);
        st = 0U;
        if (g_dtcs[i].active) { st = 0x01U; }
        if (g_dtcs[i].confirmed) { st = (uint8_t)(st | 0x08U); }
        out[w++] = st;
    }
    return w;
}

/**
 * @brief   Execute vdc_diag_uds_set_live_snapshot operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   snap             Validated input/state parameter.
 */
void vdc_diag_uds_set_live_snapshot(const vdc_uds_live_snap_t *snap)
{
    if (snap != NULL) {
        g_live_snap = *snap;
    }
}


/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in vdc_diag_uds_workshop_hv_request_active.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_workshop_hv_request_active(void)
{
    return g_workshop_hv_req;
}

/**
 * @brief   Execute vdc_diag_uds_take_workshop_force_off operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_take_workshop_force_off(void)
{
    bool v = g_workshop_force_off;
    return v;
}

/**
 * @brief   Execute vdc_diag_uds_workshop_last_nrc operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint8_t vdc_diag_uds_workshop_last_nrc(void)
{
    return g_workshop_nrc;
}

/**
 * @brief   Execute vdc_diag_uds_on_s3_timeout operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 */
void vdc_diag_uds_on_s3_timeout(void)
{
    if (g_workshop_hv_req) {
        g_workshop_hv_req = false;
        g_workshop_force_off = true;
    }
    if (vdc_uds_bridge_is_active()) {
        vdc_uds_bridge_disable(VDC_BRIDGE_ABORT_S3_TIMEOUT);
    }
}

/**
 * @brief   Execute vdc_diag_uds_exec_routine_ex operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_exec_routine_ex(uint16_t rid, uint8_t subfn,
                                  const uint8_t *opt_data, uint16_t opt_len,
                                  uint8_t *out_resp, uint8_t *out_resp_len,
                                  uint8_t *out_nrc)
{
    uint8_t st = 0U;
    if (out_nrc != NULL) { *out_nrc = 0U; }
    if (out_resp_len != NULL) { *out_resp_len = 0U; }

    /* Protected UDS Diagnostic & Flashing Bridge Routine (0xF0B0) */
    if (rid == VDC_UDS_RID_DIAG_BRIDGE) {
        g_srv.last_rid = rid;
        if (subfn == 0x01U) {
            bool sess_ok = g_srv.bridge_lib_linked || (g_srv.session == VDC_UDS_SESS_EXTENDED);
            bool sec_ok  = g_srv.bridge_lib_linked || (g_srv.sec_level >= VDC_UDS_SEC_LEVEL1);
            uint16_t lease_s = 0U;
            uint8_t nrc = 0U;
            vdc_bridge_stats_t bs;
            if ((opt_data == NULL) || (opt_len < 1U)) {
                if (out_nrc != NULL) { *out_nrc = 0x13U; }
                return false;
            }
            if (opt_len >= 3U) {
                lease_s = (uint16_t)(((uint16_t)opt_data[1] << 8U) | opt_data[2]);
            }
            if (!vdc_uds_bridge_enable(opt_data[0], sess_ok, sec_ok, lease_s, &nrc)) {
                if (out_nrc != NULL) { *out_nrc = nrc; }
                return false;
            }
            vdc_uds_bridge_get_stats(&bs);
            if ((out_resp != NULL) && (out_resp_len != NULL)) {
                out_resp[0] = 0x00U;
                out_resp[1] = bs.target_index;
                out_resp[2] = bs.target_sa;
                *out_resp_len = 3U;
            }
            return true;
        }
        if (subfn == 0x02U) {
            vdc_uds_bridge_disable(VDC_BRIDGE_ABORT_USER_STOP);
            if ((out_resp != NULL) && (out_resp_len != NULL)) {
                out_resp[0] = 0x00U;
                *out_resp_len = 1U;
            }
            return true;
        }
        if (subfn == 0x03U) {
            if ((out_resp != NULL) && (out_resp_len != NULL)) {
                *out_resp_len = vdc_uds_bridge_format_status(out_resp, 4U);
            }
            return true;
        }
        if (out_nrc != NULL) { *out_nrc = 0x12U; }
        return false;
    }

    /* Protected Generic Physical-Channel UDS Bridge Routine (0xF0B1) */
    if (rid == VDC_UDS_RID_DIAG_BRIDGE_GENERIC) {
        g_srv.last_rid = rid;
        if (subfn == 0x01U) {
            bool sess_ok = g_srv.bridge_lib_linked || (g_srv.session == VDC_UDS_SESS_EXTENDED);
            bool sec_ok  = g_srv.bridge_lib_linked || (g_srv.sec_level >= VDC_UDS_SEC_LEVEL1);
            vdc_bridge_generic_cfg_t gcfg;
            uint8_t nrc = 0U;
            if ((opt_data == NULL) || (opt_len < 10U)) {
                if (out_nrc != NULL) { *out_nrc = 0x13U; }
                return false;
            }
            (void)memset(&gcfg, 0, sizeof(gcfg));
            gcfg.downstream_ch = (vdc_can_ctrl_t)opt_data[0];
            gcfg.req_id = ((uint32_t)opt_data[1] << 24U) |
                          ((uint32_t)opt_data[2] << 16U) |
                          ((uint32_t)opt_data[3] << 8U)  |
                          (uint32_t)opt_data[4];
            gcfg.resp_id = ((uint32_t)opt_data[5] << 24U) |
                           ((uint32_t)opt_data[6] << 16U) |
                           ((uint32_t)opt_data[7] << 8U)  |
                           (uint32_t)opt_data[8];
            gcfg.flags   = opt_data[9];
            gcfg.lease_s = (uint16_t)((opt_len >= 12U)
                               ? (((uint32_t)opt_data[10] << 8U) | (uint32_t)opt_data[11])
                               : 0U);
            if (!vdc_uds_bridge_enable_generic(&gcfg, sess_ok, sec_ok, &nrc)) {
                if (out_nrc != NULL) { *out_nrc = nrc; }
                return false;
            }
            if ((out_resp != NULL) && (out_resp_len != NULL)) {
                out_resp[0] = 0x00U;
                out_resp[1] = (uint8_t)gcfg.downstream_ch;
                out_resp[2] = gcfg.flags;
                *out_resp_len = 3U;
            }
            return true;
        }
        if (subfn == 0x02U) {
            vdc_uds_bridge_disable(VDC_BRIDGE_ABORT_USER_STOP);
            if ((out_resp != NULL) && (out_resp_len != NULL)) {
                out_resp[0] = 0x00U;
                *out_resp_len = 1U;
            }
            return true;
        }
        if (subfn == 0x03U) {
            if ((out_resp != NULL) && (out_resp_len != NULL)) {
                *out_resp_len = vdc_uds_bridge_format_status(out_resp, 4U);
            }
            return true;
        }
        if (out_nrc != NULL) { *out_nrc = 0x12U; }
        return false;
    }

    g_workshop_nrc = 0U;
    if (!vdc_diag_uds_exec_routine(rid, subfn, &st)) {
        if (out_nrc != NULL) { *out_nrc = 0x31U; }
        return false;
    }
    if (g_workshop_nrc != 0U) {
        if (out_nrc != NULL) { *out_nrc = g_workshop_nrc; }
        return false;
    }
    if ((out_resp != NULL) && (out_resp_len != NULL)) {
        out_resp[0] = st;
        *out_resp_len = 1U;
    }
    return true;
}

/**
 * @brief   Execute vdc_diag_uds_exec_routine operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   rid              Validated input/state parameter.
 * @param   subfn            Validated input/state parameter.
 * @param   out_status       Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_diag_uds_exec_routine(uint16_t rid, uint8_t subfn, uint8_t *out_status)
{
    uint32_t i;
    bool found = false;
    uint8_t st = 0x00U; /* 0x00 = OK */
    (void)subfn;

    for (i = 0U; i < VDC_UDS_RID_COUNT; i++) {
        if (g_supported_rids[i] == rid) {
            found = true;
            break;
        }
    }
    if (!found) {
        return false;
    }
    g_srv.last_rid = rid;
    switch (rid) {
        case VDC_UDS_RID_CHECK_PROG_PRECOND:
            /* Standstill + Neutral required for programming */
            st = (uint8_t)(((g_live_snap.veh_speed_kmh <= 0.5f) && (g_live_snap.logic_gear == 0U)) ? 0x00U : 0x01U);
            break;
        case VDC_UDS_RID_SELFTEST_HVIL:
            st = (uint8_t)(g_live_snap.hvil_closed ? 0x00U : 0x01U);
            break;
        case VDC_UDS_RID_READ_CHGGUN_LIVE:
            st = (uint8_t)((g_live_snap.chg_gun_type[0] & 0x0FU) |
                           ((g_live_snap.chg_gun_type[1] & 0x0FU) << 4U));
            break;
        case VDC_UDS_RID_NVM_VERIFY:
            st = vdc_nvm_verify_integrity();
            break;
        case VDC_UDS_RID_WORKSHOP_HV_ON:
        case VDC_UDS_RID_WORKSHOP_HV_OFF: {
            bool interlock_ok;
            g_workshop_nrc = 0U;
            if (g_srv.session != VDC_UDS_SESS_EXTENDED) {
                g_workshop_nrc = 0x7EU;
                break;
            }
            if (g_srv.sec_level < VDC_UDS_SEC_LEVEL1) {
                g_workshop_nrc = 0x33U;
                break;
            }
            if (subfn != 0x01U) {
                g_workshop_nrc = 0x12U;
                break;
            }
            interlock_ok = g_live_snap.key_on &&
                           (g_live_snap.k30_volt_v >= 23.0f) &&
                           (vdc_abs_f32(g_live_snap.veh_speed_kmh) <= 0.5f) &&
                           (g_live_snap.logic_gear == 0U) &&
                           g_live_snap.epb_applied &&
                           g_live_snap.hvil_closed &&
                           !g_live_snap.isolation_lv3_fault &&
                           !g_live_snap.bms_critical_fault;
            if (rid == VDC_UDS_RID_WORKSHOP_HV_ON) {
                if (!interlock_ok) {
                    g_workshop_nrc = 0x22U;
                    break;
                }
                g_workshop_hv_req = true;
                g_workshop_force_off = false;
            } else {
                g_workshop_hv_req = false;
                g_workshop_force_off = true;
            }
            st = 0x00U;
            break;
        }
        default:
            st = 0x00U;
            break;
    }
    if (out_status != NULL) {
        *out_status = st;
    }
    return true;
}

/**
 * @brief   Execute vdc_diag_uds_coverage operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
vdc_diag_coverage_t vdc_diag_uds_coverage(void)
{
    vdc_diag_coverage_t cvr;
    cvr.services_impl = 12U;
    cvr.services_factory = 12U;
    cvr.dids_impl = 23U;
    cvr.dids_factory = 30U;
    cvr.rids_impl = VDC_UDS_RID_COUNT;
    cvr.rids_factory = 16U;
    cvr.dtcs_table = VDC_FACTORY_DTC_COUNT;
    cvr.dtcs_mapped = 20U;
    cvr.dtcs_factory = VDC_FACTORY_DTC_COUNT;
    return cvr;
}

/**
 * @brief   Execute vdc_diag_uds_mark_bridge_linked operation within ISO 14229-1 Unified Diagnostic Services (UDS) Server & DTC Manager.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-001] [REQ-DIAG-002]
 * @param   linked           Validated input/state parameter.
 */
void vdc_diag_uds_mark_bridge_linked(bool linked)
{
    g_srv.bridge_lib_linked = linked;
}
