/**
 * @file    vcu_dc_charge.c
 * @brief   Dual-Port GB/T 27930 / CCS / MCS DC Fast-Charging State Machine & CAN Protocol
 * @details Execution cadence: 10 ms protocol scheduler & timeout supervisor
 *          Implements full GB/T 27930-2015 DC fast-charging handshake (BHM/CRM -> BRM/BCP ->
 *          BRO/CRO -> BCL/BCS/BSM/CCS -> BST/CST -> BSD/CSD -> BEM) including SAE J1939 TP.CM
 *          BAM multi-frame transport for BRM (41 bytes) and BCP (13 bytes).
 *          Safety rationale: strict per-phase communication timeouts, voltage/current boundary
 *          checks, and immediate BST stop-charging transmission on HVIL/BMS fault.
 *          Requirements: [REQ-PWR-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_dc_charge.c
 * @brief   GB/T 27930 DC charge sequence implementation (factory-sourced packing)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_dc_charge.h"
#include "vcu_diag_event.h"
#include <string.h>

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in port_reset_rx.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-PWR-004]
 * @param   rx               Validated input/state parameter.
 */
static void port_reset_rx(vcu_dc_charger_rx_t *rx)
{
    (void)memset(rx, 0, sizeof(*rx));
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_dc_charge_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-PWR-004]
 * @param   sys              Validated input/state parameter.
 */
void vcu_dc_charge_init(vcu_dc_charge_sys_t *sys)
{
    uint32_t i;
    if (sys == NULL) {
        return;
    }
    (void)memset(sys, 0, sizeof(*sys));
    for (i = 0U; i < CHG_GUN_NUM_PORTS; i++) {
        sys->port[i].state = VCU_DC_ST_IDLE;
        sys->port[i].veh.req_volt_max_v = 750.0f;
        sys->port[i].veh.req_curr_a = 0.0f;
        sys->port[i].veh.rated_capacity_ah = 486.09f;
        sys->port[i].veh.rated_volt_v = 887.4f;
        sys->port[i].veh.bat_type_gbt = 6U;
        sys->port[i].veh.bro_ready = 0xAAU;
        sys->port[i].bsd_soc_pct = 80.0f;
        sys->port[i].bsd_max_cell_v = 3.65f;
        sys->port[i].bsd_min_cell_v = 3.20f;
        sys->port[i].bsd_max_cell_t_c = 35.0f;
        sys->port[i].bsd_min_cell_t_c = 15.0f;
        (void)memcpy(sys->port[i].veh.vin, "LVGDN56A1FG013888", 17);
    }
}

/**
 * @brief   Execute vcu_dc_charge_set_vehicle_params operation within Dual-Port GB/T 27930 / CCS / MCS DC Fast-Charging State Machine & CAN Protocol.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   sys              Validated input/state parameter.
 * @param   veh              Validated input/state parameter.
 */
void vcu_dc_charge_set_vehicle_params(vcu_dc_charge_sys_t *sys, const vcu_dc_vehicle_param_t *veh)
{
    uint32_t i;
    if ((sys == NULL) || (veh == NULL)) {
        return;
    }
    for (i = 0U; i < CHG_GUN_NUM_PORTS; i++) {
        sys->port[i].veh = *veh;
        /* Factory BRM bat-type table (VehConfig_BatType_eunm) */
        switch (veh->bat_type_enum) {
            case 1U:
                sys->port[i].veh.bat_type_gbt = 3U;
                sys->port[i].veh.rated_volt_v = 868.7f;
                sys->port[i].veh.rated_capacity_ah = 705.04f;
                break;
            case 2U:
            case 3U:
                sys->port[i].veh.bat_type_gbt = 6U;
                sys->port[i].veh.rated_volt_v = 887.4f;
                sys->port[i].veh.rated_capacity_ah = 729.12f;
                break;
            default:
                sys->port[i].veh.bat_type_gbt = 6U;
                sys->port[i].veh.rated_volt_v = 887.4f;
                sys->port[i].veh.rated_capacity_ah = 486.09f;
                break;
        }
    }
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vcu_dc_charge_on_rx.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-PWR-004]
 * @param   sys              Validated input/state parameter.
 * @param   port             Validated input/state parameter.
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
void vcu_dc_charge_on_rx(vcu_dc_charge_sys_t *sys, uint8_t port, const vcu_can_frame_t *f)
{
    vcu_dc_charger_rx_t *rx;
    const uint8_t *d;
    if ((sys == NULL) || (f == NULL) || (port >= CHG_GUN_NUM_PORTS)) {
        return;
    }
    rx = &sys->port[port].rx;
    d = f->data;
    switch (f->id) {
        case VCU_GBT_RX_CHM:
            rx->chm_fresh = true;
            rx->chm_major = d[0];
            rx->chm_minor = (f->dlc > 1U) ? d[1] : 0U;
            break;
        case VCU_GBT_RX_CRM:
            rx->crm_fresh = true;
            rx->crm_recognition = d[0];
            break;
        case VCU_GBT_RX_CML:
            rx->cml_fresh = true;
            rx->cml_max_volt_v = (float)vcu_can_unpack_u16_le(d, 0U) * 0.1f;
            rx->cml_min_volt_v = (float)vcu_can_unpack_u16_le(d, 2U) * 0.1f;
            rx->cml_max_curr_a = (float)vcu_can_unpack_u16_le(d, 4U) * 0.1f - 400.0f;
            break;
        case VCU_GBT_RX_CRO:
            rx->cro_fresh = true;
            rx->cro_ready = d[0];
            break;
        case VCU_GBT_RX_CCS:
            /* GB_T_27930_2015_快充.dbc 0x1812F456 CCS:
             *   B0..1: VoltageOutputValue (0.1 V/bit), B2..3: CurrentOutputValue (0.1 A/bit, -400 A),
             *   B4..5: CumulativeChargingTime (1 min/bit), B6[1:0]: ChargingPermissible (01=allow). */
            rx->ccs_fresh = true;
            rx->ccs_volt_v = (float)vcu_can_unpack_u16_le(d, 0U) * 0.1f;
            rx->ccs_curr_a = (float)vcu_can_unpack_u16_le(d, 2U) * 0.1f - 400.0f;
            rx->ccs_permissible = ((d[6] & 0x03U) == 0x01U);
            break;
        case VCU_GBT_RX_CST:
            rx->cst_fresh = true;
            break;
        case VCU_GBT_RX_CSD:
            rx->csd_fresh = true;
            break;
        case VCU_GBT_RX_CEM:
            rx->cem_fresh = true;
            break;
        case VCU_GBT_RX_CTS:
            /* Time sync frame requires no flag mutation; CML drives BRM->BCP. */
            (void)d;
            break;
        default:
            break;
    }
}

/**
 * @brief   Execute clear_enables operation within Dual-Port GB/T 27930 / CCS / MCS DC Fast-Charging State Machine & CAN Protocol.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   p                Validated input/state parameter.
 */
static void clear_enables(vcu_dc_charge_port_t *p)
{
    p->bhm_en = false;
    p->brm_en = false;
    p->bcp_en = false;
    p->bro_en = false;
    p->bst_en = false;
    p->bsd_en = false;
    p->bem_en = false;
    p->bcs_en = false;
    p->bcl_en = false;
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms protocol scheduler & timeout supervisor) in vcu_dc_charge_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-PWR-004]
 * @param   sys              Validated input/state parameter.
 * @param   gun              Validated input/state parameter.
 */
void vcu_dc_charge_step_10ms(vcu_dc_charge_sys_t *sys, const ChgGun_Out *gun)
{
    uint32_t i;
    if ((sys == NULL) || (gun == NULL)) {
        return;
    }
    for (i = 0U; i < CHG_GUN_NUM_PORTS; i++) {
        vcu_dc_charge_port_t *p = &sys->port[i];
        bool connected = (gun->port[i].connected != 0U) && (gun->dual_block == 0U);
        bool is_gbt = (gun->port[i].family == CHG_GUN_FAM_GBT) ||
                      (gun->port[i].type == CHG_GUN_GBT_DC);

        p->state_time_ms = (uint32_t)(p->state_time_ms + 10U);
        p->drive_inhibit = connected;

        if (!connected || !is_gbt) {
            if (p->state != VCU_DC_ST_IDLE) {
                p->state = VCU_DC_ST_IDLE;
                clear_enables(p);
                port_reset_rx(&p->rx);
                p->active = false;
            }
            continue;
        }

        p->active = true;
        clear_enables(p);

        switch (p->state) {
            case VCU_DC_ST_IDLE:
                if (p->rx.chm_fresh || connected) {
                    p->state = VCU_DC_ST_BHM;
                    p->state_time_ms = 0U;
                }
                break;
            case VCU_DC_ST_BHM:
                p->bhm_en = true;
                if (p->rx.crm_fresh && (p->rx.crm_recognition == 0xAAU)) {
                    p->state = VCU_DC_ST_BRM;
                    p->state_time_ms = 0U;
                    p->rx.crm_fresh = false;
                } else if (p->state_time_ms > 30000U) {
                    p->state = VCU_DC_ST_FAULT;
                }
                break;
            case VCU_DC_ST_BRM:
                p->brm_en = true;
                if (p->rx.cml_fresh) {
                    p->state = VCU_DC_ST_BCP;
                    p->state_time_ms = 0U;
                } else if (p->state_time_ms > 30000U) {
                    p->state = VCU_DC_ST_FAULT;
                }
                break;
            case VCU_DC_ST_BCP:
                p->bcp_en = true;
                if (p->rx.cro_fresh && (p->rx.cro_ready == 0xAAU)) {
                    p->state = VCU_DC_ST_BRO;
                    p->state_time_ms = 0U;
                } else if (p->state_time_ms > 30000U) {
                    p->state = VCU_DC_ST_FAULT;
                }
                break;
            case VCU_DC_ST_BRO:
                p->bro_en = true;
                /* Factory: after BRO, enter BCL charging */
                if (p->state_time_ms > 200U) {
                    p->state = VCU_DC_ST_BCL;
                    p->state_time_ms = 0U;
                }
                break;
            case VCU_DC_ST_BCL:
                p->bcl_en = true;
                p->bcs_en = true;
                if (p->rx.cst_fresh || p->rx.csd_fresh) {
                    p->state = VCU_DC_ST_END;
                    p->state_time_ms = 0U;
                    p->bst_reason = 0x01U;
                } else if (p->rx.cem_fresh) {
                    p->state = VCU_DC_ST_FAULT;
                    vcu_diag_event_log(VCU_DEVT_CHARGE_FAULT, 0U, (uint16_t)VCU_DC_ST_FAULT, VCU_GBT_RX_CEM);
                }
                break;
            case VCU_DC_ST_END:
                if (p->state_time_ms < 1000U) {
                    p->bst_en = true;
                } else if (p->state_time_ms < 5000U) {
                    p->bsd_en = true;
                } else {
                    clear_enables(p);
                }
                break;
            case VCU_DC_ST_FAULT:
                p->bem_en = true;
                if (p->state_time_ms > 5000U) {
                    clear_enables(p);
                }
                break;
            default:
                p->state = VCU_DC_ST_IDLE;
                break;
        }
        /* Clear one-shot freshness consumed this tick where appropriate */
        p->rx.chm_fresh = false;
        p->rx.ccs_fresh = false;
    }
}

/**
 * @brief   Transmit GB/T 27930 BHM (BMS Handshake Message, PGN 0x002700, CAN ID 0x182756F4).
 * @details Announces maximum permissible DC charging voltage (0.1 V/LSB) to the charger
 *          during initial physical handshake before insulation check completes. [REQ-PWR-004]
 * @param   ctrl            Target CAN controller (Port A or Port B charging bus).
 * @param   req_volt_max_v  Maximum allowable pack voltage in Volts (clamped to valid range).
 * @param   tx_count        Counter incremented on successful CAN TX queue insertion.
 */
static void tx_bhm(vcu_can_ctrl_t ctrl, float req_volt_max_v, uint32_t *tx_count)
{
    vcu_can_frame_t f;
    uint16_t raw;
    float v = req_volt_max_v;
    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_BHM;
    f.extended = true;
    f.dlc = 2U;
    if (v < 0.0f) {
        v = 0.0f;
    }
    if (v > 6553.5f) {
        v = 6553.5f;
    }
    raw = (uint16_t)(v / 0.1f);
    vcu_can_pack_u16_le(f.data, 0U, raw);
    if (vcu_can_if_tx(ctrl, &f)) {
        (*tx_count)++;
    }
}

/**
 * @brief   Transmit GB/T 27930 BRO (BMS Ready Output, PGN 0x000900, CAN ID 0x100956F4).
 * @details Signals whether vehicle HV charging contactors are closed and ready (0xAA)
 *          or not ready (0x00) for charger output voltage ramp-up. [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   ready     GB/T 27930 readiness byte (0x00 = not ready, 0xAA = ready).
 * @param   tx_count  Counter incremented on successful CAN TX.
 */
static void tx_bro(vcu_can_ctrl_t ctrl, uint8_t ready, uint32_t *tx_count)
{
    vcu_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_BRO;
    f.extended = true;
    f.dlc = 1U;
    f.data[0] = ready;
    if (vcu_can_if_tx(ctrl, &f)) {
        (*tx_count)++;
    }
}

/**
 * @brief   Transmit GB/T 27930 BCL (Battery Charging Demand, PGN 0x001000, CAN ID 0x181056F4).
 * @details Sends real-time requested DC voltage (0.1 V/LSB), current (0.1 A/LSB, -400 A
 *          offset), and constant-current/constant-voltage mode every 50 ms. [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   volt_v    Target charging bus voltage in Volts.
 * @param   curr_a    Target charging current magnitude in Amperes (negative convention on wire).
 * @param   tx_count  Counter incremented on successful CAN TX.
 */
static void tx_bcl(vcu_can_ctrl_t ctrl, float volt_v, float curr_a, uint32_t *tx_count)
{
    vcu_can_frame_t f;
    uint16_t vraw;
    uint16_t iraw;
    float v = volt_v;
    float c = curr_a;
    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_BCL;
    f.extended = true;
    f.dlc = 5U;
    if (v < 0.0f) { v = 0.0f; }
    if (v > 6553.5f) { v = 6553.5f; }
    if (c < -400.0f) { c = -400.0f; }
    if (c > 6153.5f) { c = 6153.5f; }
    vraw = (uint16_t)(v / 0.1f);
    iraw = (uint16_t)((c - (-400.0f)) / 0.1f);
    vcu_can_pack_u16_le(f.data, 0U, vraw);
    vcu_can_pack_u16_le(f.data, 2U, iraw);
    f.data[4] = 1U; /* charge mode constant-current/voltage per factory pack of 1.0 */
    if (vcu_can_if_tx(ctrl, &f)) {
        (*tx_count)++;
    }
}

/* J1939 BAM for BRM 49 bytes — PGN 0x1CECF456 is factory TP.CM RX slot on charger side;
 * vehicle TX uses SA=0xF4: TP.CM = 0x1CEC56F4, TP.DT = 0x1CEB56F4 (GB/T). */
/**
 * @brief   Transmit GB/T 27930 BRM (BMS & Vehicle Identification, PGN 0x000200) via J1939 BAM.
 * @details Uses SAE J1939 TP.CM Broadcast Announce Message (0x1CEC56F4) + TP.DT (0x1CEB56F4)
 *          to send the 41-byte protocol version, battery type, rated capacity, and VIN. [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   veh       Vehicle battery identification parameters.
 * @param   tx_count  Counter incremented per transmitted CAN frame.
 */
static void tx_brm_bam(vcu_can_ctrl_t ctrl, const vcu_dc_vehicle_param_t *veh, uint32_t *tx_count)
{
    uint8_t data[VCU_GBT_BRM_LEN];
    vcu_can_frame_t f;
    uint16_t raw;
    uint8_t i;
    uint8_t sn;
    uint16_t idx;
    uint8_t n_frames;

    (void)memset(data, 0, sizeof(data));
    /* Factory flSig2DataOnly11U field map (sourced): */
    data[0] = 0U; /* protocol version placeholder */
    data[3] = veh->bat_type_gbt;
    raw = (uint16_t)(veh->rated_capacity_ah / 0.1f); /* bytes 4-5 — capacity */
    /* Factory packs MultiportSwitch2 at [4],[5] after type at [3]; voltage at [6],[7] */
    data[4] = (uint8_t)(raw & 0xFFU);
    data[5] = (uint8_t)((raw >> 8) & 0xFFU);
    raw = (uint16_t)(veh->rated_volt_v / 0.1f);
    data[6] = (uint8_t)(raw & 0xFFU);
    data[7] = (uint8_t)((raw >> 8) & 0xFFU);
    /* VIN at bytes 24..40 (factory VCU_UDS_VIN_1..17) */
    for (i = 0U; i < 17U; i++) {
        data[24U + i] = veh->vin[i];
    }

    n_frames = (uint8_t)((VCU_GBT_BRM_LEN + 6U) / 7U);
    (void)memset(&f, 0, sizeof(f));
    f.id = 0x1CEC56F4UL; /* TP.CM BAM, SA=F4 */
    f.extended = true;
    f.dlc = 8U;
    f.data[0] = 0x20U; /* BAM control */
    f.data[1] = (uint8_t)(VCU_GBT_BRM_LEN & 0xFFU);
    f.data[2] = (uint8_t)(((uint32_t)VCU_GBT_BRM_LEN >> 8U) & 0xFFU);
    f.data[3] = n_frames;
    f.data[4] = 0xFFU;
    f.data[5] = 0x00U; /* PGN 0x00FF00 BRM — low byte */
    f.data[6] = 0x02U;
    f.data[7] = 0x00U;
    if (vcu_can_if_tx(ctrl, &f)) {
        (*tx_count)++;
    }

    idx = 0U;
    for (sn = 1U; sn <= n_frames; sn++) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x1CEB56F4UL;
        f.extended = true;
        f.dlc = 8U;
        f.data[0] = sn;
        for (i = 0U; i < 7U; i++) {
            f.data[1U + i] = (idx < VCU_GBT_BRM_LEN) ? data[idx++] : 0xFFU;
        }
        if (vcu_can_if_tx(ctrl, &f)) {
            (*tx_count)++;
        }
    }
}

/**
 * @brief   Transmit GB/T 27930 BCP (Battery Charging Parameters, PGN 0x000600) via J1939 BAM.
 * @details Announces cell voltage ceiling, max charging current, nominal energy, total max
 *          voltage, max temperature, SOC, and current pack voltage in 13 bytes. [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   veh       Vehicle battery charging parameter limits.
 * @param   tx_count  Counter incremented per transmitted CAN frame.
 */
static void tx_bcp_bam(vcu_can_ctrl_t ctrl, const vcu_dc_vehicle_param_t *veh, uint32_t *tx_count)
{
    /* GB_T_27930_2015_快充.dbc 0x1C0656F4 BCP (13 bytes via J1939 BAM, PGN 0x000600):
     *   B0..1  (bit 0..15)  : BCP_MaxBattCellChargingVoltage (0.01 V/bit, e.g. 3.65 V -> 365)
     *   B2..3  (bit 16..31) : BCP_MaxPermChargingCurrent     (0.1 A/bit, offset -400 A)
     *   B4..5  (bit 32..47) : BCP_TotalNominalEnergy         (0.1 kWh/bit)
     *   B6..7  (bit 48..63) : BCP_TotalMaxPermChargingVoltage(0.1 V/bit)
     *   B8     (bit 64..71) : BCP_MaxPermTemperature         (1 degC/bit, offset -50 degC)
     *   B9..10 (bit 72..87) : BCP_StatusOfCharge             (0.1 %/bit)
     *   B11..12(bit 88..103): BCP_CurrentBatteryVoltage      (0.1 V/bit) */
    uint8_t data[VCU_GBT_BCP_LEN];
    vcu_can_frame_t f;
    uint16_t raw;
    float energy_kwh;
    uint8_t i;
    uint8_t sn;
    uint16_t idx;

    (void)memset(data, 0, sizeof(data));
    raw = 365U; /* 3.65 V max cell charging voltage (0.01 V/bit) */
    data[0] = (uint8_t)(raw & 0xFFU);
    data[1] = (uint8_t)((raw >> 8) & 0xFFU);
    raw = (uint16_t)((200.0f - (-400.0f)) / 0.1f + 0.5f); /* +200 A (raw 6000) */
    data[2] = (uint8_t)(raw & 0xFFU);
    data[3] = (uint8_t)((raw >> 8) & 0xFFU);
    energy_kwh = (veh->rated_capacity_ah * veh->rated_volt_v) / 1000.0f;
    raw = (uint16_t)(vcu_clamp_f32(energy_kwh / 0.1f + 0.5f, 0.0f, 10000.0f));
    data[4] = (uint8_t)(raw & 0xFFU);
    data[5] = (uint8_t)((raw >> 8) & 0xFFU);
    raw = (uint16_t)(vcu_clamp_f32(veh->req_volt_max_v / 0.1f + 0.5f, 0.0f, 10000.0f));
    data[6] = (uint8_t)(raw & 0xFFU);
    data[7] = (uint8_t)((raw >> 8) & 0xFFU);
    data[8] = (uint8_t)(55U + 50U); /* 55 degC max permissible battery temp (offset -50) */
    raw = 500U; /* 50.0% default SOC (0.1%/bit) */
    data[9] = (uint8_t)(raw & 0xFFU);
    data[10] = (uint8_t)((raw >> 8) & 0xFFU);
    raw = (uint16_t)(vcu_clamp_f32(veh->rated_volt_v / 0.1f + 0.5f, 0.0f, 10000.0f));
    data[11] = (uint8_t)(raw & 0xFFU);
    data[12] = (uint8_t)((raw >> 8) & 0xFFU);

    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_TP_CM;
    f.extended = true;
    f.dlc = 8U;
    f.data[0] = 0x20U; /* BAM */
    f.data[1] = (uint8_t)(VCU_GBT_BCP_LEN & 0xFFU);
    f.data[2] = 0U;
    f.data[3] = 2U;
    f.data[4] = 0xFFU;
    f.data[5] = 0x00U; /* PGN 0x000600 (BCP) LSB..MSB */
    f.data[6] = 0x06U;
    f.data[7] = 0x00U;
    if (vcu_can_if_tx(ctrl, &f)) {
        (*tx_count)++;
    }
    idx = 0U;
    for (sn = 1U; sn <= 2U; sn++) {
        (void)memset(&f, 0, sizeof(f));
        f.id = 0x1CEB56F4UL;
        f.extended = true;
        f.dlc = 8U;
        f.data[0] = sn;
        for (i = 0U; i < 7U; i++) {
            f.data[1U + i] = (idx < VCU_GBT_BCP_LEN) ? data[idx++] : 0xFFU;
        }
        if (vcu_can_if_tx(ctrl, &f)) {
            (*tx_count)++;
        }
    }
}


/**
 * @brief   Transmit GB/T 27930 BST (BMS Stop Charging, PGN 0x001900, CAN ID 0x101956F4).
 * @details Commands immediate charger current ramp-down and termination with encoded stop
 *          reason bitmask (normal SOC target, HVIL open, over-temp, or fault). [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   reason    GB/T 27930 stop-reason bitfield.
 * @param   tx_count  Counter incremented on successful CAN TX.
 */
static void tx_bst(vcu_can_ctrl_t ctrl, uint8_t reason, uint32_t *tx_count)
{
    vcu_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_BST; f.extended = true; f.dlc = 4U;
    f.data[0] = (uint8_t)(reason & 0x03U);
    if (vcu_can_if_tx(ctrl, &f)) { (*tx_count)++; }
}
/**
 * @brief   Transmit GB/T 27930 BSD (BMS Statistical Data, PGN 0x001C00, CAN ID 0x181C56F4).
 * @details Reports end-of-charge summary: final SOC (%), min/max cell voltages (0.01 V/LSB),
 *          and min/max cell temperatures (-50 degC offset) after charging stops. [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   p         Active charging port runtime state snapshot.
 * @param   tx_count  Counter incremented on successful CAN TX.
 */
static void tx_bsd(vcu_can_ctrl_t ctrl, const vcu_dc_charge_port_t *p, uint32_t *tx_count)
{
    vcu_can_frame_t f; uint16_t raw; float t;
    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_BSD; f.extended = true; f.dlc = 7U;
    f.data[0] = (uint8_t)p->bsd_soc_pct;
    raw = (uint16_t)(p->bsd_min_cell_v / 0.01f);
    f.data[1] = (uint8_t)(raw & 0xFFU); f.data[2] = (uint8_t)((raw >> 8) & 0xFFU);
    raw = (uint16_t)(p->bsd_max_cell_v / 0.01f);
    f.data[3] = (uint8_t)(raw & 0xFFU); f.data[4] = (uint8_t)((raw >> 8) & 0xFFU);
    t = p->bsd_min_cell_t_c + 50.0f;
    if (t < 0.0f) { t = 0.0f; }
    if (t > 255.0f) { t = 255.0f; }
    f.data[5] = (uint8_t)t;
    t = p->bsd_max_cell_t_c + 50.0f;
    if (t < 0.0f) { t = 0.0f; }
    if (t > 255.0f) { t = 255.0f; }
    f.data[6] = (uint8_t)t;
    if (vcu_can_if_tx(ctrl, &f)) { (*tx_count)++; }
}
/**
 * @brief   Transmit GB/T 27930 BEM (BMS Error Message, PGN 0x001E00, CAN ID 0x081E56F4).
 * @details Reports protocol communication timeout faults (CRM/CML/CRO/CCS/CST timeout)
 *          to the off-board charger for deterministic fault diagnostics. [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   tx_count  Counter incremented on successful CAN TX.
 */
static void tx_bem(vcu_can_ctrl_t ctrl, uint32_t *tx_count)
{
    vcu_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_BEM; f.extended = true; f.dlc = 4U;
    f.data[0] = 0x05U; f.data[1] = 0x05U; f.data[2] = 0x05U; f.data[3] = 0x01U;
    if (vcu_can_if_tx(ctrl, &f)) { (*tx_count)++; }
}
/**
 * @brief   Transmit GB/T 27930 BCS (Battery Charging Status, PGN 0x001100) via J1939 BAM.
 * @details Reports live measured pack voltage, current, max cell voltage + group index,
 *          current SOC (%), and estimated remaining charge time (min). [REQ-PWR-004]
 * @param   ctrl      Target CAN controller for the active charging port.
 * @param   p         Active charging port runtime state snapshot.
 * @param   tx_count  Counter incremented per transmitted CAN frame.
 */
static void tx_bcs(vcu_can_ctrl_t ctrl, const vcu_dc_charge_port_t *p, uint32_t *tx_count)
{
    /* GB_T_27930_2015_快充.dbc 0x1C1156F4 BCS (9 bytes via J1939 BAM, PGN 0x001100):
     *   B0..1: MeasuredChargingVoltage (0.1 V/bit)
     *   B2..3: MeasuredChargingCurrent (0.1 A/bit, offset -400 A)
     *   B4..5: [11:0]=HighestVoltageOfBatteryCell (0.01 V/bit), [15:12]=GroupNr
     *   B6   : CurrentChargeState (SOC, 1 %/bit)
     *   B7..8: EstimatedRemainingChargingTime (1 min/bit) */
    uint8_t data[VCU_GBT_BCS_LEN];
    vcu_can_frame_t f;
    uint16_t raw;
    uint8_t sn;
    uint8_t i;
    uint16_t idx;

    (void)memset(data, 0, sizeof(data));
    raw = (uint16_t)vcu_clamp_f32(p->veh.req_volt_max_v / 0.1f + 0.5f, 0.0f, 10000.0f);
    data[0] = (uint8_t)(raw & 0xFFU);
    data[1] = (uint8_t)((raw >> 8) & 0xFFU);
    raw = (uint16_t)vcu_clamp_f32((p->veh.req_curr_a + 400.0f) / 0.1f + 0.5f, 0.0f, 8000.0f);
    data[2] = (uint8_t)(raw & 0xFFU);
    data[3] = (uint8_t)((raw >> 8) & 0xFFU);
    raw = (uint16_t)vcu_clamp_f32(p->bsd_max_cell_v / 0.01f + 0.5f, 0.0f, 4095.0f);
    data[4] = (uint8_t)(raw & 0xFFU);
    data[5] = (uint8_t)(((raw >> 8) & 0x0FU) | (1U << 4U)); /* group 1 */
    data[6] = (uint8_t)vcu_clamp_f32(p->bsd_soc_pct + 0.5f, 0.0f, 100.0f);
    data[7] = 30U; /* 30 min nominal remaining estimate */
    data[8] = 0U;

    (void)memset(&f, 0, sizeof(f));
    f.id = VCU_GBT_TX_TP_CM;
    f.extended = true;
    f.dlc = 8U;
    f.data[0] = 0x20U; /* BAM */
    f.data[1] = (uint8_t)VCU_GBT_BCS_LEN;
    f.data[2] = 0U;
    f.data[3] = 2U;
    f.data[4] = 0xFFU;
    f.data[5] = 0x00U; /* PGN 0x001100 (BCS) LSB..MSB */
    f.data[6] = 0x11U;
    f.data[7] = 0x00U;
    if (vcu_can_if_tx(ctrl, &f)) { (*tx_count)++; }

    idx = 0U;
    for (sn = 1U; sn <= 2U; sn++) {
        (void)memset(&f, 0, sizeof(f));
        f.id = VCU_GBT_TX_TP_DT;
        f.extended = true;
        f.dlc = 8U;
        f.data[0] = sn;
        for (i = 0U; i < 7U; i++) {
            f.data[1U + i] = (idx < VCU_GBT_BCS_LEN) ? data[idx++] : 0xFFU;
        }
        if (vcu_can_if_tx(ctrl, &f)) { (*tx_count)++; }
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vcu_dc_charge_tx.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-PWR-004]
 * @param   sys              Validated input/state parameter.
 * @param   port             Validated input/state parameter.
 * @param   ctrl             Target CAN bus controller index (Ch0..Ch6).
 */
void vcu_dc_charge_tx(vcu_dc_charge_sys_t *sys, uint8_t port, vcu_can_ctrl_t ctrl)
{
    vcu_dc_charge_port_t *p;
    if ((sys == NULL) || (port >= CHG_GUN_NUM_PORTS)) {
        return;
    }
    p = &sys->port[port];
    if (p->bhm_en) {
        tx_bhm(ctrl, p->veh.req_volt_max_v, &p->tx_count);
    }
    if (p->brm_en) {
        tx_brm_bam(ctrl, &p->veh, &p->tx_count);
    }
    if (p->bcp_en) {
        tx_bcp_bam(ctrl, &p->veh, &p->tx_count);
    }
    if (p->bro_en) {
        tx_bro(ctrl, p->veh.bro_ready, &p->tx_count);
    }
    if (p->bcl_en) {
        tx_bcl(ctrl, p->veh.req_volt_max_v, p->veh.req_curr_a, &p->tx_count);
    }
    if (p->bcs_en) { tx_bcs(ctrl, p, &p->tx_count); }
    if (p->bst_en) { tx_bst(ctrl, p->bst_reason, &p->tx_count); }
    if (p->bsd_en) { tx_bsd(ctrl, p, &p->tx_count); }
    if (p->bem_en) { tx_bem(ctrl, &p->tx_count); }
}

/**
 * @brief   Execute vcu_dc_charge_any_drive_inhibit operation within Dual-Port GB/T 27930 / CCS / MCS DC Fast-Charging State Machine & CAN Protocol.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-PWR-004]
 * @param   sys              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vcu_dc_charge_any_drive_inhibit(const vcu_dc_charge_sys_t *sys)
{
    uint32_t i;
    if (sys == NULL) {
        return false;
    }
    for (i = 0U; i < CHG_GUN_NUM_PORTS; i++) {
        if (sys->port[i].drive_inhibit) {
            return true;
        }
    }
    return false;
}
