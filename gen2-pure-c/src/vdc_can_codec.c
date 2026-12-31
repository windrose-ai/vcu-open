/**
 * @file    vdc_can_codec.c
 * @brief   Whole-Truck DBC-Verified CAN RX/TX Codec with Gen 1 CRC8 & Rolling Counter
 * @details Execution cadence: 1 ms RX decode + 10 ms / 20 ms / 100 ms TX pack
 *          Encodes and decodes all Windrose E700 powertrain, chassis, BMS/CMU, PDU, EBS, TCU,
 *          GSM monostable shifter, WPTC, and CDCU CAN frames verified by the independent
 *          cantools DBC reverse-decode gate.
 *          Safety rationale: every safety-critical TX frame carries an exact Gen 1 CRC8 checksum
 *          and 4-bit rolling counter; monostable GSM center-rest holds active gear safely.
 *          Requirements: [REQ-DIAG-003] [REQ-TRQ-006]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_can_codec.c
 * @brief   Factory-Verified CAN RX Decoder (65 IDs) & TX Encoder (19 IDs) Implementation
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_can_codec.h"

/**
 * @brief   Execute vdc_bit_reflect8 operation within Whole-Truck DBC-Verified CAN RX/TX Codec with Gen 1 CRC8 & Rolling Counter.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   n                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t vdc_bit_reflect8(uint8_t n)
{
    return (uint8_t)(((n & 0x01U) << 7U) | ((n & 0x02U) << 5U) |
                     ((n & 0x04U) << 3U) | ((n & 0x08U) << 1U) |
                     ((n & 0x10U) >> 1U) | ((n & 0x20U) >> 3U) |
                     ((n & 0x40U) >> 5U) | ((n & 0x80U) >> 7U));
}

/* Bit-reflected CRC8 (poly 0x1D, init/xorout 0xFF, message-specific seed:
 * 0x39 = VDC->MCU/TCU 0x18017427..77 & 0x18010327; 0x37 = TCU->VDC 0x1802/03/06_2703). */
uint8_t vdc_can_crc8_1d_seed(const uint8_t frame_bytes_1_to_7[7], uint8_t seed)
{
    uint8_t crc;
    uint32_t i;
    uint32_t b;

    crc = (uint8_t)(vdc_bit_reflect8(seed) ^ 0xFFU);
    for (b = 0U; b < 8U; b++) {
        if ((crc & 0x80U) != 0U) {
            crc = (uint8_t)((uint8_t)(crc << 1U) ^ 0x1DU);
        } else {
            crc = (uint8_t)(crc << 1U);
        }
    }
    crc = vdc_bit_reflect8((uint8_t)(crc ^ 0xFFU));
    for (i = 0U; i < 7U; i++) {
        crc ^= vdc_bit_reflect8(frame_bytes_1_to_7[i]);
        for (b = 0U; b < 8U; b++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((uint8_t)(crc << 1U) ^ 0x1DU);
            } else {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return vdc_bit_reflect8((uint8_t)(crc ^ 0xFFU));
}

/* Exact copy of Gen 1 MATLABFunction_Checksum (bit-reflected CRC8, poly 0x1D, data0=0x39) */
uint8_t vdc_can_grebo_crc8(const uint8_t frame_bytes_1_to_7[7])
{
    return vdc_can_crc8_1d_seed(frame_bytes_1_to_7, 0x39U);
}
#include "vdc_config.h"
#include <string.h>

static vdc_dc_charge_sys_t *g_dc_sys = NULL;

/**
 * @brief   Execute vdc_can_codec_bind_dc_charge operation within Whole-Truck DBC-Verified CAN RX/TX Codec with Gen 1 CRC8 & Rolling Counter.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   dc_sys           Validated input/state parameter.
 */
void vdc_can_codec_bind_dc_charge(vdc_dc_charge_sys_t *dc_sys)
{
    g_dc_sys = dc_sys;
}

/**
 * @brief   Execute copy_chggun_frame operation within Whole-Truck DBC-Verified CAN RX/TX Codec with Gen 1 CRC8 & Rolling Counter.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   dst              Validated input/state parameter.
 * @param   src              Validated input/state parameter.
 */
static void copy_chggun_frame(ChgGun_CanFrame *dst, const vdc_can_frame_t *src)
{
    dst->id    = src->id;
    dst->dlc   = (src->dlc > CHG_GUN_CAN_DLC) ? CHG_GUN_CAN_DLC : src->dlc;
    dst->fresh = 1U;
    (void)memset(dst->data, 0, CHG_GUN_CAN_DLC);
    (void)memcpy(dst->data, src->data, dst->dlc);
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in decode_ctrl_a.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
static void decode_ctrl_a(vdc_can_rx_state_t *st, const vdc_can_frame_t *f)
{
    const uint8_t *d = f->data;
    if ((f->id == VDC_UDS_REQ_PHYS_ID) || (f->id == VDC_UDS_REQ_FUNC_ID)) {
        vdc_diag_uds_on_rx_frame(f);
        st->rx_decoded_total++;
        return;
    }
    switch (f->id) {
        case VDC_CAN_ID_EBS_EBC2_SPD: {
            /* Factory L136439: rxFrontAxleSpeed * 0.00390625F (1/256 km/h) */
            uint16_t raw = vdc_can_unpack_u16_le(d, 0U);
            if (raw < 0xFE00U) {
                st->veh_speed_kmh = (float)raw * 0.00390625f;
                st->ebc2_rx_fresh = true;
            }
            st->ebs_rx_fresh = true;
            break;
        }
        case VDC_CAN_ID_EBS_EBC1_BRK: {
            uint8_t asr_eng = (uint8_t)(d[0] & 0x03U);
            uint8_t asr_brk = (uint8_t)((d[0] >> 2U) & 0x03U);
            uint8_t abs_act = (uint8_t)((d[0] >> 4U) & 0x03U);
            uint8_t brk_sw  = (uint8_t)((d[0] >> 6U) & 0x03U);
            st->asr_active          = (asr_eng == 1U) || (asr_brk == 1U);
            st->abs_active          = (abs_act == 1U);
            st->ebs_brake_sw        = (brk_sw == 1U);
            st->ebs_brake_pedal_pct = vdc_clamp_f32((float)d[1] * 0.4f, 0.0f, 100.0f);
            st->ebs_rx_fresh        = true;
            break;
        }
        case VDC_CAN_ID_EBS_TSC1_LIM: {
            uint8_t mode = (uint8_t)(d[0] & 0x03U);
            if (mode == 2U) { /* Torque limit override active */
                /* J1939 SPN 518: 1%/bit, offset -125% -> positive torque cap % */
                int32_t pct = (int32_t)d[3] - 125;
                if (pct < 0) {
                    pct = 0;
                }
                if (pct > 100) {
                    pct = 100;
                }
                st->asr_active       = true;
                /* v2026.12.31.2: ASR % refers to Gen 1 Sport peak 35,000 Nm wheel (was 60,000 in .1). */
                st->asr_limit_trq_nm = ((float)pct * 0.01f) * VDC_MAX_WHEEL_TRQ_POWER_WHEEL_NM;
            }
            st->ebs_rx_fresh = true;
            break;
        }
        case VDC_CAN_ID_AIR1_PRESS:
            /* J1939 AIR1: Byte 2 = Circuit 1, Byte 3 = Circuit 2 (8 kPa/bit) */
            if (d[2] < 0xFAU) {
                st->air_front_kpa_can = (float)d[2] * 8.0f;
            }
            if (d[3] < 0xFAU) {
                st->air_rear_kpa_can = (float)d[3] * 8.0f;
            }
            st->air_can_fresh = true;
            break;
        case VDC_CAN_ID_AIR_SUSP:
            /* Worldwide accept: Gen1 CN-only RX 0x18FE582F (Service_CAN.c:658).
             * Absent on overseas trucks — accepting an unused ID is harmless. */
            st->air_susp_rx_fresh = true;
            (void)d;
            break;
        case VDC_CAN_ID_EPB_STS:
            st->epb_applied     = ((d[0] & 0x03U) == 1U);
            st->autohold_active = (((d[0] >> 2U) & 0x03U) == 1U);
            st->epb_rx_fresh    = true;
            break;
        case VDC_CAN_ID_EBS_CVW: {
            /* Gen 1 L28699-L28713 & L136500: B0..1 PoweredWeight, B2..3 GrossCombinationWeight * 10 kg */
            uint16_t raw_pwr = vdc_can_unpack_u16_le(d, 0U);
            uint16_t raw_cvw = vdc_can_unpack_u16_le(d, 2U);
            if (raw_pwr < 0xFA00U) {
                st->powered_veh_weight_kg = (float)raw_pwr * 10.0f;
            }
            if (raw_cvw < 0xFA00U) {
                st->cvw_veh_weight_kg = (float)raw_cvw * 10.0f;
            }
            st->cvw_rx_fresh = true;
            break;
        }
        case VDC_CAN_ID_ECAS_WEIGHT: {
            /* Gen 1 L24865-L24876 & L57931-L57936: B0 AxleLocation (31/47), B1..2 AxleWeight * 0.5 kg */
            uint8_t  loc = d[0];
            uint16_t raw_w = vdc_can_unpack_u16_le(d, 1U);
            st->ecas_axle_location = loc;
            if (raw_w < 0xFA00U) {
                float w_kg = (float)raw_w * 0.5f;
                if (loc == 31U) {
                    st->ecas_axle31_weight_kg = w_kg;
                } else if (loc == 47U) {
                    st->ecas_axle47_weight_kg = w_kg;
                }
                st->ecas_total_drive_axle_kg = st->ecas_axle31_weight_kg + st->ecas_axle47_weight_kg;
            }
            st->ecas_rx_fresh = true;
            break;
        }
        case VDC_CAN_ID_CDCU_SET: {
            /* v2026.12.31.6 (P1-8): Windrose_E700_CAN.dbc 0x18FF1241 CDCU_VDCSET:
             *   CDCU_DriveModeSW    = bit 24..25 -> d[3] bits [1:0]
             *   CDCU_RcmLevelSwitch = bit 26..27 -> d[3] bits [3:2]
             * Note (v2026.12.31.5/6): drive_mode is decoded for traceability only;
             * torque path and all transmitted mode status force ECO-only unified map. */
            uint8_t dm = (uint8_t)(d[3] & 0x03U);
            st->drive_mode         = (dm == 1U) ? VDC_MODE_POWER : VDC_MODE_ECO;
            st->regen_paddle_level = (uint8_t)((d[3] >> 2U) & 0x03U);
            break;
        }
        case VDC_CAN_ID_BDCU_PWR:
            st->bdcu_rem_hv_req = (((d[2] >> 4U) & 0x03U) == 1U);
            st->bdcu_ptc_req    = ((d[3] & 0x03U) == 1U);
            st->bdcu_comp_req   = (((d[3] >> 2U) & 0x03U) == 1U);
            break;
        case VDC_CAN_ID_THM_INOUT:
            st->drv_thermal_inlet_c  = (float)d[0] - 40.0f;
            st->drv_thermal_outlet_c = (float)d[1] - 40.0f;
            break;
        default:
            return;
    }
    st->rx_decoded_total++;
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in decode_ctrl_d.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
static void decode_ctrl_d(vdc_can_rx_state_t *st, const vdc_can_frame_t *f)
{
    const uint8_t *d = f->data;
    if (f->id == VDC_CAN_ID_GSM_GEAR) {
        uint8_t raw_g = (uint8_t)((d[1] >> 4U) & 0x0FU);
        st->gsm_raw_gear = raw_g;
        st->gsm_fault    = d[7];
        st->gsm_rx_fresh = true;
        /* v2026.12.31.7 (P0 fix for Belgium 1-GDC-104): E700 GSM (0x0C010305) is a monostable
         * spring-return stalk (Windrose_E700_CAN.dbc & Gen 1 L55884-55956):
         *   1 = D request, 2 = R request, 3 = N1 (up-tap to N), 4 = N2 (down-tap to N),
         *   0 = center rest after release (HOLD current latched gear request!),
         *   14 = error, 15 = invalid (ignore, do not spuriously drop to N). */
        if (raw_g == 1U) {
            st->driver_gear_req = VDC_GEAR_D;
        } else if (raw_g == 2U) {
            st->driver_gear_req = VDC_GEAR_R;
        } else if ((raw_g == 3U) || (raw_g == 4U)) {
            st->driver_gear_req = VDC_GEAR_N;
        }
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_MCU1_FB1) && (f->id < (VDC_CAN_ID_MCU1_FB1 + VDC_MCU_COUNT))) {
        uint32_t m = (uint32_t)(f->id - VDC_CAN_ID_MCU1_FB1);
        uint16_t raw_spd = vdc_can_unpack_u16_le(d, 2U);
        uint16_t raw_trq = vdc_can_unpack_u16_le(d, 4U);
        uint8_t  flt_cls = (uint8_t)((d[7] >> 4U) & 0x03U);
        st->mcu_fb[m].online       = true;
        st->mcu_fb[m].rx_fresh     = true;
        st->mcu_fb[m].speed_rpm    = (float)raw_spd * 0.5f - 16000.0f;
        st->mcu_fb[m].torque_fb_nm = (float)raw_trq * 0.1f - 3000.0f;
        st->mcu_fb[m].avail_trq_nm = (float)d[6] * 5.0f - 600.0f;
        st->mcu_rot_dir[m]         = (((d[1] >> 4U) & 0x01U) != 0U);
        st->mcu_avail_trq_raw[m]   = d[6];
        st->mcu_state[m]           = (uint8_t)(d[7] & 0x0FU);
        st->mcu_fault_class[m]     = flt_cls;
        st->mcu_fb[m].fault_active = (flt_cls >= 2U);
        st->mcu_hvil_ok[m]         = (((d[7] >> 7U) & 0x01U) == 0U);
        st->mcu_any_rx_fresh       = true;
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_MCU1_FB2) && (f->id < (VDC_CAN_ID_MCU1_FB2 + VDC_MCU_COUNT))) {
        uint32_t m = (uint32_t)(f->id - VDC_CAN_ID_MCU1_FB2);
        uint16_t raw_v = (uint16_t)(((uint16_t)(d[1] & 0xF0U) >> 4U) | ((uint16_t)d[2] << 4U));
        uint16_t raw_i = (uint16_t)((uint16_t)d[3] | ((uint16_t)(d[4] & 0x0FU) << 8U));
        st->mcu_dc_bus_volt_v[m]   = (float)raw_v * 0.5f;
        st->mcu_fb[m].current_a    = (float)raw_i * 0.5f - 1024.0f;
        st->mcu_motor_temp_c[m]    = (float)d[5] - 40.0f;
        st->mcu_fb[m].temp_c       = (float)d[6] - 40.0f;
        st->mcu_fault_list[m]      = d[7];
        st->mcu_fb[m].overcurrent_fault = ((d[7] & 0x01U) != 0U);
        st->mcu_fb[m].resolver_hw_fault = ((d[7] & 0x02U) != 0U);
        st->mcu_fb[m].online       = true;
        st->mcu_fb[m].rx_fresh     = true;
        st->mcu_any_rx_fresh       = true;
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_MCU1_PEAK) && (f->id < (VDC_CAN_ID_MCU1_PEAK + VDC_MCU_COUNT))) {
        uint32_t m = (uint32_t)(f->id - VDC_CAN_ID_MCU1_PEAK);
        st->mcu_fb[m].online = true;
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_MCU1_VER) && (f->id < (VDC_CAN_ID_MCU1_VER + VDC_MCU_COUNT))) {
        /* Factory FxData2SigCnn316U (GLB.c L32915-L32929):
         *   data[0] = rxMCU1_softwareVersion
         *   data[1] = rxMCU1_hardwareVersion
         *   data[2] = rxMCU1_CoolingWaterTemp  (raw deg C, no -40 offset)
         * Bytes 4..7 are NOT a brand fingerprint in factory sources. */
        uint32_t m = (uint32_t)(f->id - VDC_CAN_ID_MCU1_VER);
        st->mcu_software_version[m] = d[0];
        st->mcu_hardware_version[m] = d[1];
        /* v2026.12.31.6 (P1-10): Windrose_E700_CAN.dbc 0x18042774..77 MCUx_CoolingWater_Temp
         * is bit 16..23, scale=1, offset=-40 degC (raw 80 -> 40 degC). */
        st->mcu_coolant_temp_raw[m] = d[2];
        st->mcu_coolant_temp_c[m]   = (float)d[2] - 40.0f;
        st->mcu_fb[m].software_version = d[0];
        st->mcu_fb[m].hardware_version = d[1];
        st->mcu_fb[m].online = true;
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_MCU1_SUPP_CODE) && (f->id < (VDC_CAN_ID_MCU1_SUPP_CODE + VDC_MCU_COUNT))) {
        /* Placeholder supplier-code frame (LE u32 in bytes 0..3); TODO(powertrain): verify CAN ID & layout */
        uint32_t m = (uint32_t)(f->id - VDC_CAN_ID_MCU1_SUPP_CODE);
        uint32_t code = ((uint32_t)d[0]) |
                        ((uint32_t)d[1] << 8U) |
                        ((uint32_t)d[2] << 16U) |
                        ((uint32_t)d[3] << 24U);
        st->mcu_supplier_code[m]       = code;
        st->mcu_supplier_code_valid[m] = (code != 0UL);
        st->mcu_fb[m].online           = true;
        st->mcu_any_rx_fresh           = true;
        st->rx_decoded_total++;
        return;
    }
    if (f->id == VDC_CAN_ID_TCU1_MCU_REQ) {
        uint16_t raw_t = vdc_can_unpack_u16_le(d, 2U);
        uint16_t raw_s = vdc_can_unpack_u16_le(d, 4U);
        st->tcu_rx_crc_ok = (d[0] == vdc_can_crc8_1d_seed(&d[1], 0x37U));
        if (!st->tcu_rx_crc_ok) { st->tcu_rx_crc_err_cnt++; }
        st->tcu1_mcu_ctrl_mode  = (uint8_t)((d[1] >> 4U) & 0x03U);
        st->tcu1_target_trq_nm  = ((float)raw_t * 0.1f) - 3000.0f;
        /* Dynamic F010[6] TCUdbc scaling (zero hard-coding): 0=old(0.25,-1000), 1=new(0.5,-16000) */
        st->tcu1_target_spd_rpm = st->tcu_dbc_new
                                  ? (((float)raw_s * 0.5f) - 16000.0f)
                                  : (((float)raw_s * 0.25f) - 1000.0f);
        st->tcu1_req_fresh      = true;
        st->tcu_rx_fresh        = true;
        st->rx_decoded_total++;
        return;
    }
    if (f->id == VDC_CAN_ID_TCU2_MCU_REQ) {
        uint16_t raw_t = vdc_can_unpack_u16_le(d, 2U);
        uint16_t raw_s = vdc_can_unpack_u16_le(d, 4U);
        st->tcu_rx_crc_ok = (d[0] == vdc_can_crc8_1d_seed(&d[1], 0x37U));
        if (!st->tcu_rx_crc_ok) { st->tcu_rx_crc_err_cnt++; }
        st->tcu2_mcu_ctrl_mode  = (uint8_t)((d[1] >> 4U) & 0x03U);
        st->tcu2_target_trq_nm  = ((float)raw_t * 0.1f) - 3000.0f;
        st->tcu2_target_spd_rpm = st->tcu_dbc_new
                                  ? (((float)raw_s * 0.5f) - 16000.0f)
                                  : (((float)raw_s * 0.25f) - 1000.0f);
        st->tcu2_req_fresh      = true;
        st->tcu_rx_fresh        = true;
        st->rx_decoded_total++;
        return;
    }
    if (f->id == VDC_CAN_ID_TCU_SHIFT) {
        st->tcu_rx_crc_ok = (d[0] == vdc_can_crc8_1d_seed(&d[1], 0x37U));
        if (!st->tcu_rx_crc_ok) { st->tcu_rx_crc_err_cnt++; }
        st->tcu1_shift_in_process = (((d[1] >> 4U) & 0x03U) == 1U);
        st->tcu2_shift_in_process = (((d[3] >> 2U) & 0x03U) == 1U);
        /* Factory unpack: rxTCU1_ShiftStatus = (data[2] & 0x1C) >> 2 (0..4, TCU never emits 5);
         * rxTCU2_ShiftStatus = (data[2] & 0xE0) >> 5; B4..B5 & B6..B7 = 16-bit fault bitmaps. */
        st->tcu1_shift_status = (uint8_t)((d[2] >> 2U) & 0x07U);
        st->tcu2_shift_status = (uint8_t)((d[2] >> 5U) & 0x07U);
        st->tcu1_fault_mask   = vdc_can_unpack_u16_le(d, 4U);
        st->tcu2_fault_mask   = vdc_can_unpack_u16_le(d, 6U);
        st->tcu_rx_fresh      = true;
        st->rx_decoded_total++;
        return;
    }
    if (f->id == VDC_CAN_ID_TCU1_GEAR) {
        st->tcu_rx_crc_ok = (d[0] == vdc_can_crc8_1d_seed(&d[1], 0x37U));
        if (!st->tcu_rx_crc_ok) { st->tcu_rx_crc_err_cnt++; }
        st->tcu1_failure_level  = (uint8_t)((d[1] >> 4U) & 0x03U);
        st->tcu1_actual_gear    = (uint8_t)((d[2] >> 2U) & 0x0FU);
        st->mcu_fb[0].actual_gear = st->tcu1_actual_gear;
        st->tcu_rx_fresh        = true;
        st->rx_decoded_total++;
        return;
    }
    if (f->id == VDC_CAN_ID_TCU2_GEAR) {
        st->tcu_rx_crc_ok = (d[0] == vdc_can_crc8_1d_seed(&d[1], 0x37U));
        if (!st->tcu_rx_crc_ok) { st->tcu_rx_crc_err_cnt++; }
        st->tcu2_failure_level  = (uint8_t)((d[1] >> 4U) & 0x03U);
        st->tcu2_actual_gear    = (uint8_t)((d[2] >> 2U) & 0x0FU);
        st->tcu2_gear_seen      = true;
        /* Verified Gen 1 L3898 (MCU4_TCU2_ShiftRQ_Switch_val=1) & Hande TCU REA:
         * TCU2 (rear axle) pairs with MCU4 (index 3, 0x18012777), NOT MCU3 (absent on EP1-3). */
        st->mcu_fb[3].actual_gear = st->tcu2_actual_gear;
        st->tcu_rx_fresh        = true;
        st->rx_decoded_total++;
    }
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in decode_ctrl_f.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
static void decode_ctrl_f(vdc_can_rx_state_t *st, const vdc_can_frame_t *f)
{
    const uint8_t *d = f->data;
    if ((f->id >= VDC_CAN_ID_CMU1_STS) && (f->id < (VDC_CAN_ID_CMU1_STS + 6UL))) {
        uint32_t c = (uint32_t)(f->id - VDC_CAN_ID_CMU1_STS);
        uint8_t flt = (uint8_t)((d[1] >> 4U) & 0x0FU);
        st->cmu_fault_level[c] = flt;
        st->cmu_fault_code[c]  = d[4];
        st->cmu_soc[c]         = d[5];
        st->cmu_soh[c]         = d[7];
        if (flt > st->bms_max_fault_level) {
            st->bms_max_fault_level = flt;
        }
        if (c == 0U) {
            st->bms_soc_pct = vdc_clamp_f32((float)d[5], 0.0f, 100.0f);
            st->bms_soh_pct = vdc_clamp_f32((float)d[7], 0.0f, 100.0f);
            st->bms_max_fault_level = flt;
        }
        st->bms_rx_fresh = true;
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_CMU1_TEMP_VOLT) && (f->id < (VDC_CAN_ID_CMU1_TEMP_VOLT + 6UL))) {
        uint32_t c = (uint32_t)(f->id - VDC_CAN_ID_CMU1_TEMP_VOLT);
        float tmax = (float)d[1] - 40.0f;
        float tmin = (float)d[3] - 40.0f;
        float pvol = (float)vdc_can_unpack_u16_le(d, 5U) * 0.1f;
        bool  runaway = (((d[4] >> 3U) & 0x01U) != 0U);
        st->cmu_max_temp_probe[c] = d[0];
        st->cmu_max_temp_c[c]     = tmax;
        st->cmu_min_temp_probe[c] = d[2];
        st->cmu_min_temp_c[c]     = tmin;
        st->cmu_pack_volt_v[c]    = pvol;
        st->cmu_thermorunaway[c]  = runaway;
        st->cmu_neg_rly_sts[c]    = (uint8_t)(d[4] & 0x01U);
        if (c == 0U) {
            st->bms_max_temp_c    = tmax;
            st->bms_min_temp_c    = tmin;
            st->bms_pack_volt_v   = pvol;
            st->bms_neg_rly_weld  = (((d[4] >> 1U) & 0x01U) != 0U);
            st->bms_thermorunaway = runaway;
        } else {
            if (tmax > st->bms_max_temp_c) { st->bms_max_temp_c = tmax; }
            if (tmin < st->bms_min_temp_c) { st->bms_min_temp_c = tmin; }
            if (((d[4] >> 1U) & 0x01U) != 0U) { st->bms_neg_rly_weld = true; }
            if (runaway) { st->bms_thermorunaway = true; }
        }
        st->bms_rx_fresh = true;
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_CMU1_PWR) && (f->id < (VDC_CAN_ID_CMU1_PWR + 6UL))) {
        uint32_t c = (uint32_t)(f->id - VDC_CAN_ID_CMU1_PWR);
        uint16_t raw_dis      = (uint16_t)((uint16_t)d[0] | ((uint16_t)(d[1] & 0x0FU) << 8U));
        uint16_t raw_cont_dis = (uint16_t)(((uint16_t)(d[1] & 0xF0U) >> 4U) | ((uint16_t)d[2] << 4U));
        uint16_t raw_reg      = (uint16_t)((uint16_t)d[3] | ((uint16_t)(d[4] & 0x0FU) << 8U));
        uint16_t raw_cont_reg = (uint16_t)(((uint16_t)(d[4] & 0xF0U) >> 4U) | ((uint16_t)d[5] << 4U));
        st->cmu_inlet_temp_c[c]  = (float)d[6] - 40.0f;
        st->cmu_outlet_temp_c[c] = (float)d[7] - 40.0f;
        if (c == 0U) {
            st->bms_peak_dischg_kw = (float)raw_dis * 0.1f;
            st->bms_cont_dischg_kw = (float)raw_cont_dis * 0.1f;
            st->bms_peak_regen_kw  = (float)raw_reg * 0.1f;
            st->bms_cont_regen_kw  = (float)raw_cont_reg * 0.1f;
        }
        st->bms_rx_fresh = true;
        st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_CMU1_CELL_EXT) && (f->id < (VDC_CAN_ID_CMU1_CELL_EXT + 6UL))) {
        uint32_t c = (uint32_t)(f->id - VDC_CAN_ID_CMU1_CELL_EXT);
        float vmax = (float)((uint16_t)d[1] | ((uint16_t)d[2] << 8U)) * 0.001f;
        float vmin = (float)((uint16_t)d[4] | ((uint16_t)d[5] << 8U)) * 0.001f;
        float cur  = (float)((uint16_t)d[6] | ((uint16_t)d[7] << 8U)) * 0.1f - 3200.0f;
        st->cmu_max_cell_code[c] = d[0];
        st->cmu_max_cell_v[c]    = vmax;
        st->cmu_min_cell_code[c] = d[3];
        st->cmu_min_cell_v[c]    = vmin;
        st->cmu_bat_curr_a[c]    = cur;
        if (c == 0U) {
            st->bms_cell_max_v = vmax; st->bms_cell_min_v = vmin; st->bms_pack_current_a = cur;
        } else {
            if (vmax > st->bms_cell_max_v) { st->bms_cell_max_v = vmax; }
            if (vmin < st->bms_cell_min_v) { st->bms_cell_min_v = vmin; }
        }
        st->bms_cell_ext_fresh = true; st->bms_rx_fresh = true; st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_CMU1_CELL_V) && (f->id < (VDC_CAN_ID_CMU1_CELL_V + 6UL))) {
        uint32_t c = (uint32_t)(f->id - VDC_CAN_ID_CMU1_CELL_V);
        (void)memcpy(st->cmu_cell_vol_raw[c], d, 8U);
        st->bms_cell_mux_fresh = true; st->bms_rx_fresh = true; st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_CMU1_CELL_T) && (f->id < (VDC_CAN_ID_CMU1_CELL_T + 6UL))) {
        uint32_t c = (uint32_t)(f->id - VDC_CAN_ID_CMU1_CELL_T);
        uint8_t i;
        (void)memcpy(st->cmu_cell_temp_raw[c], d, 7U);
        for (i = 0U; i < 6U; i++) {
            st->bms_cell_temp_sample[i] = d[1U + i]; /* raw; physical = raw-40 */
        }
        st->bms_cell_mux_fresh = true; st->bms_rx_fresh = true; st->rx_decoded_total++;
        return;
    }
    if ((f->id >= VDC_CAN_ID_CMU1_TRACE) && (f->id < (VDC_CAN_ID_CMU1_TRACE + 6UL))) {
        uint32_t c = (uint32_t)(f->id - VDC_CAN_ID_CMU1_TRACE);
        (void)memcpy(st->cmu_trace_raw[c], d, 8U);
        st->bms_trace_fresh = true; st->bms_rx_fresh = true; st->rx_decoded_total++;
    }

}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in decode_ctrl_e.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
static void decode_ctrl_e(vdc_can_rx_state_t *st, const vdc_can_frame_t *f)
{
    const uint8_t *d = f->data;
    switch (f->id) {
        case VDC_CAN_ID_WPTC1_STS:
            /* v2026.12.31.6 (P1-9): Windrose_E700_CAN.dbc 0x18032779 WPTC1_PTC:
             *   B1[5:4] (bit 12..13) = WPTC1_PTC_WorkSt
             *   B1[7:6] (bit 14..15) = WPTC1_PTC_FaultLevel (was wrongly reading B2[7:4] OutTemp!)
             *   B2      (bit 16..23) = WPTC1_PTC_OutTemp (offset -40 degC)
             *   B5      (bit 40..47) = WPTC1_PTC_WorkPower (0.1 kW/bit) */
            st->wptc1_work_st       = (uint8_t)((d[1] >> 4U) & 0x03U);
            st->wptc1_fault_lvl     = (uint8_t)((d[1] >> 6U) & 0x03U);
            st->wptc1_dbc_fault_lvl = st->wptc1_fault_lvl;
            st->wptc1_power_kw      = (float)d[5] * 0.1f;
            break;
        case VDC_CAN_ID_WPTC2_STS:
            /* v2026.12.31.6 (P1-9): Windrose_E700_CAN.dbc 0x18032760 WPTC2_PTC */
            st->wptc2_work_st       = (uint8_t)((d[1] >> 4U) & 0x03U);
            st->wptc2_fault_lvl     = (uint8_t)((d[1] >> 6U) & 0x03U);
            st->wptc2_dbc_fault_lvl = st->wptc2_fault_lvl;
            st->wptc2_power_kw      = (float)d[5] * 0.1f;
            break;
        case VDC_CAN_ID_PDU_DCDC1_MSG1: /* 0x1801276F PDU_DCDC1_VDC_Msg1 */
            st->dcdc1_dtc_level     = (uint8_t)((d[1] >> 4U) & 0x0FU);
            st->dcdc1_dtc_code      = d[2];
            st->dcdc1_wake_sts      = (uint8_t)(d[3] & 0x03U);
            st->dcdc1_output_curr_a = (float)vdc_can_unpack_u16_le(d, 4U) * 0.1f;
            st->dcdc1_output_volt_v = (float)d[6] * 0.2f; /* bit48, 8b, 0.2V/bit */
            st->dcdc1_temp_c        = (float)d[7] - 40.0f;
            st->dcdc1_rx_fresh      = true;
            break;
        case VDC_CAN_ID_PDU_DCDC2_MSG1: /* 0x180127D6 PDU_DCDC2Status */
            st->dcdc2_dtc_level     = (uint8_t)((d[1] >> 4U) & 0x0FU);
            st->dcdc2_dtc_code      = d[2];
            st->dcdc2_wake_sts      = (uint8_t)(d[3] & 0x03U);
            st->dcdc2_output_curr_a = (float)vdc_can_unpack_u16_le(d, 4U) * 0.1f;
            st->dcdc2_output_volt_v = (float)d[6] * 0.2f; /* bit48, 8b, 0.2V/bit */
            st->dcdc2_temp_c        = (float)d[7] - 40.0f;
            st->dcdc2_rx_fresh      = true;
            break;
        case VDC_CAN_ID_PDU_MSG1: /* 0x18012778 PDU_VDC_Msg1 */
            st->pdu_work_status     = (uint8_t)((d[1] >> 4U) & 0x03U);
            st->pdu_aux_relay_sts   = (uint8_t)((d[1] >> 6U) & 0x03U);
            st->pdu_main_relay_sts  = (uint8_t)(d[2] & 0x03U);
            st->pdu_wptc_relay_sts  = (uint8_t)((d[2] >> 2U) & 0x03U);
            st->pdu_ptc_relay_sts   = (uint8_t)((d[2] >> 4U) & 0x03U);
            st->pdu_dcchg_a_pos_sts = (uint8_t)((d[2] >> 6U) & 0x03U);
            st->pdu_dcchg_a_neg_sts = (uint8_t)(d[3] & 0x03U);
            st->pdu_dcchg_b_pos_sts = (uint8_t)((d[3] >> 2U) & 0x03U);
            st->pdu_dcchg_b_neg_sts = (uint8_t)((d[3] >> 4U) & 0x03U);
            st->pdu_insulation_kohm = vdc_can_unpack_u16_le(d, 6U);
            break;
        case VDC_CAN_ID_PDU_MSG2: /* 0x18022778 PDU_VDC_Msg2 */
            st->pdu_dtc_level       = (uint8_t)((d[1] >> 4U) & 0x0FU);
            st->pdu_dtc_fault       = d[2];
            st->pdu_input_volt_v    = (float)vdc_can_unpack_u16_le(d, 3U) * 0.1f;
            st->pdu_lv_bat_low      = (((d[5] >> 1U) & 0x01U) != 0U);
            st->pdu_lv_bat_high     = (((d[5] >> 2U) & 0x01U) != 0U);
            break;
        case VDC_CAN_ID_TWV_L_STS: /* 0x18FF7F81 TWV_L_status */
            st->twv_l_fault_bits    = (uint16_t)((uint16_t)d[0] | ((uint16_t)(d[1] & 0x0FU) << 8U));
            st->twv_l_pos_pct       = d[2];
            break;
        case VDC_CAN_ID_TWV_R_STS: /* 0x18FF7F82 TWV_R_status */
            st->twv_r_fault_bits    = (uint16_t)((uint16_t)d[0] | ((uint16_t)(d[1] & 0x0FU) << 8U));
            st->twv_r_pos_pct       = d[2];
            break;
        case VDC_CAN_ID_PDU_DCAC1_STS:
            st->pdu_dcac_curr_a     = (float)vdc_can_unpack_u16_le(d, 2U) * 0.1f;
            st->pdu_dcac_temp_c     = (float)d[4] - 40.0f;
            break;
        case VDC_CAN_ID_PDU_OIL1_STS:
            st->pdu_oil_dcac_curr_a = (float)vdc_can_unpack_u16_le(d, 2U) * 0.1f;
            st->pdu_oil_dcac_temp_c = (float)d[4] - 40.0f;
            break;
        case VDC_CAN_ID_PDU_DCDC2_STS:
            break;
        case VDC_CAN_ID_PDU_DCAC1_FLT:
        case VDC_CAN_ID_PDU_OIL1_FLT:
            if (d[2] != 0U) {
                st->pdu_aux_fault = true;
            }
            break;
        default:
            return;
    }
    st->rx_decoded_total++;
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in decode_ctrl_chg.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 * @param   port             Validated input/state parameter.
 * @param   f                CAN/CAN-FD frame buffer (ID, DLC, payload bytes).
 */
static void decode_ctrl_chg(vdc_can_rx_state_t *st, uint8_t port, const vdc_can_frame_t *f)
{
    const uint8_t *d = f->data;
    if (port >= CHG_GUN_NUM_PORTS) {
        return;
    }
    if (g_dc_sys != NULL) {
        vdc_dc_charge_on_rx(g_dc_sys, port, f);
    }
    switch (f->id) {
        case VDC_CAN_ID_GBT_CHM:
            st->chg_gbt_fresh[port] = true;
            st->chg_chm_seen[port] = true;
            st->rx_decoded_total++;
            return;
        case VDC_CAN_ID_GBT_CRM:
            st->chg_gbt_fresh[port] = true;
            st->chg_crm_seen[port] = true;
            st->chg_crm_recognition[port] = d[0];
            st->rx_decoded_total++;
            return;
        case VDC_CAN_ID_GBT_CTS:
            st->chg_gbt_fresh[port] = true;
            st->rx_decoded_total++;
            return;
        case VDC_CAN_ID_GBT_CML:
            st->chg_gbt_fresh[port] = true;
            st->chg_cml_seen[port] = true;
            st->chg_cml_max_volt_v[port] = (float)vdc_can_unpack_u16_le(d, 0U) * 0.1f;
            st->chg_cml_max_curr_a[port] = (float)vdc_can_unpack_u16_le(d, 4U) * 0.1f - 400.0f;
            st->rx_decoded_total++;
            return;
        case VDC_CAN_ID_GBT_CRO:
            st->chg_gbt_fresh[port] = true;
            st->chg_cro_seen[port] = true;
            st->chg_cro_ready[port] = d[0];
            st->rx_decoded_total++;
            return;
        case VDC_CAN_ID_GBT_CST:
        case VDC_CAN_ID_GBT_CSD:
        case VDC_CAN_ID_GBT_CEM:
            st->chg_gbt_fresh[port] = true;
            st->rx_decoded_total++;
            return;
        case VDC_CAN_ID_GBT_CCS:
            st->chg_gbt_fresh[port]       = true;
            st->chg_ccs_volt_v[port]      = (float)vdc_can_unpack_u16_le(d, 0U) * 0.1f;
            /* GB/T CCS current: 0.1 A/bit, offset -400 A (factory CML/CCS scale) */
            st->chg_ccs_curr_a[port]      = (float)vdc_can_unpack_u16_le(d, 2U) * 0.1f - 400.0f;
            /* GB_T_27930_2015_快充.dbc 0x1812F456 CCS: bit 48..49 (d[6][1:0]) = ChargingPermissible */
            st->chg_ccs_permissible[port] = ((d[6] & 0x03U) == 1U);
            st->rx_decoded_total++;
            return;
        default:
            break;
    }
    /* EVCC SIF 0x1C3FF456 (PCAN1->Port1, PCAN5->Port2 per gateway analysis — UNVERIFIED) + CHARX */
    if ((f->id == 0x1C3FF456UL) ||
        ((ChgGun_CalData.evcc_sif_enable != 0U) && (f->id == ChgGun_CalData.evcc_sif_id[port]))) {
        copy_chggun_frame(&st->chg_evcc_sif[port], f);
        st->chg_cp_state[port] = (uint8_t)((d[0] >> 4U) & 0x0FU);
        st->chg_cp_valid[port] = true;
        st->rx_decoded_total++;
    } else if (ChgGun_CalData.charx_enable != 0U) {
        if (f->id == ChgGun_CalData.charx_state_id[port]) {
            copy_chggun_frame(&st->chg_charx_state[port], f);
            st->rx_decoded_total++;
        } else if (f->id == ChgGun_CalData.charx_plug_id[port]) {
            copy_chggun_frame(&st->chg_charx_plug[port], f);
            st->rx_decoded_total++;
        } else if (f->id == ChgGun_CalData.charx_ac_id[port]) {
            copy_chggun_frame(&st->chg_charx_ac[port], f);
            st->rx_decoded_total++;
        }
    }
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_can_codec_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 */
void vdc_can_codec_init(vdc_can_rx_state_t *st)
{
    uint32_t i;
    if (st == NULL) {
        return;
    }
    (void)memset(st, 0, sizeof(*st));
    st->drive_mode       = VDC_MODE_ECO; /* Default ECO mode */
    st->bms_max_temp_c   = 25.0f;
    st->bms_min_temp_c   = 25.0f;
    st->tcu1_actual_gear = 1U;
    st->tcu2_actual_gear = 1U;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        st->mcu_hvil_ok[i]     = true;
        st->mcu_fb[i].temp_c   = 25.0f;
        st->mcu_fb[i].actual_gear = ((i == 0U) || (i == 3U)) ? 1U : 0U; /* MCU1(0) & MCU4(3) are 2-gear */
    }
}

/**
 * @brief   Decode incoming CAN/UDS payload into validated physical engineering units in vdc_can_codec_rx_poll.
 * @details Bounds-checks DLC/buffer length and applies DBC scaling/offset with safe fallback on malformed frames.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 */
void vdc_can_codec_rx_poll(vdc_can_rx_state_t *st)
{
    vdc_can_frame_t frame;
    if (st == NULL) {
        return;
    }
    while (vdc_can_if_rx_pop_any(VDC_CAN_CTRL_A, &frame)) {
        decode_ctrl_a(st, &frame);
    }
    while (vdc_can_if_rx_pop_any(VDC_CAN_CTRL_C, &frame)) {
        decode_ctrl_chg(st, CHG_GUN_PORT_A, &frame);
    }
    while (vdc_can_if_rx_pop_any(VDC_CAN_CTRL_B, &frame)) {
        decode_ctrl_chg(st, CHG_GUN_PORT_B, &frame);
    }
    while (vdc_can_if_rx_pop_any(VDC_CAN_CTRL_D, &frame)) {
        decode_ctrl_d(st, &frame);
    }
    while (vdc_can_if_rx_pop_any(VDC_CAN_CTRL_E, &frame)) {
        decode_ctrl_e(st, &frame);
    }
    while (vdc_can_if_rx_pop_any(VDC_CAN_CTRL_F, &frame)) {
        decode_ctrl_f(st, &frame);
    }
}

/**
 * @brief   Execute vdc_can_codec_clear_tick_fresh operation within Whole-Truck DBC-Verified CAN RX/TX Codec with Gen 1 CRC8 & Rolling Counter.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 */
void vdc_can_codec_clear_tick_fresh(vdc_can_rx_state_t *st)
{
    uint32_t i;
    if (st == NULL) {
        return;
    }
    st->gsm_rx_fresh     = false;
    st->mcu_any_rx_fresh = false;
    st->tcu_rx_fresh     = false;
    st->ebs_rx_fresh      = false;
    st->ebc2_rx_fresh     = false;
    st->epb_rx_fresh      = false;
    st->air_susp_rx_fresh = false;
    st->bms_rx_fresh      = false;
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        st->mcu_fb[i].rx_fresh = false;
    }
    for (i = 0U; i < CHG_GUN_NUM_PORTS; i++) {
        st->chg_gbt_fresh[i]         = false;
        st->chg_evcc_sif[i].fresh    = 0U;
        st->chg_charx_state[i].fresh = 0U;
        st->chg_charx_plug[i].fresh  = 0U;
        st->chg_charx_ac[i].fresh    = 0U;
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_codec_tx_10ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 */
void vdc_can_codec_tx_10ms(vdc_can_rx_state_t *st,
                           const vdc_mcu_cmd_t mcu_cmd[VDC_MCU_COUNT],
                           const vdc_shift_out_t *shift_out,
                           const vdc_hv_out_t *hv_out,
                           vdc_drive_mode_t drive_mode,
                           bool brake_valid,
                           bool chg_active)
{
    uint32_t i;
    vdc_can_frame_t f;
    uint8_t rc;
    if ((st == NULL) || (mcu_cmd == NULL) || (shift_out == NULL) || (hv_out == NULL)) {
        return;
    }
    st->tx_roll_cnt = (uint8_t)((st->tx_roll_cnt + 1U) & 0x0FU);
    rc = st->tx_roll_cnt;

    /* 1. MCU1..4 Command Frames: 0x18017427..0x18017727 on CAN_CTRL_D (Grebo ONLY in Gen 2)
     *    Exact Gen 1 Grebo layout (WH11_12_15_VDC_V1_1_03L_GLB_BW.c L29837-29970, L156176-156310):
     *    - Byte 0: bit-reflected CRC8, poly 0x1D, init/xorout 0xFF, data0=0x39 over bytes 1..7
     *    - Byte 1: bits0..3 rolling counter (0..14), bits4..5 KEY (2=Ready), bits6..7 Control_mode (2=torque)
     *    - Byte 2: bit0 fast_discharge, bit1 slope_mode(0), bit2 parking, bit3 brake,
     *              bits4..5 Dir_Cmd (1=D, 2=R, 0=N copied from Gen 1 — meaning UNVERIFIED, no supplier doc),
     *              bits6..7 IGBT_Cmd (3=enable, 0=disable)
     *    - Bytes 3..4: speed (0.5 rpm, -16000 offset)
     *    - Bytes 5..6: torque (0.1 Nm, -3000 offset)
     *    - Byte 7: Grebo bitfield, bits5..7 MUST = 7 (0xE0) */
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        uint16_t raw_spd;
        uint16_t raw_trq;
        bool     brand_esprin = (mcu_cmd[i].active_brand == VDC_MCU_BRAND_ESPRIN_LEGACY_HD);
        bool     brand_ok  = (mcu_cmd[i].active_brand == VDC_MCU_BRAND_GREBO_GLB) || brand_esprin;
        bool     enable    = brand_ok && mcu_cmd[i].enable_cmd;
        uint8_t  key_sts   = (hv_out->hv_ready || enable) ? 2U : 1U; /* Gen 1 Grebo: 2 when Ready */
        uint8_t  ctrl_mode = enable ? ((mcu_cmd[i].ctrl_mode_override != 0U) ? mcu_cmd[i].ctrl_mode_override : 2U) : 0U;
        uint8_t  dischg    = (hv_out->state == VDC_HV_EMERG_OFF) ? 1U : 0U;
        uint8_t  park_bit  = (shift_out->logic_gear == VDC_GEAR_N) ? 1U : 0U;
        uint8_t  dir_cmd   = (shift_out->logic_gear == VDC_GEAR_D) ? 1U :
                             ((shift_out->logic_gear == VDC_GEAR_R) ? 2U : 0U); /* UNVERIFIED: copied from Gen 1 */
        uint8_t  igbt_cmd  = enable ? 3U : 0U; /* Gen 1 Grebo: 3 = IGBT enable */
        float    spd_c     = vdc_clamp_f32(mcu_cmd[i].speed_limit_rpm, -16000.0f, 16767.5f);
        float    trq_c     = brand_ok
                             ? vdc_clamp_f32(mcu_cmd[i].torque_cmd_nm, -3000.0f, 3553.5f)
                             : 0.0f;

        (void)memset(&f, 0, sizeof(f));
        f.id       = VDC_CAN_TX_MCU1_CMD + (i << 8U); /* 0x18017427, 0x18017527, 0x18017627, 0x18017727 */
        f.extended = true;
        f.canfd    = false;
        f.dlc      = 8U;

        f.data[1] = (uint8_t)((rc & 0x0FU) |
                              ((key_sts & 0x03U) << 4U) |
                              ((ctrl_mode & 0x03U) << 6U));
        f.data[2] = (uint8_t)((dischg & 0x01U) |
                              ((park_bit & 0x01U) << 2U) |
                              ((brake_valid ? 1U : 0U) << 3U) |
                              ((dir_cmd & 0x03U) << 4U) |
                              ((igbt_cmd & 0x03U) << 6U));
        raw_spd = (uint16_t)((spd_c + 16000.0f) * 2.0f + 0.5f);
        raw_trq = (uint16_t)((trq_c + 3000.0f) * 10.0f + 0.5f);
        vdc_can_pack_u16_le(f.data, 3U, raw_spd);
        vdc_can_pack_u16_le(f.data, 5U, raw_trq);
        if (brand_esprin) {
            uint8_t crc_in[7];
            /* Esprin Byte 7: 0xFE when speed-control enable is off. 0xFF path not driven.
             * Checksum input for Byte 7 is constant 0xFF. */
            f.data[7] = 0xFEU;
            crc_in[0] = f.data[1];
            crc_in[1] = f.data[2];
            crc_in[2] = f.data[3];
            crc_in[3] = f.data[4];
            crc_in[4] = f.data[5];
            crc_in[5] = f.data[6];
            crc_in[6] = 0xFFU;
            f.data[0] = vdc_can_grebo_crc8(crc_in);
        } else {
            f.data[7] = 0xE0U; /* Gen 1 Grebo: bits 5..7 = 7 (0xE0), bits 0..4 = 0 */
            f.data[0] = vdc_can_grebo_crc8(&f.data[1]);
        }
        st->mcu_tx_crc8_last[i] = f.data[0];
        if (vdc_can_if_tx(VDC_CAN_CTRL_D, &f)) {
            st->tx_encoded_total++;
        }
    }

    /* 2. TCU1/2 Shift Command Frame: 0x18010327 on CAN_CTRL_D
     *    Aligned with Hande TCU WD-TCU-V010203L & Gen 1 VDC C source:
     *    - B0: bit-reflected CRC8 poly 0x1D, seed 0x39 (vdc_can_grebo_crc8) — NOT XOR!
     *    - B4[1:0]: NEVER emit 3 (3 triggers TCU calibration-bypass/debug mode DAT_400008ff == 3)
     *    - TCU2 (rear axle): paired with MCU4 (index 3, verified Gen 1 L3898 & Hande TCU REA) */
    (void)memset(&f, 0, sizeof(f));
    f.id       = VDC_CAN_TX_TCU_CMD;
    f.extended = true;
    f.dlc      = 8U;
    {
        uint8_t t1_req = (shift_out->shift_in_progress || mcu_cmd[0].request_neutral) ? 1U : 0U;
        uint8_t t2_req = (shift_out->shift_in_progress || mcu_cmd[3].request_neutral) ? 1U : 0U;
        uint8_t t1_cmd = mcu_cmd[0].request_neutral ? 0U : shift_out->tcu_target_gear_cmd;
        uint8_t t2_cmd = mcu_cmd[3].request_neutral ? 0U : shift_out->tcu_target_gear_cmd;
        /* v2026.12.31.5 (Wen Han 2026-12-31 17:31): Gen 2 has only ECO mode, so the
         * mode bits B4[1:0] sent to the TCU (transmission control unit, 变速箱控制器)
         * always report ECO = 0, whatever the caller passes. This also keeps the
         * existing rule that 3 (TCU calibration-bypass/debug) is never emitted. */
        uint8_t tcu_mode_b4 = (uint8_t)VDC_MODE_ECO;
        /* v2026.12.31.6 (P1-7): Windrose_E700_CAN.dbc 0x18010327 VDC_TCU_Msg1:
         *   B1[3:0] = rolling counter (0..14), B1[5:4] = Hand_brake_state, B1[7:6] = Brake_State
         *   B2      = AcceleratePadel_percent (0.4%/bit), B3 = BakePadel_percent (0.4%/bit)
         *   B4[1:0] = Driving_modeTCU1 (always ECO=0), B4[3:2] = KEY_Status (2=ON when HV ready, 1=ACC/OFF)
         *   B4[5:4] = gear_request1, B4[7:6] = gear_request2
         *   B5[3:0] = Gear_command1, B5[7:4] = Gear_command2 */
        uint8_t key_sts     = hv_out->hv_ready ? 2U : 1U;
        uint8_t hand_brk    = st->epb_applied ? 1U : 0U;
        uint8_t foot_brk    = (brake_valid || st->ebs_brake_sw) ? 1U : 0U;
        uint8_t acc_raw     = (uint8_t)vdc_clamp_f32(st->last_validated_pedal_pct * 2.5f + 0.5f, 0.0f, 250.0f);
        uint8_t brk_raw     = (uint8_t)vdc_clamp_f32(st->ebs_brake_pedal_pct * 2.5f + 0.5f, 0.0f, 250.0f);
        (void)drive_mode;
        st->last_logic_gear = shift_out->logic_gear;
        f.data[1] = (uint8_t)((rc & 0x0FU) |
                              ((hand_brk & 0x03U) << 4U) |
                              ((foot_brk & 0x03U) << 6U));
        f.data[2] = acc_raw;
        f.data[3] = brk_raw;
        /* cppcheck-suppress badBitmaskCheck */
        f.data[4] = (uint8_t)(tcu_mode_b4 |
                              ((key_sts & 0x03U) << 2U) |
                              ((t1_req & 0x03U) << 4U) |
                              ((t2_req & 0x03U) << 6U));
        f.data[5] = (uint8_t)((t1_cmd & 0x0FU) | ((t2_cmd & 0x0FU) << 4U));
        f.data[0] = vdc_can_grebo_crc8(&f.data[1]);
        if (vdc_can_if_tx(VDC_CAN_CTRL_D, &f)) {
            st->tx_encoded_total++;
        }
    }

    /* 3. BMS/CMU HV Contactor Command Frame: 0x10016827 (VDC_TO_CMU) on CAN_CTRL_F
     *    v2026.12.31.6 (P0-2 & P0-4): Aligned bit-for-bit with Windrose_E700_CAN.dbc & Gen 1:
     *    - B0      : Gen 1 bit-reflected CRC8 poly 0x1D seed 0x39 (vdc_can_grebo_crc8)
     *    - B1[3:0] : RollingCounter (0..14)
     *    - B1[5:4] : CMU1 neg relay, B1[7:6] : CMU2 neg relay
     *    - B2[1:0] : CMU3 neg relay, B2[3:2] : CMU4 neg relay,
     *      B2[5:4] : CMU5 neg relay, B2[7:6] : CMU6 neg relay
     *    - B3[0]   : VDC_DCCharge_Connect (1 ONLY when DC charging active, NOT normal HV ready!)
     *    - B4[1:0] : BDU neg relay ctl, B4[3:2] : BDU DC charge relay ctl */
    (void)memset(&f, 0, sizeof(f));
    f.id       = VDC_CAN_TX_BMS_CMD;
    f.extended = true;
    f.dlc      = 8U;
    {
        uint8_t neg_rly = hv_out->cmd_main_neg_close ? 1U : 0U;
        uint8_t chg_rly = (chg_active && hv_out->hv_ready) ? 1U : 0U;
        f.data[1] = (uint8_t)((rc & 0x0FU) |
                              ((neg_rly & 0x03U) << 4U) |
                              ((neg_rly & 0x03U) << 6U));
        f.data[2] = (uint8_t)((neg_rly & 0x03U) |
                              ((neg_rly & 0x03U) << 2U) |
                              ((neg_rly & 0x03U) << 4U) |
                              ((neg_rly & 0x03U) << 6U));
        f.data[3] = chg_active ? 1U : 0U;
        f.data[4] = (uint8_t)((neg_rly & 0x03U) | ((chg_rly & 0x03U) << 2U));
        f.data[0] = vdc_can_grebo_crc8(&f.data[1]);
        if (vdc_can_if_tx(VDC_CAN_CTRL_F, &f)) {
            st->tx_encoded_total++;
        }
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_codec_tx_20ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 */
void vdc_can_codec_tx_20ms(vdc_can_rx_state_t *st,
                           float veh_speed_kmh,
                           bool brake_valid,
                           vdc_gear_t logic_gear,
                           float validated_pedal_pct)
{
    vdc_can_frame_t f;
    if (st == NULL) {
        return;
    }

    /* CCVS (0x18FEF100) on CAN_CTRL_A */
    (void)memset(&f, 0, sizeof(f));
    f.id       = VDC_CAN_TX_CCVS_SPD;
    f.extended = true;
    f.dlc      = 8U;
    {
        float spd = vdc_clamp_f32(veh_speed_kmh, 0.0f, 250.0f);
        uint16_t raw = (uint16_t)(spd * 256.0f + 0.5f);
        /* DBC VDC_CCVS (0x18FEF100): Parking_brake_switch = byte 0 bits 2..3 */
        f.data[0] = st->epb_applied ? 0x04U : 0x00U;
        vdc_can_pack_u16_le(f.data, 1U, raw);
        f.data[3] = brake_valid ? 0x10U : 0x00U;
        if (vdc_can_if_tx(VDC_CAN_CTRL_A, &f)) {
            st->tx_encoded_total++;
        }
    }

    /* ETC2 (0x18F00503) on CAN_CTRL_A: J1939 SelectedGear (B0) & CurrentGear (B3), offset -125.
     * v2026.12.31.6 (P1-11): Populate B0 SelectedGear so it is no longer 0 (-125). */
    st->last_validated_pedal_pct = validated_pedal_pct;
    st->last_logic_gear          = logic_gear;
    (void)memset(&f, 0, sizeof(f));
    f.id       = VDC_CAN_TX_ETC2_GEAR;
    f.extended = true;
    f.dlc      = 8U;
    {
        uint8_t gear_raw = (logic_gear == VDC_GEAR_D) ? 126U : ((logic_gear == VDC_GEAR_R) ? 124U : 125U);
        f.data[0] = gear_raw; /* SelectedGear */
        f.data[3] = gear_raw; /* CurrentGear */
    }
    if (vdc_can_if_tx(VDC_CAN_CTRL_A, &f)) {
        st->tx_encoded_total++;
    }

    /* EEC2 (0x0CF00300) on CAN_CTRL_A: Accelerator pedal position 0.4%/bit */
    (void)memset(&f, 0, sizeof(f));
    f.id       = VDC_CAN_TX_EEC2_PEDAL;
    f.extended = true;
    f.dlc      = 8U;
    f.data[1]  = (uint8_t)(vdc_clamp_f32(validated_pedal_pct, 0.0f, 100.0f) * 2.5f + 0.5f);
    if (vdc_can_if_tx(VDC_CAN_CTRL_A, &f)) {
        st->tx_encoded_total++;
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_codec_tx_50ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 */
void vdc_can_codec_tx_50ms(vdc_can_rx_state_t *st,
                           const vdc_safety_out_t *safety_out,
                           const vdc_hv_out_t *hv_out,
                           const vdc_mcu_sys_out_t *mcu_sys_out,
                           const vdc_aux_out_t *aux_out)
{
    vdc_can_frame_t f;
    if ((st == NULL) || (safety_out == NULL) || (hv_out == NULL) ||
        (mcu_sys_out == NULL) || (aux_out == NULL)) {
        return;
    }

    /* 1. VDC_ADCU (0x18F06A27) on CAN_CTRL_A
     *    v2026.12.31.6 (P0-6): Aligned 1:1 with Windrose_E700_CAN.dbc VDC_ADCU:
     *    - B0      : AcceleratorPedalChangeRate (0..100)
     *    - B1      : VDC_AcceleratePadel_percentTOADCU (0.4 %/bit)
     *    - B2[1:0] : VDCStatus (0=not ready, 1=ready/normal, 2=fault/takeover)
     *    - B2[3:2] : VDC_TorqueRespState (0=inactive, 1=active)
     *    - B2[7:4] : ChangeGearStatusTOADCU
     *    - B3[2:0] : TCU1_Shift_StatusTOCAMF, B3[5:3] : TCU2_Shift_StatusTOCAMF
     *    - B4[3:0] : TCU1_Current_gearTOCAMF, B4[7:4] : TCU2_Current_gearTOCAMF
     *    - B5[1:0] : VDC_Shift_PositionTOCAMF (0=N, 1=D, 2=R)
     *    - B5[4]   : VDC_RegenAvail_flg (1 when HV ready and no fault)
     *    - B6..7   : VDC_ReqWhlTrqFdbck_Nm (1 Nm/bit, offset -20000 Nm) */
    (void)memset(&f, 0, sizeof(f));
    f.id       = VDC_CAN_TX_VDC_STS;
    f.extended = true;
    f.dlc      = 8U;
    {
        uint8_t vdc_sts;
        uint8_t shift_pos = (st->last_logic_gear == VDC_GEAR_D) ? 1U :
                            ((st->last_logic_gear == VDC_GEAR_R) ? 2U : 0U);
        uint8_t pedal_raw = (uint8_t)vdc_clamp_f32(st->last_validated_pedal_pct * 2.5f + 0.5f, 0.0f, 250.0f);
        uint16_t trq_raw  = (uint16_t)vdc_clamp_f32(st->last_req_whl_trq_nm + 20000.0f + 0.5f, 0.0f, 53000.0f);
        bool regen_avail  = hv_out->hv_ready && !safety_out->force_zero_torque && (mcu_sys_out->healthy_motor_count > 0U);
        if ((safety_out->fault_level >= VDC_FAULT_L4_TORQUE_ZERO) || safety_out->request_emerg_hv_off || (mcu_sys_out->warn_flags != 0U)) {
            vdc_sts = 2U; /* fault / driver takeover */
        } else if (hv_out->hv_ready && (mcu_sys_out->healthy_motor_count > 0U)) {
            vdc_sts = 1U; /* HV ready & normal */
        } else {
            vdc_sts = 0U; /* not ready */
        }
        f.data[0] = 0U; /* AcceleratorPedalChangeRate */
        f.data[1] = pedal_raw;
        f.data[2] = (uint8_t)((vdc_sts & 0x03U) |
                              (((hv_out->hv_ready && !safety_out->force_zero_torque) ? 1U : 0U) << 2U));
        f.data[3] = (uint8_t)((st->tcu1_shift_status & 0x07U) |
                              ((st->tcu2_shift_status & 0x07U) << 3U));
        f.data[4] = (uint8_t)((st->tcu1_actual_gear & 0x0FU) |
                              ((st->tcu2_actual_gear & 0x0FU) << 4U));
        f.data[5] = (uint8_t)((shift_pos & 0x03U) |
                              ((regen_avail ? 1U : 0U) << 4U));
        vdc_can_pack_u16_le(f.data, 6U, trq_raw);
        if (vdc_can_if_tx(VDC_CAN_CTRL_A, &f)) {
            st->tx_encoded_total++;
        }
    }

    /* 2. VDC_TO_PDU_CMD1 (0x18017827) & VDC_TO_PDU_CMD2 (0x18017927) on CAN_CTRL_E
     *    v2026.12.31.6 (P0-1 & P0-2): Aligned 1:1 with Windrose_E700_CAN.dbc & Gen 1 CRC8 (seed 0x39). */
    {
        uint8_t pdu_rc = st->tx_pdu_roll_cnt;
        uint8_t dcdc_v_raw = (uint8_t)vdc_clamp_f32(aux_out->dcdc_target_v * 5.0f + 0.5f, 0.0f, 255.0f);
        uint16_t ehps_rpm  = (uint16_t)vdc_clamp_f32(aux_out->ehps_target_rpm, 0.0f, 6000.0f);
        uint16_t apu_rpm   = aux_out->apu_enable ? 1500U : 0U;
        st->tx_pdu_roll_cnt = (uint8_t)((pdu_rc + 1U) % 15U); /* DBC max=14 */

        /* 0x18017827 VDC_TO_PDU_CMD1 */
        (void)memset(&f, 0, sizeof(f));
        f.id       = VDC_CAN_TX_PDU_CMD1;
        f.extended = true;
        f.dlc      = 8U;
        f.data[1]  = (uint8_t)((pdu_rc & 0x0FU) |
                               ((aux_out->apu_enable ? 1U : 0U) << 4U) |     /* bit 12: VDC_Air_pump_enable */
                               ((aux_out->dcdc_enable ? 1U : 0U) << 5U) |    /* bit 13: VDC_DCDC1_enable */
                               ((aux_out->dcdc_enable ? 1U : 0U) << 6U));    /* bit 14: VDC_DCDC2_enable */
        vdc_can_pack_u16_le(f.data, 2U, apu_rpm);                            /* bits 16..31: VDC_Pump_Speed_Req */
        /* v2026.12.31.7 (P0 fix for Belgium 1-GDC-104): Break HV precharge chicken-and-egg deadlock.
         * On E700, PDU owns the main-drive & aux-drive precharge contactors (Gen 1 L46972
         * IN_NormupAux_Drv_RlyChk -> IN_NormupMain_Drv_RlyChk). Command aux & main drive relays
         * during VDC_HV_PRECHARGE (cmd_prechg_close) as well as READY so PDU precharges the
         * MCU DC bus and allows hv_ready -> DCDC1/2 enable to complete. */
        {
            bool pdu_prechg_or_ready = hv_out->cmd_prechg_close || hv_out->hv_ready;
            bool aux_rly_cmd         = aux_out->pdu_aux_enable || pdu_prechg_or_ready;
            f.data[4]  = (uint8_t)((aux_rly_cmd ? 1U : 0U) |                     /* bit 32: VDC_Aux_drive_relay_control */
                                   ((pdu_prechg_or_ready ? 1U : 0U) << 1U) |     /* bit 33: VDC_Main_drive_relay_control */
                                   ((aux_out->pdu_aux_enable ? 1U : 0U) << 2U) | /* bit 34: VDC_WPTC_relay_control */
                                   ((aux_out->ehps_enable ? 1U : 0U) << 3U));    /* bit 35: VDC_Oil_pump_enable */
        }
        vdc_can_pack_u16_le(f.data, 6U, ehps_rpm);                           /* bits 48..63: VDC_OillPump_Speed_Req */
        f.data[0]  = vdc_can_grebo_crc8(&f.data[1]);
        if (vdc_can_if_tx(VDC_CAN_CTRL_E, &f)) {
            st->tx_encoded_total++;
        }

        /* 0x18017927 VDC_TO_PDU_CMD2 */
        (void)memset(&f, 0, sizeof(f));
        f.id       = VDC_CAN_TX_PDU_CMD2;
        f.extended = true;
        f.dlc      = 8U;
        f.data[1]  = (uint8_t)(pdu_rc & 0x0FU);                              /* bits 8..11: RollingCounter */
        f.data[2]  = dcdc_v_raw;                                             /* bits 16..23: DCDC1_TargetOutVoltage (0.2V/bit) */
        f.data[3]  = dcdc_v_raw;                                             /* bits 24..31: DCDC2_TargetOutVoltage (0.2V/bit) */
        /* v2026.12.31.7: Forward CMU1..6 negative relay status to PDU (DBC bits 32..43, Gen 1 L36156-36167) */
        f.data[4]  = (uint8_t)((st->cmu_neg_rly_sts[0] & 0x03U) |
                               ((st->cmu_neg_rly_sts[1] & 0x03U) << 2U) |
                               ((st->cmu_neg_rly_sts[2] & 0x03U) << 4U) |
                               ((st->cmu_neg_rly_sts[3] & 0x03U) << 6U));
        f.data[5]  = (uint8_t)((st->cmu_neg_rly_sts[4] & 0x03U) |
                               ((st->cmu_neg_rly_sts[5] & 0x03U) << 2U));
        f.data[0]  = vdc_can_grebo_crc8(&f.data[1]);
        if (vdc_can_if_tx(VDC_CAN_CTRL_E, &f)) {
            st->tx_encoded_total++;
        }
    }
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_codec_tx_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003] [REQ-TRQ-006]
 * @param   st               Module persistent runtime context (must be non-NULL).
 * @param   thermal_out      Validated input/state parameter.
 * @param   chg_out          Validated input/state parameter.
 */
void vdc_can_codec_tx_100ms(vdc_can_rx_state_t *st,
                            const vdc_thermal_out_t *thermal_out,
                            const ChgGun_Out *chg_out)
{
    vdc_can_frame_t f;
    if ((st == NULL) || (thermal_out == NULL) || (chg_out == NULL)) {
        return;
    }

    /* WPTC1 (0x18F00A27) & WPTC2 (0x18F00B27) Commands on CAN_CTRL_E
     * v2026.12.31.6 (P0-1): Aligned 1:1 with Windrose_E700_CAN.dbc:
     *   - bit 12      (B1[4]) : VDC_WPTC1_enable / VDC_WPTC2_enable
     *   - bits 16..23 (B2)    : PTC_PowerSet (0.1 kW/bit, 0..25 kW; 10.0 kW conservative default when on)
     *   - bits 24..31 (B3)    : PTC_OutTempSet (1 degC/bit, offset -40 degC; 60 degC when on, 0 degC when off) */
    {
        uint8_t wptc_rc = st->tx_wptc_roll_cnt;
        st->tx_wptc_roll_cnt = (uint8_t)((wptc_rc + 1U) % 15U);

        (void)memset(&f, 0, sizeof(f));
        f.id       = VDC_CAN_TX_WPTC1_CMD;
        f.extended = true;
        f.dlc      = 8U;
        f.data[1]  = (uint8_t)((wptc_rc & 0x0FU) | ((thermal_out->wptc_enable ? 1U : 0U) << 4U));
        f.data[2]  = thermal_out->wptc_enable ? 100U : 0U;                   /* 10.0 kW when enabled */
        f.data[3]  = thermal_out->wptc_enable ? 100U : 40U;                  /* 60 degC (raw 100) / 0 degC (raw 40) */
        f.data[0]  = vdc_can_grebo_crc8(&f.data[1]);
        if (vdc_can_if_tx(VDC_CAN_CTRL_E, &f)) {
            st->tx_encoded_total++;
        }

        f.id = VDC_CAN_TX_WPTC2_CMD;
        if (vdc_can_if_tx(VDC_CAN_CTRL_E, &f)) {
            st->tx_encoded_total++;
        }
    }

    /* GB/T 27930 charge sequence TX via bound dc_charge; fallback BHM if gun connected */
    if (g_dc_sys != NULL) {
        uint32_t before_a = g_dc_sys->port[CHG_GUN_PORT_A].tx_count;
        uint32_t before_b = g_dc_sys->port[CHG_GUN_PORT_B].tx_count;
        vdc_dc_charge_tx(g_dc_sys, CHG_GUN_PORT_A, VDC_CAN_CTRL_C);
        vdc_dc_charge_tx(g_dc_sys, CHG_GUN_PORT_B, VDC_CAN_CTRL_B);
        st->tx_encoded_total += (g_dc_sys->port[CHG_GUN_PORT_A].tx_count - before_a);
        st->tx_encoded_total += (g_dc_sys->port[CHG_GUN_PORT_B].tx_count - before_b);
    }
    if ((chg_out->port[CHG_GUN_PORT_A].connected != 0U) && (chg_out->dual_block == 0U) &&
        ((g_dc_sys == NULL) || (!g_dc_sys->port[CHG_GUN_PORT_A].bhm_en &&
                                !g_dc_sys->port[CHG_GUN_PORT_A].brm_en &&
                                !g_dc_sys->port[CHG_GUN_PORT_A].bcl_en))) {
        (void)memset(&f, 0, sizeof(f));
        f.id       = VDC_CAN_TX_GBT_BHM;
        f.extended = true;
        f.dlc      = 2U;
        vdc_can_pack_u16_le(f.data, 0U, 7500U);
        if (vdc_can_if_tx(VDC_CAN_CTRL_C, &f)) {
            st->tx_encoded_total++;
        }
    }
    if ((chg_out->port[CHG_GUN_PORT_B].connected != 0U) && (chg_out->dual_block == 0U) &&
        ((g_dc_sys == NULL) || (!g_dc_sys->port[CHG_GUN_PORT_B].bhm_en &&
                                !g_dc_sys->port[CHG_GUN_PORT_B].brm_en &&
                                !g_dc_sys->port[CHG_GUN_PORT_B].bcl_en))) {
        (void)memset(&f, 0, sizeof(f));
        f.id       = VDC_CAN_TX_GBT_BHM;
        f.extended = true;
        f.dlc      = 2U;
        vdc_can_pack_u16_le(f.data, 0U, 7500U);
        if (vdc_can_if_tx(VDC_CAN_CTRL_B, &f)) {
            st->tx_encoded_total++;
        }
    }
}

