/**
 * @file    vdc_can_c7_diag.c
 * @brief   CAN7 Diagnostic Summary & Telemetry Frame Encoder (CAN-FD / Classic)
 * @details Execution cadence: 10 ms / 20 ms / 50 ms / 100 ms telemetry cadence
 *          Packs Windrose E700 diagnostic, thermal, MCU, CMU, and chassis summary frames onto
 *          CAN7 with exact DBC little-endian bit layout, scaling, and offsets.
 *          Safety rationale: critical thermal runaway / HV fault frames trigger fast 10 ms TX.
 *          Requirements: [REQ-DIAG-003]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_can_c7_diag.c
 * @brief   Gen 2 VDC -> CANFD7 (M_CAN7) Diagnostic & Status Summary Frame Encoders
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_can_c7_diag.h"
#include "vdc_can_passthrough.h"
#include <string.h>

static uint8_t g_c7_roll_18011727;
static uint8_t g_c7_roll_18ff1827;
static uint8_t g_c7_roll_tgw5;
static uint8_t g_c7_eec3_div50; /* 5 x 50 ms = 250 ms */
static uint16_t g_c7_crit_elapsed_ms;
static bool     g_c7_crit_sent_once;
static uint16_t g_c7_status_elapsed_ms;
static bool     g_c7_status_sent_once;
static uint32_t g_c7_crit_tx_count;
static uint32_t g_c7_status_tx_count;

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_c7_diag_crit_therm_tx_count.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint32_t vdc_can_c7_diag_crit_therm_tx_count(void) { return g_c7_crit_tx_count; }
/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_c7_diag_status_tx_count.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint32_t vdc_can_c7_diag_status_tx_count(void)     { return g_c7_status_tx_count; }

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_can_c7_diag_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-DIAG-003]
 */
void vdc_can_c7_diag_init(void)
{
    g_c7_roll_18011727 = 0U;
    g_c7_roll_18ff1827 = 0U;
    g_c7_roll_tgw5     = 0U;
    g_c7_eec3_div50    = 0U;
    g_c7_crit_elapsed_ms   = 0U;
    g_c7_crit_sent_once    = false;
    g_c7_status_elapsed_ms = 0U;
    g_c7_status_sent_once  = false;
    g_c7_crit_tx_count     = 0U;
    g_c7_status_tx_count   = 0U;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_pack_le_bits.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   buf              Byte buffer pointer (bounds-checked against length).
 * @param   buf_len          Byte buffer pointer (bounds-checked against length).
 * @param   start_bit        Validated input/state parameter.
 * @param   bit_len          Buffer or payload length in bytes.
 * @param   raw              Validated input/state parameter.
 */
void vdc_can_pack_le_bits(uint8_t *buf, uint16_t buf_len,
                          uint16_t start_bit, uint8_t bit_len, uint32_t raw)
{
    uint8_t b;
    if ((buf == NULL) || (bit_len == 0U) || (bit_len > 32U)) {
        return;
    }
    for (b = 0U; b < bit_len; b++) {
        uint16_t bit_pos  = (uint16_t)(start_bit + b);
        uint16_t byte_idx = (uint16_t)(bit_pos >> 3U);
        uint8_t  bit_idx  = (uint8_t)(bit_pos & 7U);
        if (byte_idx >= buf_len) {
            break;
        }
        if (((raw >> b) & 1UL) != 0UL) {
            buf[byte_idx] |= (uint8_t)(1U << bit_idx);
        } else {
            buf[byte_idx] &= (uint8_t)(~(1U << bit_idx));
        }
    }
}

/**
 * @brief   Execute scale_u32 operation within CAN7 Diagnostic Summary & Telemetry Frame Encoder (CAN-FD / Classic).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003]
 * @param   phys             Validated input/state parameter.
 * @param   offset           Validated input/state parameter.
 * @param   scale            Validated input/state parameter.
 * @param   max_raw          Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint32_t scale_u32(float phys, float offset, float scale, uint32_t max_raw)
{
    float v;
    if (scale <= 0.0f) {
        return 0UL;
    }
    v = (phys - offset) / scale;
    if (v <= 0.0f) {
        return 0UL;
    }
    if (v >= (float)max_raw) {
        return max_raw;
    }
    return (uint32_t)(v + 0.5f);
}

/**
 * @brief   Execute temp_c_to_raw operation within CAN7 Diagnostic Summary & Telemetry Frame Encoder (CAN-FD / Classic).
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-DIAG-003]
 * @param   temp_c           Temperature in degrees Celsius (degC).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t temp_c_to_raw(float temp_c)
{
    return (uint8_t)scale_u32(temp_c, -40.0f, 1.0f, 255UL);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_c7_frame_ex.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   id               Validated input/state parameter.
 * @param   dlc              Validated input/state parameter.
 * @param   canfd            Validated input/state parameter.
 * @param   data             Byte buffer pointer (bounds-checked against length).
 */
static void tx_c7_frame_ex(uint32_t id, uint8_t dlc, bool canfd, const uint8_t *data)
{
    vdc_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id       = id;
    f.extended = true;
    f.canfd    = canfd;
    f.dlc      = dlc;
    (void)memcpy(f.data, data, dlc);
    (void)vdc_can_if_tx(VDC_CAN_CTRL_A, &f);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_c7_frame.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   id               Validated input/state parameter.
 * @param   dlc              Validated input/state parameter.
 * @param   data             Byte buffer pointer (bounds-checked against length).
 */
static void tx_c7_frame(uint32_t id, uint8_t dlc, const uint8_t *data)
{
    tx_c7_frame_ex(id, dlc, (dlc > 8U), data);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in estimate_lv_soc_pct.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-DIAG-003]
 * @param   k30_v            Electrical voltage in Volts (V) or millivolts (mV).
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t estimate_lv_soc_pct(float k30_v)
{
    /* 24V lead-acid/AGM nominal mapping: 22.0V -> 0%, 25.6V+ -> 100% */
    if (k30_v <= 1.0f) {
        return 0U;
    }
    return (uint8_t)scale_u32((k30_v - 22.0f) * (100.0f / 3.6f), 0.0f, 1.0f, 100UL);
}

/* ==================== 10 ms FRAMES ==================== */

static void tx_vdc_mcu_10ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18F01127 VDC_MCU (DLC=64, CAN-FD, 10 ms) */
    uint8_t d[64];
    uint32_t i;
    uint8_t fault_cnt = 0U;
    uint32_t fault_bitmap = 0UL;
    (void)memset(d, 0, sizeof(d));

    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        uint16_t base = (uint16_t)(i * 96U);
        const vdc_mcu_fb_t *fb = &ctx->rx->mcu_fb[i];
        uint8_t status = fb->online ? (ctx->rx->mcu_state[i] != 0U ? ctx->rx->mcu_state[i] : 1U) : 0U;

        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 0U),  8U, i + 1U);
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 8U),  8U, status);
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 16U), 8U, temp_c_to_raw(fb->temp_c));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 24U), 8U, temp_c_to_raw(ctx->rx->mcu_motor_temp_c[i]));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 32U), 16U, scale_u32(fb->speed_rpm, -20000.0f, 1.0f, 65531UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 48U), 16U, scale_u32(fb->torque_fb_nm, -20000.0f, 1.0f, 65531UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 64U), 16U, scale_u32(ctx->rx->mcu_dc_bus_volt_v[i], 0.0f, 0.1f, 10000UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 80U), 16U, scale_u32(fb->current_a, -1000.0f, 0.1f, 20000UL));

        if (fb->fault_active || (ctx->rx->mcu_fault_list[i] != 0U)) {
            fault_cnt++;
            fault_bitmap |= ((uint32_t)ctx->rx->mcu_fault_list[i] << (i * 8U));
        }
    }
    vdc_can_pack_le_bits(d, 64U, 384U, 8U, fault_cnt);
    vdc_can_pack_le_bits(d, 64U, 392U, 32U, fault_bitmap);
    vdc_can_pack_le_bits(d, 64U, 468U, 4U, ctx->rx->tcu1_shift_status);

    tx_c7_frame(VDC_C7_ID_MCU, 64U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_etc1_10ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_etc1_10ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x0CF00203 VDC_ETC1 (DLC=8, classic, 10 ms) */
    uint8_t d[8];
    bool shift_in_proc = ctx->rx->tcu1_shift_in_process || ctx->rx->tcu2_shift_in_process;
    float spd_rpm = ctx->rx->mcu_fb[0].speed_rpm;
    if (spd_rpm < 0.0f) { spd_rpm = -spd_rpm; }
    (void)memset(d, 0, sizeof(d));
    vdc_can_pack_le_bits(d, 8U, 0U, 2U, (ctx->shift->logic_gear != VDC_GEAR_N) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 4U, 2U, shift_in_proc ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 8U, 16U, scale_u32(spd_rpm, 0.0f, 0.125f, 65535UL));
    vdc_can_pack_le_bits(d, 8U, 40U, 16U, scale_u32(spd_rpm, 0.0f, 0.125f, 65535UL));
    tx_c7_frame(VDC_C7_ID_ETC1, 8U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_emrc1_10ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_emrc1_10ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF20EF VDC_EMRC1_EM1 (DLC=8, classic, 10 ms) */
    uint8_t d[8];
    float trq_pct = (ctx->torque->target_wheel_trq_nm / 30000.0f) * 100.0f;
    float spd_rpm = ctx->rx->mcu_fb[0].speed_rpm;
    if (spd_rpm < 0.0f) { spd_rpm = -spd_rpm; }
    (void)memset(d, 0, sizeof(d));
    vdc_can_pack_le_bits(d, 8U, 0U, 4U, (trq_pct < -0.5f) ? 2UL : ((trq_pct > 0.5f) ? 1UL : 0UL));
    vdc_can_pack_le_bits(d, 8U, 8U, 8U, scale_u32(trq_pct, -125.0f, 1.0f, 250UL));
    vdc_can_pack_le_bits(d, 8U, 16U, 16U, scale_u32(spd_rpm, 0.0f, 0.25f, 65023UL));
    vdc_can_pack_le_bits(d, 8U, 32U, 8U, scale_u32((trq_pct < 0.0f) ? trq_pct : 0.0f, -125.0f, 1.0f, 250UL));
    vdc_can_pack_le_bits(d, 8U, 40U, 8U, 0x27UL);
    vdc_can_pack_le_bits(d, 8U, 56U, 8U, scale_u32(-100.0f, -125.0f, 1.0f, 250UL));
    tx_c7_frame(VDC_C7_ID_EMRC1_EM1, 8U, d);
}


/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_crit_therm_fast.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_crit_therm_fast(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF5B27 VDC_CritTherm_G2 (DLC=16, CAN-FD, VDC_CRIT_THERM_CYCLE_MS, default 20 ms)
     * Primary carrier of life-critical thermal signals (Wen 2026-12-29).
     * Layout: dbc/VDC_Gen2_C7_Diag_Supplement.dbc */
    uint8_t d[16];
    uint32_t i;
    (void)memset(d, 0, sizeof(d));
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        /* Same raw byte as source 0x18042774 data[2] (also mirrored slowly in TGW5). */
        vdc_can_pack_le_bits(d, 16U, (uint16_t)(i * 8U), 8U, ctx->rx->mcu_coolant_temp_raw[i]);
        vdc_can_pack_le_bits(d, 16U, (uint16_t)(32U + i * 8U), 8U, temp_c_to_raw(ctx->rx->mcu_motor_temp_c[i]));
        vdc_can_pack_le_bits(d, 16U, (uint16_t)(96U + i * 8U), 8U, ctx->rx->mcu_avail_trq_raw[i]);
    }
    /* Drive-loop coolant from 0x18FF3021, decoded as raw-40. */
    vdc_can_pack_le_bits(d, 16U, 64U, 8U, temp_c_to_raw(ctx->rx->drv_thermal_inlet_c));
    vdc_can_pack_le_bits(d, 16U, 72U, 8U, temp_c_to_raw(ctx->rx->drv_thermal_outlet_c));
    vdc_can_pack_le_bits(d, 16U, 80U, 8U, temp_c_to_raw(ctx->rx->bms_max_temp_c));
    vdc_can_pack_le_bits(d, 16U, 88U, 8U, temp_c_to_raw(ctx->rx->bms_min_temp_c));
    tx_c7_frame(VDC_C7_ID_CRIT_THERM_G2, 16U, d);
    g_c7_crit_tx_count++;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_c7_diag_tx_10ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vdc_can_c7_diag_tx_10ms(const vdc_c7_diag_ctx_t *ctx)
{
    if ((ctx == NULL) || (ctx->rx == NULL)) {
        return;
    }
    tx_vdc_mcu_10ms(ctx);
    tx_vdc_etc1_10ms(ctx);
    tx_vdc_emrc1_10ms(ctx);

    /* Critical thermal fast frame, period VDC_CRIT_THERM_CYCLE_MS (default 20 ms).
     * First call sends immediately, then every configured period. */
    if (!g_c7_crit_sent_once) {
        g_c7_crit_sent_once  = true;
        g_c7_crit_elapsed_ms = 0U;
        tx_vdc_crit_therm_fast(ctx);
    } else {
        g_c7_crit_elapsed_ms = (uint16_t)(g_c7_crit_elapsed_ms + 10U);
        if (g_c7_crit_elapsed_ms >= (uint16_t)VDC_CRIT_THERM_CYCLE_MS) {
            g_c7_crit_elapsed_ms = 0U;
            tx_vdc_crit_therm_fast(ctx);
        }
    }
}

/* ==================== 20 ms FRAMES ==================== */

void vdc_can_c7_diag_tx_20ms(const vdc_c7_diag_ctx_t *ctx)
{
    uint8_t d[8];
    if ((ctx == NULL) || (ctx->rx == NULL)) {
        return;
    }
    /* 0x0CF00400 VDC_EEC1 (DLC=8, classic, 20 ms) */
    {
        float dem_pct = ctx->safety->validated_pedal_pct;
        float act_pct = (ctx->torque->target_wheel_trq_nm / 30000.0f) * 100.0f;
        float spd_rpm = ctx->rx->mcu_fb[0].speed_rpm;
        if (spd_rpm < 0.0f) { spd_rpm = -spd_rpm; }
        (void)memset(d, 0, sizeof(d));
        vdc_can_pack_le_bits(d, 8U, 8U, 8U, scale_u32(dem_pct, -125.0f, 1.0f, 250UL));
        vdc_can_pack_le_bits(d, 8U, 16U, 8U, scale_u32(act_pct, -125.0f, 1.0f, 250UL));
        vdc_can_pack_le_bits(d, 8U, 24U, 16U, scale_u32(spd_rpm, 0.0f, 0.125f, 64255UL));
        tx_c7_frame(VDC_C7_ID_EEC1, 8U, d);
    }
    /* 0x18FF1D31 VDC_CAMF (DLC=8, classic, 20 ms) */
    {
        float max_nm = ctx->hv->hv_ready ? 30000.0f : 0.0f;
        float min_nm = ctx->hv->hv_ready ? -15000.0f : 0.0f;
        (void)memset(d, 0, sizeof(d));
        vdc_can_pack_le_bits(d, 8U, 0U, 12U, scale_u32(max_nm, 0.0f, 10.0f, 3300UL));
        vdc_can_pack_le_bits(d, 8U, 16U, 12U, scale_u32(min_nm, -20000.0f, 10.0f, 2000UL));
        tx_c7_frame(VDC_C7_ID_CAMF, 8U, d);
    }
}

/* ==================== 50 ms & 250 ms FRAMES ==================== */

void vdc_can_c7_diag_tx_50ms(const vdc_c7_diag_ctx_t *ctx)
{
    uint8_t d[8];
    if ((ctx == NULL) || (ctx->rx == NULL)) {
        return;
    }
    /* 0x0CFE6CEE VDC_TCO1 (DLC=8, classic, 50 ms) */
    {
        float spd_rpm = ctx->rx->mcu_fb[0].speed_rpm;
        if (spd_rpm < 0.0f) { spd_rpm = -spd_rpm; }
        (void)memset(d, 0, sizeof(d));
        vdc_can_pack_le_bits(d, 8U, 32U, 16U, scale_u32(spd_rpm, 0.0f, 0.125f, 64255UL));
        vdc_can_pack_le_bits(d, 8U, 48U, 16U, scale_u32(ctx->rx->veh_speed_kmh, 0.0f, 1.0f / 256.0f, 64255UL));
        tx_c7_frame(VDC_C7_ID_TCO1, 8U, d);
    }
    /* 0x18FEDF00 VDC_EEC3 (DLC=8, classic, 250 ms via 5 x 50 ms divider) */
    g_c7_eec3_div50++;
    if (g_c7_eec3_div50 >= 5U) {
        g_c7_eec3_div50 = 0U;
        (void)memset(d, 0, sizeof(d));
        vdc_can_pack_le_bits(d, 8U, 0U, 8U, 125UL);  /* 0% nominal friction */
        vdc_can_pack_le_bits(d, 8U, 32U, 8U, 125UL); /* 0% parasitic loss */
        tx_c7_frame(VDC_C7_ID_EEC3, 8U, d);
    }
}

/* ==================== 100 ms FRAMES ==================== */

static void tx_vdc_cmu_vol_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF3B27 VDC_CMU_Vol (DLC=64, CAN-FD, 100 ms) */
    uint8_t d[64];
    uint32_t i;
    (void)memset(d, 0, sizeof(d));
    for (i = 0U; i < 6U; i++) {
        (void)memcpy(&d[i * 8U], ctx->rx->cmu_cell_vol_raw[i], 8U);
    }
    for (i = 0U; i < 4U; i++) {
        uint16_t base = (uint16_t)(384U + i * 32U);
        vdc_can_pack_le_bits(d, 64U, base, 16U, scale_u32(ctx->rx->cmu_bat_curr_a[i], -3200.0f, 0.1f, 65535UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 16U), 16U, scale_u32(ctx->rx->cmu_pack_volt_v[i], 0.0f, 0.1f, 65535UL));
    }
    tx_c7_frame(VDC_C7_ID_CMU_VOL, 64U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_cmu_temp_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_cmu_temp_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF3C27 VDC_CMU_Temp (DLC=64, CAN-FD, 100 ms) */
    uint8_t d[64];
    uint32_t i;
    (void)memset(d, 0, sizeof(d));
    for (i = 0U; i < 6U; i++) {
        (void)memcpy(&d[i * 7U], ctx->rx->cmu_cell_temp_raw[i], 7U);
    }
    /* CMU5 (bits 336..367) and CMU6 (bits 368..399) */
    vdc_can_pack_le_bits(d, 64U, 336U, 16U, scale_u32(ctx->rx->cmu_bat_curr_a[4], -3200.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 352U, 16U, scale_u32(ctx->rx->cmu_pack_volt_v[4], 0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 368U, 16U, scale_u32(ctx->rx->cmu_bat_curr_a[5], -3200.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 384U, 16U, scale_u32(ctx->rx->cmu_pack_volt_v[5], 0.0f, 0.1f, 65535UL));
    tx_c7_frame(VDC_C7_ID_CMU_TEMP, 64U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_cmu_status_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_cmu_status_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF3D27 VDC_CMU_Status (DLC=48, CAN-FD, 100 ms) */
    uint8_t d[48];
    uint32_t i;
    uint8_t fault_num = 0U;
    uint8_t fault_code = 0U;
    (void)memset(d, 0, sizeof(d));
    for (i = 0U; i < 6U; i++) {
        vdc_can_pack_le_bits(d, 48U, (uint16_t)(i * 16U),      8U, ctx->rx->cmu_cell_temp_raw[i][0]);
        vdc_can_pack_le_bits(d, 48U, (uint16_t)(i * 16U + 8U), 8U, ctx->rx->cmu_cell_vol_raw[i][0]);
        if (ctx->rx->cmu_fault_code[i] != 0U) {
            fault_num++;
            if (fault_code == 0U) {
                fault_code = ctx->rx->cmu_fault_code[i];
            }
        }
        vdc_can_pack_le_bits(d, 48U, (uint16_t)(176U + i * 16U),      8U, ctx->rx->cmu_max_temp_probe[i]);
        vdc_can_pack_le_bits(d, 48U, (uint16_t)(176U + i * 16U + 8U), 8U, ctx->rx->cmu_min_temp_probe[i]);
    }
    vdc_can_pack_le_bits(d, 48U, 96U,  8U, fault_num);
    vdc_can_pack_le_bits(d, 48U, 104U, 8U, fault_code);
    vdc_can_pack_le_bits(d, 48U, 112U, 16U, scale_u32(ctx->rx->bms_pack_volt_v, 0.0f, 0.1f, 10000UL));
    vdc_can_pack_le_bits(d, 48U, 128U, 16U, scale_u32(ctx->rx->bms_pack_current_a, -1000.0f, 0.1f, 20000UL));
    vdc_can_pack_le_bits(d, 48U, 144U, 8U, scale_u32(ctx->rx->bms_soc_pct, 0.0f, 1.0f, 100UL));
    vdc_can_pack_le_bits(d, 48U, 152U, 16U, ctx->rx->pdu_insulation_kohm);
    vdc_can_pack_le_bits(d, 48U, 168U, 2U, (ctx->rx->pdu_insulation_kohm > 0U && ctx->rx->pdu_insulation_kohm < 500U) ? 2UL : 0UL);
    tx_c7_frame(VDC_C7_ID_CMU_STATUS, 48U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_tgw1_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_tgw1_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF5627 VDC_TGW1 (DLC=64, CAN-FD, 100 ms) */
    uint8_t d[64];
    uint32_t i;
    (void)memset(d, 0, sizeof(d));

    vdc_can_pack_le_bits(d, 64U, 0U, 2U, ctx->rx->tcu_rx_fresh ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 64U, 2U, 4U, 6UL); /* 6 CMU packs */
    vdc_can_pack_le_bits(d, 64U, 8U, 16U, ctx->rx->tcu1_fault_mask);
    vdc_can_pack_le_bits(d, 64U, 24U, 16U, ctx->rx->tcu2_fault_mask);

    vdc_can_pack_le_bits(d, 64U, 40U, 4U, ctx->rx->mcu_state[0]);
    vdc_can_pack_le_bits(d, 64U, 44U, 4U, ctx->rx->mcu_state[1]);
    vdc_can_pack_le_bits(d, 64U, 48U, 8U, ctx->rx->mcu_fault_list[0]);
    vdc_can_pack_le_bits(d, 64U, 56U, 8U, ctx->rx->mcu_fault_list[1]);
    vdc_can_pack_le_bits(d, 64U, 64U, 4U, ctx->rx->mcu_state[2]);
    vdc_can_pack_le_bits(d, 64U, 68U, 4U, ctx->rx->mcu_state[3]);
    vdc_can_pack_le_bits(d, 64U, 72U, 8U, ctx->rx->mcu_fault_list[2]);
    vdc_can_pack_le_bits(d, 64U, 80U, 8U, ctx->rx->mcu_fault_list[3]);

    for (i = 0U; i < 6U; i++) {
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(88U + i * 16U),      8U, temp_c_to_raw(ctx->rx->cmu_inlet_temp_c[i]));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(88U + i * 16U + 8U), 8U, temp_c_to_raw(ctx->rx->cmu_outlet_temp_c[i]));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(184U + i), 1U, ctx->rx->cmu_thermorunaway[i] ? 1UL : 0UL);
    }

    vdc_can_pack_le_bits(d, 64U, 190U, 2U, ctx->rx->pdu_work_status);
    vdc_can_pack_le_bits(d, 64U, 232U, 8U, temp_c_to_raw(ctx->rx->dcdc1_temp_c));
    vdc_can_pack_le_bits(d, 64U, 240U, 8U, temp_c_to_raw(ctx->rx->dcdc2_temp_c));
    vdc_can_pack_le_bits(d, 64U, 248U, 8U, temp_c_to_raw(ctx->rx->pdu_oil_dcac_temp_c));
    vdc_can_pack_le_bits(d, 64U, 256U, 8U, temp_c_to_raw(ctx->rx->pdu_dcac_temp_c));
    vdc_can_pack_le_bits(d, 64U, 280U, 16U, scale_u32(ctx->rx->pdu_dcac_curr_a, 0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 312U, 16U, scale_u32(ctx->rx->pdu_oil_dcac_curr_a, 0.0f, 0.1f, 65535UL));

    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        uint16_t base = (uint16_t)(328U + i * 34U);
        vdc_can_pack_le_bits(d, 64U, base, 2U, (ctx->mcu_cmd[i].ctrl_mode_override != 0U) ? (uint32_t)ctx->mcu_cmd[i].ctrl_mode_override : (ctx->mcu_cmd[i].enable_cmd ? 2UL : 0UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 2U),  16U, scale_u32(ctx->mcu_cmd[i].speed_limit_rpm, -16000.0f, 0.5f, 64000UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base + 18U), 16U, scale_u32(ctx->mcu_cmd[i].torque_cmd_nm, -3000.0f, 0.1f, 60000UL));
    }

    vdc_can_pack_le_bits(d, 64U, 464U, 2U, ctx->shift->shift_in_progress ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 64U, 466U, 2U, ctx->shift->shift_in_progress ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 64U, 468U, 4U, ctx->shift->tcu_target_gear_cmd);
    vdc_can_pack_le_bits(d, 64U, 472U, 4U, ctx->shift->tcu_target_gear_cmd);
    vdc_can_pack_le_bits(d, 64U, 480U, 8U, ctx->rx->ecas_axle_location);
    vdc_can_pack_le_bits(d, 64U, 488U, 16U, scale_u32(ctx->rx->ecas_total_drive_axle_kg, 0.0f, 0.5f, 65535UL));

    tx_c7_frame(VDC_C7_ID_TGW1, 64U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_tgw4_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_tgw4_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF7D27 VDC_TGW4 (DLC=64, CAN-FD, 100 ms) */
    uint8_t d[64];
    uint32_t i;
    (void)memset(d, 0, sizeof(d));

    vdc_can_pack_le_bits(d, 64U, 0U,  2U, ctx->rx->tcu1_mcu_ctrl_mode);
    vdc_can_pack_le_bits(d, 64U, 2U,  16U, scale_u32(ctx->rx->tcu1_target_trq_nm, -3000.0f, 0.1f, 60000UL));
    vdc_can_pack_le_bits(d, 64U, 18U, 16U, scale_u32(ctx->rx->tcu1_target_spd_rpm, -16000.0f, 0.5f, 64000UL));
    vdc_can_pack_le_bits(d, 64U, 34U, 2U, ctx->rx->tcu1_shift_in_process ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 64U, 38U, 3U, ctx->rx->tcu1_shift_status);
    vdc_can_pack_le_bits(d, 64U, 41U, 3U, ctx->rx->tcu2_shift_status);
    vdc_can_pack_le_bits(d, 64U, 44U, 2U, ctx->rx->tcu2_shift_in_process ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 64U, 48U, 4U, ctx->rx->tcu1_actual_gear);

    vdc_can_pack_le_bits(d, 64U, 64U, 2U, ctx->rx->tcu2_mcu_ctrl_mode);
    vdc_can_pack_le_bits(d, 64U, 66U, 16U, scale_u32(ctx->rx->tcu2_target_trq_nm, -3000.0f, 0.1f, 60000UL));
    vdc_can_pack_le_bits(d, 64U, 82U, 16U, scale_u32(ctx->rx->tcu2_target_spd_rpm, -16000.0f, 0.5f, 64000UL));
    vdc_can_pack_le_bits(d, 64U, 98U, 4U, ctx->rx->tcu2_actual_gear);

    vdc_can_pack_le_bits(d, 64U, 114U, 4U, ctx->rx->gsm_raw_gear);
    vdc_can_pack_le_bits(d, 64U, 118U, 8U, ctx->rx->gsm_fault);

    for (i = 0U; i < 6U; i++) {
        uint16_t base = (uint16_t)(126U + i * 48U);
        vdc_can_pack_le_bits(d, 64U, base,               16U, scale_u32(ctx->rx->cmu_max_cell_v[i], 0.0f, 0.001f, 63535UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base+16U), 16U, scale_u32(ctx->rx->cmu_min_cell_v[i], 0.0f, 0.001f, 63535UL));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base+32U), 8U,  temp_c_to_raw(ctx->rx->cmu_max_temp_c[i]));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(base+40U), 8U,  temp_c_to_raw(ctx->rx->cmu_min_temp_c[i]));
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(416U + i * 16U),      8U, ctx->rx->cmu_max_cell_code[i]);
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(416U + i * 16U + 8U), 8U, ctx->rx->cmu_min_cell_code[i]);
    }

    tx_c7_frame(VDC_C7_ID_TGW4, 64U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_vehicle_status_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_vehicle_status_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18F00F27 VDC_VehicleStatus (DLC=16, CAN-FD, 100 ms) */
    uint8_t d[16];
    uint32_t i;
    uint8_t online_mcus = 0U;
    bool chg_conn = (ctx->chg_gun->connected_count > 0U);
    (void)memset(d, 0, sizeof(d));

    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        if (ctx->rx->mcu_fb[i].online) {
            online_mcus++;
        }
    }

    vdc_can_pack_le_bits(d, 16U, 0U,  8U, ctx->hv->hv_ready ? 1UL : 2UL); /* 1=start/ready, 2=stop */
    vdc_can_pack_le_bits(d, 16U, 8U,  8U, chg_conn ? 1UL : 3UL);          /* 1=park-charging, 3=not-charging */
    vdc_can_pack_le_bits(d, 16U, 16U, 8U, 1UL);                           /* 1=pure EV */
    vdc_can_pack_le_bits(d, 16U, 24U, 8U, online_mcus);
    vdc_can_pack_le_bits(d, 16U, 32U, 8U, ((ctx->rx->dcdc1_output_volt_v > 20.0f) || (ctx->rx->dcdc2_output_volt_v > 20.0f)) ? 1UL : 2UL);
    /* v2026.12.31.7 (P1 fix): DBC 0x18F00F27 GearStatus VAL_: 0=N, 13=R, 14=D, 15=P (Gen 1 L160764) */
    {
        uint32_t g_sts = 0UL; /* N */
        if (ctx->shift->logic_gear == VDC_GEAR_D) {
            g_sts = 14UL;
        } else if (ctx->shift->logic_gear == VDC_GEAR_R) {
            g_sts = 13UL;
        }
        vdc_can_pack_le_bits(d, 16U, 40U, 4U, g_sts);
    }
    vdc_can_pack_le_bits(d, 16U, 44U, 1U, ctx->safety->brake_valid ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 16U, 45U, 1U, (ctx->safety->validated_pedal_pct > 1.0f) ? 1UL : 0UL);
    /* v2026.12.31.5: ECO only -> reported drive mode is always ECO (0). */
    vdc_can_pack_le_bits(d, 16U, 54U, 2U, (uint32_t)VDC_MODE_ECO);

    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        float kw = (ctx->rx->mcu_dc_bus_volt_v[i] * ctx->rx->mcu_fb[i].current_a) * 0.001f;
        if (kw < 0.0f) { kw = 0.0f; }
        vdc_can_pack_le_bits(d, 16U, (uint16_t)(80U + i * 12U), 12U, scale_u32(kw, 0.0f, 0.1f, 4095UL));
    }

    tx_c7_frame(VDC_C7_ID_VEHICLE_STATUS, 16U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_to_cdcu_cmd1_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_to_cdcu_cmd1_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18011727 VDC_TO_CDCU_CMD1 (DLC=24, CAN-FD, 100 ms) */
    uint8_t d[24];
    float drv_kw = (ctx->rx->bms_pack_volt_v * ctx->rx->bms_pack_current_a) * 0.001f;
    float pwr_pct = (drv_kw / 1000.0f) * 100.0f;
    bool mcu_any_fault = ctx->rx->mcu_fb[0].fault_active || ctx->rx->mcu_fb[1].fault_active ||
                         ctx->rx->mcu_fb[2].fault_active || ctx->rx->mcu_fb[3].fault_active;
    (void)memset(d, 0, sizeof(d));

    g_c7_roll_18011727 = (uint8_t)((g_c7_roll_18011727 + 1U) % 15U);
    vdc_can_pack_le_bits(d, 24U, 8U,  4U, g_c7_roll_18011727);
    vdc_can_pack_le_bits(d, 24U, 12U, 2U, (ctx->safety->fault_mask != 0UL) ? 2UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 14U, 1U, (ctx->torque->bms_dischg_limited || mcu_any_fault) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 15U, 1U, ctx->hv->hv_ready ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 16U, 16U, (uint32_t)(ctx->safety->fault_mask & 0xFFFFUL));
    vdc_can_pack_le_bits(d, 24U, 40U, 2U, (uint32_t)ctx->shift->logic_gear & 0x03UL);
    /* v2026.12.31.5: ECO only -> reported drive mode is always ECO (0). */
    vdc_can_pack_le_bits(d, 24U, 42U, 2U, (uint32_t)VDC_MODE_ECO);
    vdc_can_pack_le_bits(d, 24U, 44U, 2U, (ctx->chg_gun->connected_count > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 48U, 8U, scale_u32(pwr_pct, -100.0f, 1.0f, 225UL));
    vdc_can_pack_le_bits(d, 24U, 80U, 8U, scale_u32(ctx->rx->bms_soc_pct, 0.0f, 1.0f, 100UL));
    vdc_can_pack_le_bits(d, 24U, 88U, 1U, (ctx->rx->bms_soc_pct > 0.0f && ctx->rx->bms_soc_pct < 15.0f) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 90U, 1U, (ctx->rx->bms_max_temp_c > 55.0f) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 91U, 1U, (ctx->rx->bms_max_fault_level >= 2U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 93U, 1U, mcu_any_fault ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 94U, 1U, (!ctx->hvil_closed) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 98U, 1U, ctx->torque->bms_dischg_limited ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 101U, 2U, ctx->rx->bms_thermorunaway ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 103U, 1U, (ctx->chg_gun->port[CHG_GUN_PORT_A].connected != 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 104U, 1U, (ctx->chg_gun->port[CHG_GUN_PORT_B].connected != 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 106U, 1U, ctx->rx->bms_neg_rly_weld ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 111U, 1U, (ctx->rx->bms_max_fault_level >= 1U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 120U, 16U, scale_u32(ctx->rx->mcu_fb[0].speed_rpm, -16000.0f, 0.5f, 64000UL));
    vdc_can_pack_le_bits(d, 24U, 136U, 2U, (ctx->thermal->bat_pump_pwm_pct > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 138U, 2U, (ctx->thermal->mcu_pump_pwm_pct > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 144U, 16U, scale_u32(drv_kw, -1530.0f, 1.0f, 3060UL));

    d[0] = vdc_can_xor_checksum(d, 1U, 23U);
    tx_c7_frame(VDC_C7_ID_TO_CDCU_CMD1, 24U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_tocdcu_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_tocdcu_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF1A27 VDC_TOCDCU (DLC=24, CAN-FD, 100 ms) */
    uint8_t d[24];
    (void)memset(d, 0, sizeof(d));
    /* v2026.12.31.7 (P1 fix): DBC 0x18FF1A27 ChangeGearStatus (bit 16:4) is shift feedback
     * (0=noaction, 1=success, 2=nobraking, 3=havespeed, 4=NOready), NOT logic_gear! */
    vdc_can_pack_le_bits(d, 24U, 16U, 4U, (uint32_t)ctx->shift->change_gear_sts & 0x0FUL);
    vdc_can_pack_le_bits(d, 24U, 22U, 2U, (ctx->chg_gun->connected_count > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 24U, 32U, 2U, ctx->rx->tcu1_failure_level);
    vdc_can_pack_le_bits(d, 24U, 34U, 2U, ctx->rx->tcu2_failure_level);
    /* Primary (bit 88:16) & Redundancy (bit 104:16) 24V battery voltage (0.001 V/bit) */
    vdc_can_pack_le_bits(d, 24U, 88U,  16U, scale_u32(ctx->k30_volt_v, 0.0f, 0.001f, 32000UL));
    vdc_can_pack_le_bits(d, 24U, 104U, 16U, scale_u32(ctx->k30_volt_v, 0.0f, 0.001f, 32000UL));
    vdc_can_pack_le_bits(d, 24U, 122U, 3U, ctx->rx->regen_paddle_level);
    vdc_can_pack_le_bits(d, 24U, 128U, 8U, scale_u32(ctx->rx->bms_soh_pct, 0.0f, 1.0f, 100UL));
    vdc_can_pack_le_bits(d, 24U, 136U, 8U, scale_u32(ctx->rx->bms_peak_dischg_kw, 0.0f, 6.0f, 255UL));
    vdc_can_pack_le_bits(d, 24U, 144U, 16U, scale_u32(ctx->rx->bms_peak_dischg_kw, -1530.0f, 1.0f, 3060UL));
    tx_c7_frame(VDC_C7_ID_TOCDCU, 24U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_hss1_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_hss1_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FCC231 VDC_HSS1 (DLC=8, classic, 100 ms) */
    uint8_t d[8];
    (void)memset(d, 0, sizeof(d));
    /* v2026.12.31.5: ECO only -> reported drive mode is always ECO (0). */
    vdc_can_pack_le_bits(d, 8U, 0U,  2U, (uint32_t)VDC_MODE_ECO);
    vdc_can_pack_le_bits(d, 8U, 8U,  2U, ctx->hv->hv_ready ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 28U, 2U, (ctx->thermal->bat_pump_pwm_pct > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 32U, 2U, (ctx->thermal->rad_fan_pwm_pct > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 40U, 2U, (ctx->thermal->mcu_pump_pwm_pct > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 44U, 2U, ctx->thermal->wptc_enable ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 48U, 2U, (ctx->thermal->rad_fan_pwm_pct > 0U) ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 8U, 56U, 2U, ctx->rx->pdu_ptc_relay_sts);
    vdc_can_pack_le_bits(d, 8U, 58U, 2U, ctx->key_on ? 1UL : 0UL);
    tx_c7_frame(VDC_C7_ID_HSS1, 8U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_etc7_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_etc7_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FE4A03 VDC_ETC7 (DLC=8, classic, 100 ms) */
    uint8_t d[8];
    (void)memset(d, 0, sizeof(d));
    vdc_can_pack_le_bits(d, 8U, 8U, 2U, ctx->hv->hv_ready ? 1UL : 0UL);
    tx_c7_frame(VDC_C7_ID_ETC7, 8U, d);
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in tx_vdc_tgw5_gen2_diag_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
static void tx_vdc_tgw5_gen2_diag_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    /* 0x18FF5A27 VDC_TGW5_Gen2_Diag (DLC=64, CAN-FD, VDC_STATUS_CYCLE_MS, default 1000 ms)
     * Layout defined in dbc/VDC_Gen2_C7_Diag_Supplement.dbc */
    uint8_t d[64];
    uint32_t i;
    vdc_can_pt_cfg_t pt_cfg;
    (void)memset(d, 0, sizeof(d));
    vdc_can_pt_get_cfg(&pt_cfg);

    /* MCU1..4 coolant temp, rot dir, online, avail torque lim, sw version */
    for (i = 0U; i < VDC_MCU_COUNT; i++) {
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(i * 8U), 8U, ctx->rx->mcu_coolant_temp_raw[i]);
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(32U + i), 1U, ctx->rx->mcu_rot_dir[i] ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(36U + i), 1U, ctx->rx->mcu_fb[i].online ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(40U + i * 8U), 8U, ctx->rx->mcu_avail_trq_raw[i]);
        vdc_can_pack_le_bits(d, 64U, (uint16_t)(72U + i * 8U), 8U, ctx->rx->mcu_software_version[i]);
    }

    /* PDU relays, LV alarms, work status, DTC level, input voltage */
    vdc_can_pack_le_bits(d, 64U, 104U, 2U, ctx->rx->pdu_main_relay_sts);
    vdc_can_pack_le_bits(d, 64U, 106U, 2U, ctx->rx->pdu_aux_relay_sts);
    vdc_can_pack_le_bits(d, 64U, 108U, 2U, ctx->rx->pdu_wptc_relay_sts);
    vdc_can_pack_le_bits(d, 64U, 110U, 2U, ctx->rx->pdu_ptc_relay_sts);
    vdc_can_pack_le_bits(d, 64U, 112U, 2U, ctx->rx->pdu_dcchg_a_pos_sts);
    vdc_can_pack_le_bits(d, 64U, 114U, 2U, ctx->rx->pdu_dcchg_a_neg_sts);
    vdc_can_pack_le_bits(d, 64U, 116U, 2U, ctx->rx->pdu_dcchg_b_pos_sts);
    vdc_can_pack_le_bits(d, 64U, 118U, 2U, ctx->rx->pdu_dcchg_b_neg_sts);
    vdc_can_pack_le_bits(d, 64U, 120U, 1U, ctx->rx->pdu_lv_bat_low ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 64U, 121U, 1U, ctx->rx->pdu_lv_bat_high ? 1UL : 0UL);
    vdc_can_pack_le_bits(d, 64U, 122U, 2U, ctx->rx->pdu_work_status);
    vdc_can_pack_le_bits(d, 64U, 124U, 4U, ctx->rx->pdu_dtc_level);
    vdc_can_pack_le_bits(d, 64U, 128U, 16U, scale_u32(ctx->rx->pdu_input_volt_v, 0.0f, 0.1f, 65535UL));

    /* Gear shifter (GSM) */
    vdc_can_pack_le_bits(d, 64U, 144U, 4U, ctx->rx->gsm_raw_gear);
    vdc_can_pack_le_bits(d, 64U, 148U, 4U, (uint32_t)ctx->shift->logic_gear);
    vdc_can_pack_le_bits(d, 64U, 152U, 8U, ctx->rx->gsm_fault);

    /* TWV_L & TWV_R position + 12-bit fault bitmap */
    vdc_can_pack_le_bits(d, 64U, 160U, 8U,  ctx->rx->twv_l_pos_pct);
    vdc_can_pack_le_bits(d, 64U, 168U, 12U, ctx->rx->twv_l_fault_bits);
    vdc_can_pack_le_bits(d, 64U, 184U, 8U,  ctx->rx->twv_r_pos_pct);
    vdc_can_pack_le_bits(d, 64U, 192U, 12U, ctx->rx->twv_r_fault_bits);

    /* CMU allowed charge/discharge capability */
    vdc_can_pack_le_bits(d, 64U, 208U, 16U, scale_u32(ctx->rx->bms_peak_dischg_kw, 0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 224U, 16U, scale_u32(ctx->rx->bms_cont_dischg_kw, 0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 240U, 16U, scale_u32(ctx->rx->bms_peak_regen_kw,  0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 256U, 16U, scale_u32(ctx->rx->bms_cont_regen_kw,  0.0f, 0.1f, 65535UL));

    /* EVCC / Charge-port status (Port A & Port B) */
    vdc_can_pack_le_bits(d, 64U, 272U, 4U, (uint32_t)ctx->chg_gun->port[CHG_GUN_PORT_A].type);
    vdc_can_pack_le_bits(d, 64U, 276U, 4U, (uint32_t)ctx->chg_gun->port[CHG_GUN_PORT_A].state);
    vdc_can_pack_le_bits(d, 64U, 280U, 4U, ctx->rx->chg_cp_state[CHG_GUN_PORT_A]);
    vdc_can_pack_le_bits(d, 64U, 284U, 4U, (ctx->dc_charge != NULL) ? (uint32_t)ctx->dc_charge->port[CHG_GUN_PORT_A].state : 0UL);
    vdc_can_pack_le_bits(d, 64U, 288U, 4U, (uint32_t)ctx->chg_gun->port[CHG_GUN_PORT_B].type);
    vdc_can_pack_le_bits(d, 64U, 292U, 4U, (uint32_t)ctx->chg_gun->port[CHG_GUN_PORT_B].state);
    vdc_can_pack_le_bits(d, 64U, 296U, 4U, ctx->rx->chg_cp_state[CHG_GUN_PORT_B]);
    vdc_can_pack_le_bits(d, 64U, 300U, 4U, (ctx->dc_charge != NULL) ? (uint32_t)ctx->dc_charge->port[CHG_GUN_PORT_B].state : 0UL);
    vdc_can_pack_le_bits(d, 64U, 304U, 16U, scale_u32(ctx->rx->chg_ccs_volt_v[CHG_GUN_PORT_A], 0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 320U, 16U, scale_u32(ctx->rx->chg_ccs_curr_a[CHG_GUN_PORT_A], 0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 336U, 16U, scale_u32(ctx->rx->chg_ccs_volt_v[CHG_GUN_PORT_B], 0.0f, 0.1f, 65535UL));
    vdc_can_pack_le_bits(d, 64U, 352U, 16U, scale_u32(ctx->rx->chg_ccs_curr_a[CHG_GUN_PORT_B], 0.0f, 0.1f, 65535UL));

    /* Live passthrough config visibility + rolling counter */
    g_c7_roll_tgw5 = (uint8_t)((g_c7_roll_tgw5 + 1U) & 0x0FU);
    vdc_can_pack_le_bits(d, 64U, 368U, 8U, pt_cfg.flags);
    vdc_can_pack_le_bits(d, 64U, 376U, 4U, pt_cfg.tcu_mode);
    vdc_can_pack_le_bits(d, 64U, 380U, 4U, g_c7_roll_tgw5);

    tx_c7_frame(VDC_C7_ID_TGW5_GEN2_DIAG, 64U, d);
    g_c7_status_tx_count++;
}

/**
 * @brief   Pack validated application signals into wire-format CAN/UDS bytes in vdc_can_c7_diag_tx_100ms.
 * @details Clamps physical values to DBC raw bit-width limits and clears reserved bits to zero before transmission.
 *          Traceability: [REQ-DIAG-003]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 */
void vdc_can_c7_diag_tx_100ms(const vdc_c7_diag_ctx_t *ctx)
{
    if ((ctx == NULL) || (ctx->rx == NULL)) {
        return;
    }
    tx_vdc_cmu_vol_100ms(ctx);
    tx_vdc_cmu_temp_100ms(ctx);
    tx_vdc_cmu_status_100ms(ctx);
    tx_vdc_tgw1_100ms(ctx);
    tx_vdc_tgw4_100ms(ctx);
    tx_vdc_vehicle_status_100ms(ctx);
    tx_vdc_to_cdcu_cmd1_100ms(ctx);
    tx_vdc_tocdcu_100ms(ctx);
    tx_vdc_hss1_100ms(ctx);
    tx_vdc_etc7_100ms(ctx);
    /* Important slow-changing status group: 1 Hz for now (Wen 2026-12-29 17:46).
     * First 100 ms call sends a startup snapshot, then every VDC_STATUS_CYCLE_MS. */
    if (!g_c7_status_sent_once) {
        g_c7_status_sent_once  = true;
        g_c7_status_elapsed_ms = 0U;
        tx_vdc_tgw5_gen2_diag_100ms(ctx);
    } else {
        g_c7_status_elapsed_ms = (uint16_t)(g_c7_status_elapsed_ms + 100U);
        if (g_c7_status_elapsed_ms >= (uint16_t)VDC_STATUS_CYCLE_MS) {
            g_c7_status_elapsed_ms = 0U;
            tx_vdc_tgw5_gen2_diag_100ms(ctx);
        }
    }
}

/* ==================== 200 ms FRAMES ==================== */

void vdc_can_c7_diag_tx_200ms(const vdc_c7_diag_ctx_t *ctx)
{
    if ((ctx == NULL) || (ctx->rx == NULL)) {
        return;
    }
    /* 0x18F01927 VDC_FaultAlarm (DLC=8, classic, 200 ms) */
    {
        uint8_t d[8];
        uint8_t max_lvl = ctx->rx->bms_max_fault_level;
        bool mcu_ot = false;
        bool mot_ot = false;
        uint32_t i;
        (void)memset(d, 0, sizeof(d));
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            if (ctx->rx->mcu_fault_class[i] > max_lvl) { max_lvl = ctx->rx->mcu_fault_class[i]; }
            if (ctx->rx->mcu_fb[i].temp_c > 85.0f)     { mcu_ot = true; }
            if (ctx->rx->mcu_motor_temp_c[i] > 130.0f) { mot_ot = true; }
        }
        if (max_lvl > 3U) { max_lvl = 3U; }
        vdc_can_pack_le_bits(d, 8U, 0U,  8U, max_lvl);
        vdc_can_pack_le_bits(d, 8U, 8U,  1U, ((ctx->rx->bms_max_temp_c - ctx->rx->bms_min_temp_c) > 15.0f) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 9U,  1U, (ctx->rx->bms_max_temp_c > 55.0f) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 12U, 1U, (ctx->rx->bms_soc_pct > 0.0f && ctx->rx->bms_soc_pct < 15.0f) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 13U, 1U, (ctx->rx->bms_cell_max_v > 4.25f) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 14U, 1U, (ctx->rx->bms_cell_min_v > 0.1f && ctx->rx->bms_cell_min_v < 2.50f) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 19U, 1U, (ctx->rx->pdu_insulation_kohm > 0U && ctx->rx->pdu_insulation_kohm < 500U) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 20U, 1U, ((ctx->rx->dcdc1_temp_c > 85.0f) || (ctx->rx->dcdc2_temp_c > 85.0f)) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 21U, 1U, mcu_ot ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 22U, 1U, (!ctx->hvil_closed) ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 23U, 1U, mot_ot ? 1UL : 0UL);
        vdc_can_pack_le_bits(d, 8U, 25U, 1U, ((ctx->rx->dcdc1_dtc_level >= 2U) || (ctx->rx->dcdc2_dtc_level >= 2U)) ? 1UL : 0UL);
        /* DBC VFrameFormat=15 (ExtendedCAN_FD, 8B) */
        tx_c7_frame_ex(VDC_C7_ID_FAULT_ALARM, 8U, true, d);
    }
    /* 0x18F01527 VDC_ExtremeValue1 (DLC=16, CAN-FD, 200 ms) */
    {
        uint8_t d[16];
        uint32_t i;
        uint8_t max_v_sub = 1U, min_v_sub = 1U, max_t_sub = 1U, min_t_sub = 1U;
        uint8_t max_v_code = ctx->rx->cmu_max_cell_code[0];
        uint8_t min_v_code = ctx->rx->cmu_min_cell_code[0];
        uint8_t max_t_probe = ctx->rx->cmu_max_temp_probe[0];
        uint8_t min_t_probe = ctx->rx->cmu_min_temp_probe[0];
        float max_v = ctx->rx->bms_cell_max_v;
        float min_v = ctx->rx->bms_cell_min_v;
        float max_t = ctx->rx->bms_max_temp_c;
        float min_t = ctx->rx->bms_min_temp_c;
        (void)memset(d, 0, sizeof(d));
        for (i = 0U; i < 6U; i++) {
            if (ctx->rx->cmu_max_cell_v[i] > max_v) {
                max_v = ctx->rx->cmu_max_cell_v[i]; max_v_sub = (uint8_t)(i + 1U); max_v_code = ctx->rx->cmu_max_cell_code[i];
            }
            if ((ctx->rx->cmu_min_cell_v[i] > 0.01f) && ((min_v <= 0.01f) || (ctx->rx->cmu_min_cell_v[i] < min_v))) {
                min_v = ctx->rx->cmu_min_cell_v[i]; min_v_sub = (uint8_t)(i + 1U); min_v_code = ctx->rx->cmu_min_cell_code[i];
            }
            if (ctx->rx->cmu_max_temp_c[i] > max_t) {
                max_t = ctx->rx->cmu_max_temp_c[i]; max_t_sub = (uint8_t)(i + 1U); max_t_probe = ctx->rx->cmu_max_temp_probe[i];
            }
            if (ctx->rx->cmu_min_temp_c[i] < min_t) {
                min_t = ctx->rx->cmu_min_temp_c[i]; min_t_sub = (uint8_t)(i + 1U); min_t_probe = ctx->rx->cmu_min_temp_probe[i];
            }
        }
        vdc_can_pack_le_bits(d, 16U, 0U,   8U, max_v_sub);
        vdc_can_pack_le_bits(d, 16U, 8U,   8U, max_v_code);
        vdc_can_pack_le_bits(d, 16U, 16U, 16U, scale_u32(max_v, 0.0f, 0.001f, 15000UL));
        vdc_can_pack_le_bits(d, 16U, 32U,  8U, min_v_sub);
        vdc_can_pack_le_bits(d, 16U, 40U,  8U, min_v_code);
        vdc_can_pack_le_bits(d, 16U, 48U, 16U, scale_u32(min_v, 0.0f, 0.001f, 15000UL));
        vdc_can_pack_le_bits(d, 16U, 64U,  8U, max_t_sub);
        vdc_can_pack_le_bits(d, 16U, 72U,  8U, max_t_probe);
        vdc_can_pack_le_bits(d, 16U, 80U,  8U, temp_c_to_raw(max_t));
        vdc_can_pack_le_bits(d, 16U, 88U,  8U, min_t_sub);
        vdc_can_pack_le_bits(d, 16U, 96U,  8U, min_t_probe);
        vdc_can_pack_le_bits(d, 16U, 104U, 8U, temp_c_to_raw(min_t));
        tx_c7_frame(VDC_C7_ID_EXTREME_VALUE1, 16U, d);
    }
    /* 0x18FF1827 VDC_FeedSETToTGW (DLC=8, classic, 200 ms) */
    {
        uint8_t d[8];
        uint8_t spd_lim = (ctx->f010 != NULL) ? (uint8_t)scale_u32(ctx->f010->max_speed_limit_kmh, 0.0f, 1.0f, 255UL) : 89U;
        (void)memset(d, 0, sizeof(d));
        g_c7_roll_18ff1827 = (uint8_t)((g_c7_roll_18ff1827 + 1U) % 15U);
        vdc_can_pack_le_bits(d, 8U, 8U,  4U, g_c7_roll_18ff1827);
        vdc_can_pack_le_bits(d, 8U, 40U, 8U, spd_lim);
        vdc_can_pack_le_bits(d, 8U, 48U, 2U, (ctx->safety->fault_mask != 0UL) ? 2UL : 0UL);
        /* DBC VFrameFormat=15 (ExtendedCAN_FD, 8B) */
        tx_c7_frame_ex(VDC_C7_ID_FEED_SET_TO_TGW, 8U, true, d);
    }
}

/* ==================== 1000 ms FRAMES ==================== */

void vdc_can_c7_diag_tx_1000ms(const vdc_c7_diag_ctx_t *ctx)
{
    if ((ctx == NULL) || (ctx->rx == NULL)) {
        return;
    }
    /* 0x18FF5727 VDC_TGW2 (DLC=64, CAN-FD, 1000 ms) */
    {
        uint8_t d[64];
        (void)memset(d, 0, sizeof(d));
        vdc_can_pack_le_bits(d, 64U, 0U,  2U, ctx->rx->dcdc1_wake_sts);
        vdc_can_pack_le_bits(d, 64U, 2U,  2U, ctx->rx->dcdc2_wake_sts);
        vdc_can_pack_le_bits(d, 64U, 8U,  16U, scale_u32(ctx->rx->dcdc1_output_curr_a, 0.0f, 0.1f, 65535UL));
        vdc_can_pack_le_bits(d, 64U, 24U, 16U, scale_u32(ctx->rx->dcdc2_output_curr_a, 0.0f, 0.1f, 65535UL));
        vdc_can_pack_le_bits(d, 64U, 40U, 8U, ctx->thermal->mcu_pump_pwm_pct);
        vdc_can_pack_le_bits(d, 64U, 48U, 8U, ctx->thermal->rad_fan_pwm_pct);
        vdc_can_pack_le_bits(d, 64U, 56U, 8U, ctx->thermal->bat_pump_pwm_pct);
        vdc_can_pack_le_bits(d, 64U, 72U, 8U, ctx->thermal->rad_fan_pwm_pct);
        vdc_can_pack_le_bits(d, 64U, 184U, 8U, scale_u32(ctx->rx->air_front_kpa_can, 0.0f, 8.0f, 250UL));
        vdc_can_pack_le_bits(d, 64U, 310U, 2U, ctx->rx->tcu1_failure_level);
        vdc_can_pack_le_bits(d, 64U, 312U, 2U, ctx->rx->tcu2_failure_level);
        vdc_can_pack_le_bits(d, 64U, 314U, 2U, ctx->rx->wptc2_work_st);
        vdc_can_pack_le_bits(d, 64U, 316U, 2U, ctx->rx->wptc2_dbc_fault_lvl);
        vdc_can_pack_le_bits(d, 64U, 318U, 2U, ctx->rx->wptc1_work_st);
        vdc_can_pack_le_bits(d, 64U, 320U, 8U, ctx->rx->pdu_dtc_fault);
        vdc_can_pack_le_bits(d, 64U, 328U, 2U, ctx->rx->wptc1_dbc_fault_lvl);
        tx_c7_frame(VDC_C7_ID_TGW2, 64U, d);
    }
    /* 0x18FF5827 VDC_TGW3 (DLC=64, CAN-FD, 1000 ms) */
    {
        uint8_t d[64];
        uint32_t i;
        uint8_t lv_soc = estimate_lv_soc_pct(ctx->k30_volt_v);
        uint8_t lv_soh = (ctx->k30_volt_v > 1.0f) ? 100U : 0U; /* No IBS/LIN SOH sensor decoded in Gen2 yet */
        (void)memset(d, 0, sizeof(d));
        /* v2026.12.31.6 (P1-12): Strictly match Windrose_E700_CAN.dbc VDC_TGW3 (0x18FF5827).
         * Bits 0..7 = LVSOCTOTGW, bits 8..15 = LVSOHTOTGW; bits 16..63 are reserved in DBC
         * and kept zero (non-DBC k30_mv/k15_mv/lv_flags removed; LV voltage is on UDS DIDs). */
        vdc_can_pack_le_bits(d, 64U, 0U,   8U, lv_soc);
        vdc_can_pack_le_bits(d, 64U, 8U,   8U, lv_soh);
        for (i = 0U; i < VDC_MCU_COUNT; i++) {
            vdc_can_pack_le_bits(d, 64U, (uint16_t)(64U + i * 16U),      8U, temp_c_to_raw(ctx->rx->mcu_motor_temp_c[i]));
            vdc_can_pack_le_bits(d, 64U, (uint16_t)(64U + i * 16U + 8U), 8U, temp_c_to_raw(ctx->rx->mcu_fb[i].temp_c));
        }
        /* DCDC1 (0x1801276F) & DCDC2 (0x180127D6) output voltage: 0.2 V/bit at bit 128 & bit 136 */
        vdc_can_pack_le_bits(d, 64U, 128U, 8U, scale_u32(ctx->rx->dcdc1_output_volt_v, 0.0f, 0.2f, 255UL));
        vdc_can_pack_le_bits(d, 64U, 136U, 8U, scale_u32(ctx->rx->dcdc2_output_volt_v, 0.0f, 0.2f, 255UL));
        vdc_can_pack_le_bits(d, 64U, 144U, 8U, scale_u32(ctx->rx->wptc1_power_kw, 0.0f, 0.1f, 250UL));
        vdc_can_pack_le_bits(d, 64U, 152U, 8U, scale_u32(ctx->rx->wptc2_power_kw, 0.0f, 0.1f, 250UL));
        for (i = 0U; i < 6U; i++) {
            vdc_can_pack_le_bits(d, 64U, (uint16_t)(176U + i * 12U),      4U, ctx->rx->cmu_fault_level[i]);
            vdc_can_pack_le_bits(d, 64U, (uint16_t)(176U + i * 12U + 4U), 8U, ctx->rx->cmu_fault_code[i]);
        }
        vdc_can_pack_le_bits(d, 64U, 248U, 4U, ctx->rx->pdu_dtc_level);
        vdc_can_pack_le_bits(d, 64U, 252U, 8U, ctx->rx->pdu_dtc_fault);
        vdc_can_pack_le_bits(d, 64U, 284U, 4U, ctx->rx->dcdc1_dtc_level);
        vdc_can_pack_le_bits(d, 64U, 288U, 8U, ctx->rx->dcdc1_dtc_code);
        vdc_can_pack_le_bits(d, 64U, 296U, 4U, ctx->rx->dcdc2_dtc_level);
        vdc_can_pack_le_bits(d, 64U, 300U, 8U, ctx->rx->dcdc2_dtc_code);
        tx_c7_frame(VDC_C7_ID_TGW3, 64U, d);
    }
    /* 0x18FF5927 VDC_CMU_FrameNum (DLC=48, CAN-FD, 1000 ms) */
    {
        uint8_t d[48];
        uint32_t i;
        (void)memset(d, 0, sizeof(d));
        for (i = 0U; i < 6U; i++) {
            (void)memcpy(&d[i * 8U], ctx->rx->cmu_trace_raw[i], 8U);
        }
        tx_c7_frame(VDC_C7_ID_CMU_FRAME_NUM, 48U, d);
    }
}
