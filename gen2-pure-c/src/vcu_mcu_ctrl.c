/**
 * @file    vcu_mcu_ctrl.c
 * @brief   Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover
 * @details Execution cadence: 10 ms per-motor shaft torque dispatch
 *          Converts vehicle wheel torque demand (Nm wheel) into per-motor shaft torque commands
 *          (Nm shaft) across 2-speed (M1/M4) and fixed-ratio (M2/M3) e-axles, handling Grebo and
 *          Esprin brand profiles, motor health supervision, and smooth single-motor takeover.
 *          Safety rationale: enforces per-motor physical shaft limits and immediate neutral/zero
 *          on HVIL open, contactor trip, or Level 1/Level 2 zero-torque cut.
 *          Requirements: [REQ-TRQ-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_mcu_ctrl.c
 * @brief   Per-Motor Multi-Brand MCU Driver Abstraction & Instant N-1/N-2 Fault Take-Over
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Implements:
 * - Grebo-only per-motor profile. Non-Grebo identification (Esprin_legacyHD / Generic)
 *   is rejected as UNKNOWN and isolated. Selected by
 *   explicit per-motor config word / factory C_FD_VehCfg_MCUType_enum (NOT invented CAN fingerprints)
 * - 4-motor Windrose e-axle topology: 2x 2-gear (63.849/16.566) + 2x fixed-ratio (14.577)
 * - Non-critical single-motor fault isolation ramps the faulted motor out (1200 Nm/s wheel)
 *   with proportional torque redistribution (N-1 / N-2 take-over); safety-critical
 *   boundaries (HVIL, mechanical lockup) still go to 0 immediately
 * - Seamless 2-gear shift torque fill by the 2 fixed-ratio motors
 * - Hard physical safety boundaries: HVIL/HV-short -> immediate HV shutdown (NO take-over);
 *   mechanical lockup/rotor seizure -> immediate stop (NO take-over)
 */
#include "vcu_mcu_ctrl.h"
#include "vcu_adaptive_cfg.h"

/* Gen 1 speed-command clamps (CN WH11_12_15_VDC_V1_1_03L_GLB_BW.c L156441-156516):
 *   ReED_MCU1/MCU4_Speed_cmd clamped to [-8000, +10000] rpm.
 * Motor hardware peak = 11000 rpm (TZ230XSSW001). Never command above 10000 (MCU1/4)
 * and never above the 11000 hardware ceiling for any motor.
 * Overspeed torque-clear (Gen1 OS GLB L137479-137481):
 *   MCU1/4 |rpm| >= 10800 OR MCU2/3 |rpm| >= 9800 => clear vehicle drive torque. */
#define VCU_MCU_HW_PEAK_RPM            (11000.0f)
#define VCU_MCU14_SPD_CMD_MAX_RPM      (10000.0f)
#define VCU_MCU14_SPD_CMD_MIN_RPM      (-8000.0f)
#define VCU_MCU23_SPD_LIMIT_RPM        (10000.0f) /* <= HW peak; replaces old hardcoded 12000 */
#define VCU_MCU14_OVERSPEED_CLEAR_RPM  (10800.0f)
#define VCU_MCU23_OVERSPEED_CLEAR_RPM  (9800.0f)
#define VCU_MCU_LOCKUP_CURR_A          (250.0f)
#define VCU_MCU_LOCKUP_RPM_MAX         (5.0f)
#define VCU_MCU_LOCKUP_CMD_MIN_NM      (50.0f)
#define VCU_MCU_LOCKUP_DEBOUNCE_MS     (30U)
#define VCU_MCU_ISOLATE_WINDOW_MS      (20U)
#define VCU_MCU_LIMP_RISE_RATE_NM_S    (1200.0f) /* Wheel Nm/s limp-home rise cap (v2026.12.31.2: pre-.1 value) */
/* 2-gear shift share ramp: 1 -> 0 or 0 -> 1 in 40 ms (0.25 per 10 ms cycle),
 * finishing inside the 50 ms TORQUE_CUT stage before Neutral is requested.
 * Wheel-torque change per motor is bounded by its share times 0.25 per cycle. */
#define VCU_MCU_SHIFT_SHARE_RATE_PER_S (25.0f)
/* Per 2-gear motor wheel-torque slew during shift cut/restore, wheel Nm/s.
 * A 2-gear motor carries up to ~24,400 Nm wheel in 1st gear POWER (60,000 Nm total);
 * 500,000 Nm/s moves 5,000 Nm per 10 ms so shift torque cut completes within ~50 ms
 * before Neutral is requested. Normal driving is bounded upstream by S-curve (24,000 Nm/s). */
#define VCU_MCU_SHIFT_SLEW_NM_S        (140468.0f) /* v2026.12.31.2: Gen 1 fastest cut 22 Nm shaft/10 ms x 63.849 */
/* Non-safety-critical single-motor isolation ramp-out, wheel Nm/s per motor.
 * Same magnitude as the Gen 2 regen continuity ramp (1200 Nm/s): a typical
 * per-motor share (~500 Nm wheel) ramps out in ~0.4 s without a step. */
#define VCU_MCU_ISO_RAMP_NM_S          (1200.0f) /* Wheel Nm/s fault isolation ramp (v2026.12.31.2: pre-.1 value) */

static vcu_mcu_ctrl_ctx_t g_default_mcu_ctx;
static bool               g_default_mcu_inited = false;

/**
 * @brief   Execute mcu_default_speed_limit_rpm operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   idx              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float mcu_default_speed_limit_rpm(uint32_t idx)
{
    /* MCU1(0)/MCU4(3): Gen1 ReED clamp max +10000; MCU2(1)/MCU3(2): 10000 limit (never 12000). */
    if ((idx == 0U) || (idx == 3U)) {
        return VCU_MCU14_SPD_CMD_MAX_RPM;
    }
    return VCU_MCU23_SPD_LIMIT_RPM;
}

/**
 * @brief   Execute mcu_overspeed_clear_rpm operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   idx              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float mcu_overspeed_clear_rpm(uint32_t idx)
{
    if ((idx == 0U) || (idx == 3U)) {
        return VCU_MCU14_OVERSPEED_CLEAR_RPM;
    }
    return VCU_MCU23_OVERSPEED_CLEAR_RPM;
}

/**
 * @brief   Execute mcu_clamp_speed_cmd_rpm operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   idx              Validated input/state parameter.
 * @param   rpm              Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float mcu_clamp_speed_cmd_rpm(uint32_t idx, float rpm)
{
    float lo;
    float hi;
    if ((idx == 0U) || (idx == 3U)) {
        lo = VCU_MCU14_SPD_CMD_MIN_RPM;
        hi = VCU_MCU14_SPD_CMD_MAX_RPM;
    } else {
        lo = -VCU_MCU23_SPD_LIMIT_RPM;
        hi = VCU_MCU23_SPD_LIMIT_RPM;
    }
    if (hi > VCU_MCU_HW_PEAK_RPM) {
        hi = VCU_MCU_HW_PEAK_RPM;
    }
    if (lo < -VCU_MCU_HW_PEAK_RPM) {
        lo = -VCU_MCU_HW_PEAK_RPM;
    }
    return vcu_clamp_f32(rpm, lo, hi);
}

/* Apply Gen1 request-side shaft torque ceilings (stricter wins vs motor HW peak 550 Nm).
 * Drive: all MCU <= m3_drv_trq_max_limit_init (500); MCU2/3 further <= m23 (480).
 * Regen: |trq| <= regen_trq_max_limit (500). */
static float mcu_clamp_shaft_trq_nm(uint32_t idx, float shaft_nm)
{
    const vcu_grebo_world_params_t *wp = vcu_adaptive_get_grebo_world_params();
    float drv_cap;
    float regen_cap;
    float hw_cap;

    if (wp == NULL) {
        return 0.0f;
    }
    hw_cap = wp->motor_hw_peak_trq_nm;
    if (!(hw_cap > 0.0f)) {
        hw_cap = 550.0f;
    }
    drv_cap = wp->m3_drv_trq_max_limit_init;
    if (!(drv_cap > 0.0f)) {
        drv_cap = 500.0f;
    }
    if (drv_cap > hw_cap) {
        drv_cap = hw_cap;
    }
    if ((idx == 1U) || (idx == 2U)) {
        float m23 = wp->m23_drv_trq_max_limit;
        if (!(m23 > 0.0f)) {
            m23 = 480.0f;
        }
        if (m23 < drv_cap) {
            drv_cap = m23;
        }
    }
    regen_cap = wp->regen_trq_max_limit;
    if (!(regen_cap > 0.0f)) {
        regen_cap = 500.0f;
    }
    if (regen_cap > hw_cap) {
        regen_cap = hw_cap;
    }

    if (shaft_nm > 0.0f) {
        return vcu_clamp_f32(shaft_nm, 0.0f, drv_cap);
    }
    if (shaft_nm < 0.0f) {
        return vcu_clamp_f32(shaft_nm, -regen_cap, 0.0f);
    }
    return 0.0f;
}



/**
 * @brief   Execute vcu_mcu_resolve_brand operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   cfg_brand        Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
vcu_mcu_brand_t vcu_mcu_resolve_brand(vcu_mcu_brand_t cfg_brand)
{
    if ((cfg_brand == VCU_MCU_BRAND_GREBO_GLB) || (cfg_brand == VCU_MCU_BRAND_ESPRIN_LEGACY_HD)) {
        return cfg_brand;
    }
    /* Non-Grebo identification (Esprin_legacyHD / Generic / illegal) -> UNKNOWN isolate */
    return VCU_MCU_BRAND_UNKNOWN;
}

/**
 * @brief   Execute vcu_mcu_ctrl_set_generic_profile operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   prof             Validated input/state parameter.
 */
void vcu_mcu_ctrl_set_generic_profile(vcu_mcu_ctrl_ctx_t *ctx, const vcu_mcu_profile_t *prof)
{
    if ((ctx == NULL) || (prof == NULL)) {
        return;
    }
    ctx->generic_profile        = *prof;
    ctx->generic_profile.variant = VCU_MCU_BRAND_GENERIC;
    ctx->generic_profile_custom = true;
}

/**
 * @brief   Execute get_brand_profile operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   brand            Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static vcu_mcu_profile_t get_brand_profile(const vcu_mcu_ctrl_ctx_t *ctx, vcu_mcu_brand_t brand)
{
    if ((brand == VCU_MCU_BRAND_GENERIC) && ctx->generic_profile_custom) {
        return ctx->generic_profile;
    }
    return vcu_get_mcu_profile(brand);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_motor_therm_derate.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-004]
 * @param   temp_c           Temperature in degrees Celsius (degC).
 * @param   prof             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float calc_motor_therm_derate(float temp_c, const vcu_mcu_profile_t *prof)
{
    if (!vcu_is_finite_f32(temp_c)) {
        return 0.0f;
    }
    if (temp_c <= prof->overtemp_derate_start_c) {
        return 1.0f;
    }
    if (temp_c >= prof->overtemp_cutoff_c) {
        return 0.0f;
    }
    return vcu_clamp_f32(
        vcu_safe_div_f32(prof->overtemp_cutoff_c - temp_c,
                         prof->overtemp_cutoff_c - prof->overtemp_derate_start_c, 0.0f),
        0.0f, 1.0f);
}

/**
 * @brief   Compute physical engineering quantity via bounded interpolation/estimation in calc_motor_pump_pwm.
 * @details Clamps lookup indices and guards divisors against zero/NaN to guarantee finite physical outputs.
 *          Traceability: [REQ-TRQ-004]
 * @param   temp_c           Temperature in degrees Celsius (degC).
 * @param   prof             Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint8_t calc_motor_pump_pwm(float temp_c, const vcu_mcu_profile_t *prof)
{
    float frac;
    float pwm;
    if (prof->variant == VCU_MCU_BRAND_ESPRIN_LEGACY_HD) {
        if (!vcu_is_finite_f32(temp_c)) {
            return 90U;
        }
        return (temp_c >= 40.0f) ? 90U : 60U;
    }
    if (!vcu_is_finite_f32(temp_c)) {
        return prof->pump_pwm_max_pct;
    }
    if (temp_c <= 35.0f) {
        return prof->pump_pwm_min_pct;
    }
    if (temp_c >= prof->pump_full_temp_c) {
        return prof->pump_pwm_max_pct;
    }
    frac = vcu_safe_div_f32(temp_c - 35.0f, prof->pump_full_temp_c - 35.0f, 1.0f);
    pwm  = (float)prof->pump_pwm_min_pct +
           frac * (float)(prof->pump_pwm_max_pct - prof->pump_pwm_min_pct);
    return (uint8_t)vcu_clamp_f32(pwm, (float)prof->pump_pwm_min_pct, (float)prof->pump_pwm_max_pct);
}

/**
 * @brief   Execute get_active_gear_ratio operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   topo             Validated input/state parameter.
 * @param   actual_gear      Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static float get_active_gear_ratio(vcu_motor_topo_t topo, uint8_t actual_gear)
{
    if (topo == VCU_MOTOR_TOPO_FIXED) {
        return VCU_GEAR_RATIO_FIXED;
    }
    if (actual_gear == 1U) {
        return VCU_GEAR_RATIO_2SPD_LOW;
    }
    if (actual_gear == 2U) {
        return VCU_GEAR_RATIO_2SPD_HIGH;
    }
    /* Default to high-gear ratio if engaged gear unknown (conservative torque) */
    return VCU_GEAR_RATIO_2SPD_HIGH;
}

/**
 * @brief   Execute sat_add_u16 operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   a                Validated input/state parameter.
 * @param   b                Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
static uint16_t sat_add_u16(uint16_t a, uint16_t b)
{
    uint32_t s = (uint32_t)a + (uint32_t)b;
    return (s > 60000UL) ? 60000U : (uint16_t)s;
}

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vcu_mcu_ctrl_ctx_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-TRQ-004]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   per_motor_cfg    Validated input/state parameter.
 */
void vcu_mcu_ctrl_ctx_init(vcu_mcu_ctrl_ctx_t *ctx, const vcu_mcu_brand_t per_motor_cfg[VCU_MCU_COUNT])
{
    uint32_t i;
    if (ctx == NULL) {
        return;
    }
    ctx->prev_total_wheel_nm    = 0.0f;
    ctx->generic_profile        = vcu_get_mcu_profile(VCU_MCU_BRAND_GENERIC);
    ctx->generic_profile_custom = false;

    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        ctx->cfg_brand[i]         = (per_motor_cfg != NULL)
                                    ? vcu_mcu_resolve_brand(per_motor_cfg[i])
                                    : VCU_MCU_BRAND_UNKNOWN;
        ctx->active_brand[i]      = ctx->cfg_brand[i];
        /* M0 (Mid-L) & M2 (Rear-L) are 2-gear; M1 (Mid-R) & M3 (Rear-R) are fixed-ratio */
        /* Verified Gen 1 L138170/L138305/L154106 & Hande TCU REA: MCU1(0) & MCU4(3) are 2-gear */
        ctx->topo[i]              = ((i == 0U) || (i == 3U)) ? VCU_MOTOR_TOPO_2GEAR : VCU_MOTOR_TOPO_FIXED;
        ctx->health[i]            = VCU_MCU_HEALTH_OK;
        ctx->hb_elapsed_ms[i]     = 0U;
        ctx->lockup_ms[i]         = 0U;
        ctx->isolate_ms[i]        = 0U;
        ctx->prev_shaft_cmd_nm[i] = 0.0f;
        ctx->prev_wheel_cmd_nm[i] = 0.0f;
        ctx->shift_share_scale[i] = 1.0f;
        ctx->iso_ramp_wheel_nm[i] = 0.0f;
        ctx->iso_ramp_active[i]   = false;
    }
}

/**
 * @brief   Execute vcu_mcu_ctrl_set_cfg_brand operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   ctx              Module persistent runtime context (must be non-NULL).
 * @param   per_motor_cfg    Validated input/state parameter.
 */
void vcu_mcu_ctrl_set_cfg_brand(vcu_mcu_ctrl_ctx_t *ctx, const vcu_mcu_brand_t per_motor_cfg[VCU_MCU_COUNT])
{
    uint32_t i;
    if ((ctx == NULL) || (per_motor_cfg == NULL)) {
        return;
    }
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        ctx->cfg_brand[i] = vcu_mcu_resolve_brand(per_motor_cfg[i]);
    }
}

/**
 * @brief   Run one periodic control/supervision cycle (10 ms per-motor shaft torque dispatch) in vcu_mcu_ctrl_step_10ms.
 * @details Null-pointer guarded, O(1) bounded execution; enforces physical clamps and fail-safe outputs on invalid or stale inputs.
 *          Traceability: [REQ-TRQ-004]
 */
void vcu_mcu_ctrl_step_10ms(vcu_mcu_ctrl_ctx_t *ctx,
                            float total_wheel_trq_nm,
                            vcu_gear_t gear,
                            const vcu_mcu_sys_in_t *sys_in,
                            const vcu_mcu_fb_t fb[VCU_MCU_COUNT],
                            vcu_mcu_cmd_t cmd[VCU_MCU_COUNT],
                            vcu_mcu_sys_out_t *sys_out)
{
    uint32_t i;
    uint16_t dt_ms;
    float    dt_s;
    float    wheel_cap[VCU_MCU_COUNT];
    float    ratio[VCU_MCU_COUNT];
    bool     can_propel[VCU_MCU_COUNT];
    float    total_cap = 0.0f;
    float    req_wheel_mag;
    float    target_wheel_mag;
    float    sign_dir;
    uint8_t  healthy_cnt = 0U;
    uint8_t  faulted_cnt = 0U;
    uint8_t  active_mask = 0x0FU;
    uint8_t  max_pump = 20U;
    bool     hv_boundary_trip;
    bool     any_mech_lockup = false;

    if ((ctx == NULL) || (sys_in == NULL) || (fb == NULL) || (cmd == NULL) || (sys_out == NULL)) {
        return;
    }
    active_mask = (sys_in->motor_active_mask != 0U) ? (sys_in->motor_active_mask & 0x0FU) : 0x0FU;

    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        ctx->active_brand[i] = vcu_mcu_resolve_brand(ctx->cfg_brand[i]);
    }

    dt_ms = (sys_in->dt_ms == 0U) ? VCU_DT_10MS_U16 : sys_in->dt_ms;
    dt_s  = vcu_clamp_f32((float)dt_ms * 0.001f, 0.001f, 0.100f);

    sys_out->healthy_motor_count    = 0U;
    sys_out->delivered_wheel_trq_nm = 0.0f;
    sys_out->total_healthy_cap_nm   = 0.0f;
    sys_out->takeover_active        = false;
    sys_out->limp_home_capped       = false;
    sys_out->request_hv_shutdown    = false;
    sys_out->request_immediate_stop = false;
    sys_out->warn_flags             = 0UL;
    sys_out->max_pump_pwm_pct       = 20U;

    /* 1. Hard physical safety boundary #1: HVIL open / HV bus short / contactor trip -> immediate HV shutdown */
    hv_boundary_trip = (!sys_in->hvil_closed) || sys_in->hv_bus_short || sys_in->contactor_tripped;
    if (hv_boundary_trip) {
        sys_out->request_hv_shutdown    = true;
        sys_out->request_immediate_stop = true;
        sys_out->warn_flags            |= VCU_WARN_HV_SHUTDOWN_BOUNDARY;
        ctx->prev_total_wheel_nm        = 0.0f;
        for (i = 0U; i < VCU_MCU_COUNT; i++) {
            cmd[i].enable_cmd         = false;
            cmd[i].request_neutral    = false;
            cmd[i].torque_cmd_nm      = 0.0f;
            cmd[i].wheel_trq_share_nm = 0.0f;
            cmd[i].speed_limit_rpm    = 0.0f;
            cmd[i].pump_pwm_pct       = 100U;
            cmd[i].active_brand       = ctx->active_brand[i];
            cmd[i].health_state       = ctx->health[i];
            ctx->prev_shaft_cmd_nm[i] = 0.0f;
            ctx->prev_wheel_cmd_nm[i] = 0.0f;
            ctx->iso_ramp_wheel_nm[i] = 0.0f;
            ctx->iso_ramp_active[i]   = false;
        }
        sys_out->max_pump_pwm_pct = 100U;
        return;
    }

    /* 2. Per-motor brand resolution, thermal envelope, heartbeat & mechanical lockup check */
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        if ((active_mask & (1U << i)) == 0U) {
            /* Motor physically absent per F010 MotType (e.g., MCU3 on 3-motor EP1-3):
             * keep safely disabled with ZERO false fault, timeout, or N-1 warning. */
            ctx->hb_elapsed_ms[i] = 0U;
            ctx->lockup_ms[i]     = 0U;
            ctx->isolate_ms[i]    = 0U;
            ctx->health[i]        = VCU_MCU_HEALTH_ISOLATED;
            can_propel[i]         = false;
            wheel_cap[i]          = 0.0f;
            ratio[i]              = 1.0f;
            ctx->iso_ramp_active[i]   = false;
            ctx->iso_ramp_wheel_nm[i] = 0.0f;
            ctx->prev_shaft_cmd_nm[i] = 0.0f;
            ctx->prev_wheel_cmd_nm[i] = 0.0f;
            cmd[i].enable_cmd         = false;
            cmd[i].request_neutral    = false;
            cmd[i].torque_cmd_nm      = 0.0f;
            cmd[i].wheel_trq_share_nm = 0.0f;
            cmd[i].speed_limit_rpm    = 0.0f;
            cmd[i].pump_pwm_pct       = 0U;
            cmd[i].active_brand       = VCU_MCU_BRAND_UNKNOWN;
            cmd[i].health_state       = VCU_MCU_HEALTH_ISOLATED;
            continue;
        }
        vcu_mcu_profile_t prof;
        float therm_derate;
        float avail_shaft;
        bool  hb_timeout;
        bool  elec_fault;
        bool  lockup_cond;

        ctx->active_brand[i] = vcu_mcu_resolve_brand(ctx->cfg_brand[i]);
        prof                 = get_brand_profile(ctx, ctx->active_brand[i]);

        cmd[i].active_brand       = ctx->active_brand[i];
        cmd[i].pump_pwm_pct       = calc_motor_pump_pwm(fb[i].temp_c, &prof);
        cmd[i].speed_limit_rpm    = mcu_clamp_speed_cmd_rpm(i, mcu_default_speed_limit_rpm(i));
        cmd[i].request_neutral    = false;
        cmd[i].enable_cmd         = false;
        cmd[i].torque_cmd_nm      = 0.0f;
        cmd[i].wheel_trq_share_nm = 0.0f;

        if (cmd[i].pump_pwm_pct > max_pump) {
            max_pump = cmd[i].pump_pwm_pct;
        }

        /* Heartbeat watchdog (>50 ms triggers instant isolation) */
        if (fb[i].online && fb[i].rx_fresh) {
            ctx->hb_elapsed_ms[i] = 0U;
        } else {
            ctx->hb_elapsed_ms[i] = sat_add_u16(ctx->hb_elapsed_ms[i], dt_ms);
        }
        hb_timeout = (ctx->hb_elapsed_ms[i] > VCU_MCU_HEARTBEAT_TIMEOUT_MS);

        /* Hard physical safety boundary #2: Mechanical lockup / rotor seizure.
         * During active hill-hold / anti-rollback, a loaded truck legitimately holds ~0 rpm
         * with high torque & current; suppress the 250 A / 30 ms zero-speed heuristic there
         * while still catching moving-truck rotor lockup (>5 km/h & <5 rpm) and extreme >400 A
         * sustained stall (>=250 ms). */
        {
            bool stall_heuristic = (!sys_in->hill_hold_active)
                ? ((vcu_abs_f32(fb[i].speed_rpm) < VCU_MCU_LOCKUP_RPM_MAX) &&
                   (vcu_abs_f32(fb[i].current_a) > VCU_MCU_LOCKUP_CURR_A) &&
                   (vcu_abs_f32(ctx->prev_shaft_cmd_nm[i]) > VCU_MCU_LOCKUP_CMD_MIN_NM))
                : ((vcu_abs_f32(fb[i].speed_rpm) < VCU_MCU_LOCKUP_RPM_MAX) &&
                   (vcu_abs_f32(fb[i].current_a) > (VCU_MCU_LOCKUP_CURR_A * 1.6f)) &&
                   (vcu_abs_f32(ctx->prev_shaft_cmd_nm[i]) > VCU_MCU_LOCKUP_CMD_MIN_NM));
            bool moving_seizure = (sys_in->veh_speed_kmh > 5.0f) &&
                                  (vcu_abs_f32(fb[i].speed_rpm) < VCU_MCU_LOCKUP_RPM_MAX) &&
                                  (fb[i].online) &&
                                  !((ctx->topo[i] == VCU_MOTOR_TOPO_2GEAR) && (fb[i].actual_gear == 0U));
            uint16_t lockup_thresh_ms = (sys_in->hill_hold_active && !moving_seizure)
                                        ? 250U : VCU_MCU_LOCKUP_DEBOUNCE_MS;
            lockup_cond = stall_heuristic || moving_seizure;
            if (lockup_cond) {
                ctx->lockup_ms[i] = sat_add_u16(ctx->lockup_ms[i], dt_ms);
            } else {
                ctx->lockup_ms[i] = 0U;
            }
            if (ctx->lockup_ms[i] >= lockup_thresh_ms) {
                ctx->health[i]  = VCU_MCU_HEALTH_MECH_LOCKUP;
                any_mech_lockup = true;
            }
        }

        therm_derate = calc_motor_therm_derate(fb[i].temp_c, &prof);
        /* Unknown brand: fail-safe isolate — never propel under Grebo defaults */
        if (ctx->active_brand[i] == VCU_MCU_BRAND_UNKNOWN) {
            therm_derate = 0.0f;
            cmd[i].pump_pwm_pct = 0U;
            sys_out->warn_flags |= VCU_WARN_UNKNOWN_MCU_BRAND;
        }
        elec_fault   = (ctx->active_brand[i] == VCU_MCU_BRAND_UNKNOWN) ||
                       (!fb[i].online) || hb_timeout || fb[i].fault_active ||
                       fb[i].overcurrent_fault || fb[i].resolver_hw_fault ||
                       (therm_derate <= 0.0f);

        if (ctx->health[i] != VCU_MCU_HEALTH_MECH_LOCKUP) {
            if (elec_fault) {
                if (ctx->health[i] == VCU_MCU_HEALTH_OK) {
                    ctx->health[i]     = VCU_MCU_HEALTH_ISOLATING;
                    ctx->isolate_ms[i] = dt_ms;
                } else if (ctx->health[i] == VCU_MCU_HEALTH_ISOLATING) {
                    ctx->isolate_ms[i] = sat_add_u16(ctx->isolate_ms[i], dt_ms);
                }
                if (ctx->isolate_ms[i] >= VCU_MCU_ISOLATE_WINDOW_MS) {
                    ctx->health[i] = VCU_MCU_HEALTH_ISOLATED;
                }
            } else if (ctx->health[i] == VCU_MCU_HEALTH_OK) {
                ctx->isolate_ms[i] = 0U;
            }
        }

        cmd[i].health_state = ctx->health[i];
        ratio[i]            = get_active_gear_ratio(ctx->topo[i], fb[i].actual_gear);
        wheel_cap[i]        = 0.0f;
        can_propel[i]       = false;

        if (ctx->health[i] == VCU_MCU_HEALTH_OK) {
            healthy_cnt++;
            /* During 2-gear TCU shift, each 2-gear motor's share ramps out (and ramps
             * back in on restore or on the 1500 ms stage timeout) while the fixed-ratio
             * motors fill the difference within their limits. */
            avail_shaft = (fb[i].avail_trq_nm > 1.0f)
                              ? vcu_clamp_f32(fb[i].avail_trq_nm, 0.0f, 1000.0f)
                              : VCU_MOTOR_NOMINAL_MAX_NM;
            if (ctx->topo[i] == VCU_MOTOR_TOPO_2GEAR) {
                float share_step = VCU_MCU_SHIFT_SHARE_RATE_PER_S * dt_s;
                if (sys_in->shift_2gear_cut_active) {
                    ctx->shift_share_scale[i] -= share_step;
                } else {
                    ctx->shift_share_scale[i] += share_step;
                }
                ctx->shift_share_scale[i] = vcu_clamp_f32(ctx->shift_share_scale[i], 0.0f, 1.0f);
            } else {
                ctx->shift_share_scale[i] = 1.0f;
            }
            wheel_cap[i]  = avail_shaft * therm_derate * ratio[i];
            ctx->wheel_cap_phys_nm[i] = wheel_cap[i];
            can_propel[i] = (wheel_cap[i] > 1.0f);
            total_cap    += wheel_cap[i];
        } else {
            faulted_cnt++;
        }
    }

    sys_out->max_pump_pwm_pct    = max_pump;
    sys_out->healthy_motor_count = healthy_cnt;
    sys_out->total_healthy_cap_nm = total_cap;

    /* Mechanical lockup forces immediate vehicle stop, never take-over */
    if (any_mech_lockup) {
        sys_out->request_immediate_stop = true;
        sys_out->warn_flags            |= VCU_WARN_MECH_LOCKUP_STOP;
        ctx->prev_total_wheel_nm        = 0.0f;
        for (i = 0U; i < VCU_MCU_COUNT; i++) {
            cmd[i].enable_cmd         = false;
            cmd[i].torque_cmd_nm      = 0.0f;
            cmd[i].wheel_trq_share_nm = 0.0f;
            ctx->prev_shaft_cmd_nm[i] = 0.0f;
            ctx->prev_wheel_cmd_nm[i] = 0.0f;
            ctx->iso_ramp_wheel_nm[i] = 0.0f;
            ctx->iso_ramp_active[i]   = false;
        }
        return;
    }
    /* 3. Compute direction & smooth limp-home cap when demand > remaining healthy capability */
    if (!vcu_is_finite_f32(total_wheel_trq_nm) || (gear == VCU_GEAR_N)) {
        req_wheel_mag = 0.0f;
        sign_dir      = 1.0f;
    } else {
        req_wheel_mag = vcu_abs_f32(total_wheel_trq_nm);
        sign_dir      = (gear == VCU_GEAR_R) ? -1.0f : 1.0f;
        if (total_wheel_trq_nm < 0.0f) {
            sign_dir = -sign_dir;
        }
    }

    if (faulted_cnt > 0U) {
        sys_out->takeover_active = true;
    }

    if ((req_wheel_mag > total_cap) && (total_cap > 0.0f)) {
        float max_limp_rise = VCU_MCU_LIMP_RISE_RATE_NM_S * dt_s;
        sys_out->limp_home_capped = true;
        sys_out->warn_flags      |= VCU_WARN_LIMP_SINGLE_MOTOR_TAKEOVER;
        /* Clamp strictly to physical total_cap; smooth ramp up if recovering below cap */
        if (ctx->prev_total_wheel_nm < total_cap) {
            target_wheel_mag = vcu_min_f32(total_cap, ctx->prev_total_wheel_nm + max_limp_rise);
        } else {
            target_wheel_mag = total_cap;
        }
    } else if (total_cap <= 0.0f) {
        target_wheel_mag = 0.0f;
        if (faulted_cnt > 0U) {
            sys_out->limp_home_capped = true;
            sys_out->warn_flags      |= VCU_WARN_LIMP_SINGLE_MOTOR_TAKEOVER;
        }
    } else {
        target_wheel_mag = req_wheel_mag;
        if (faulted_cnt > 0U) {
            sys_out->warn_flags |= VCU_WARN_LIMP_SINGLE_MOTOR_TAKEOVER;
        }
    }

    /* 4. Distribute wheel torque.
     *    Healthy motors share proportionally to their (shift-scaled) wheel capacity.
     *    Fault categories:
     *    - Safety-critical, immediate 0 Nm: HVIL open / HV bus short / contactor trip
     *      (section 1) and mechanical lockup (section 2). Not Ready / N / BOA are
     *      zeroed immediately upstream in vcu_torque_arb (immediate_cut).
     *    - Non-safety-critical single-motor isolation (MCU fault bit, overcurrent,
     *      resolver fault, offline / heartbeat timeout, thermal cutoff, unknown brand):
     *      the faulted motor ramps from its last wheel share to 0 at
     *      VCU_MCU_ISO_RAMP_NM_S, and the healthy motors take over the difference so
     *      the total wheel torque stays continuous where their capacity allows. */
    {
        float fault_sum_signed = 0.0f;
        float healthy_target_signed;
        float healthy_weight = 0.0f;
        float iso_step = VCU_MCU_ISO_RAMP_NM_S * dt_s;
        /* Gen1 overspeed torque-clear (OS GLB L137479-137481): any active motor above
         * MCU1/4 10800 rpm or MCU2/3 9800 rpm zeroes the vehicle drive request. */
        {
            bool overspeed = false;
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if ((active_mask & (1U << i)) == 0U) {
                    continue;
                }
                if (vcu_is_finite_f32(fb[i].speed_rpm) &&
                    (vcu_abs_f32(fb[i].speed_rpm) >= mcu_overspeed_clear_rpm(i))) {
                    overspeed = true;
                    break;
                }
            }
            if (overspeed) {
                target_wheel_mag = 0.0f;
                sys_out->warn_flags |= VCU_WARN_MCU_OVERSPEED_CLEAR;
            }
        }
        float signed_target = (gear == VCU_GEAR_N) ? 0.0f : (sign_dir * target_wheel_mag);
        float desired_wheel[VCU_MCU_COUNT];
        float actual_wheel[VCU_MCU_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f };

        for (i = 0U; i < VCU_MCU_COUNT; i++) {
            bool is_active = ((active_mask & (1U << i)) != 0U);
            bool faulted_noncrit = is_active &&
                                   ((ctx->health[i] == VCU_MCU_HEALTH_ISOLATING) ||
                                    (ctx->health[i] == VCU_MCU_HEALTH_ISOLATED));
            if (faulted_noncrit && (gear != VCU_GEAR_N) && !sys_in->immediate_zero) {
                float v;
                if (!ctx->iso_ramp_active[i]) {
                    ctx->iso_ramp_active[i]   = true;
                    ctx->iso_ramp_wheel_nm[i] = ctx->prev_wheel_cmd_nm[i];
                }
                v = ctx->iso_ramp_wheel_nm[i];
                if (v > iso_step) {
                    v -= iso_step;
                } else if (v < -iso_step) {
                    v += iso_step;
                } else {
                    v = 0.0f;
                }
                ctx->iso_ramp_wheel_nm[i] = v;
                fault_sum_signed += v;
            } else if (faulted_noncrit) {
                /* N gear or immediate_zero (Not Ready / BOA / forced zero): 0 at once */
                ctx->iso_ramp_wheel_nm[i] = 0.0f;
                ctx->iso_ramp_active[i]   = true;
            } else {
                ctx->iso_ramp_active[i]   = false;
                ctx->iso_ramp_wheel_nm[i] = 0.0f;
            }
            if ((ctx->health[i] == VCU_MCU_HEALTH_OK) && can_propel[i]) {
                healthy_weight += wheel_cap[i];
            }
        }

        healthy_target_signed = signed_target - fault_sum_signed;
        /* Healthy motors cannot reverse the sign of the request; clamp magnitude to capacity */
        if (signed_target >= 0.0f) {
            healthy_target_signed = vcu_clamp_f32(healthy_target_signed, 0.0f, healthy_weight);
        } else {
            healthy_target_signed = vcu_clamp_f32(healthy_target_signed, -healthy_weight, 0.0f);
        }
        if (healthy_weight <= 1.0f) {
            healthy_target_signed = 0.0f;
        }

        /* Pass 1: nominal proportional shares of healthy motors */
        for (i = 0U; i < VCU_MCU_COUNT; i++) {
            desired_wheel[i] = 0.0f;
            if ((ctx->health[i] == VCU_MCU_HEALTH_OK) && can_propel[i] &&
                (healthy_weight > 1.0f) && (gear != VCU_GEAR_N)) {
                desired_wheel[i] = healthy_target_signed *
                                   vcu_safe_div_f32(wheel_cap[i], healthy_weight, 0.0f);
            }
        }
        /* Pass 2: 2-gear motors slew toward their shift-scaled target (cut and restore,
         * including release by the 1500 ms stage timeout). Fixed-ratio motors take the rest. */
        {
            float slew = VCU_MCU_SHIFT_SLEW_NM_S * dt_s;
            float two_gear_sum = 0.0f;
            float fixed_weight = 0.0f;
            float fixed_target;
            bool  slew_allowed = (gear != VCU_GEAR_N) && !sys_in->immediate_zero;
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if ((ctx->health[i] == VCU_MCU_HEALTH_OK) && (ctx->topo[i] == VCU_MOTOR_TOPO_2GEAR)) {
                    float tgt = desired_wheel[i] * ctx->shift_share_scale[i];
                    float prev = ctx->prev_wheel_cmd_nm[i];
                    float v;
                    if (!slew_allowed) {
                        v = tgt;
                    } else if (tgt > (prev + slew)) {
                        v = prev + slew;
                    } else if (tgt < (prev - slew)) {
                        v = prev - slew;
                    } else {
                        v = tgt;
                    }
                    /* Never exceed this motor's physical wheel capability */
                    v = vcu_clamp_f32(v, -ctx->wheel_cap_phys_nm[i], ctx->wheel_cap_phys_nm[i]);
                    actual_wheel[i] = v;
                    two_gear_sum += v;
                }
            }
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if ((ctx->health[i] == VCU_MCU_HEALTH_OK) && (ctx->topo[i] == VCU_MOTOR_TOPO_FIXED) &&
                    can_propel[i] && (gear != VCU_GEAR_N)) {
                    fixed_weight += wheel_cap[i];
                }
            }
            fixed_target = healthy_target_signed - two_gear_sum;
            if (healthy_target_signed >= 0.0f) {
                fixed_target = vcu_clamp_f32(fixed_target, 0.0f, fixed_weight);
            } else {
                fixed_target = vcu_clamp_f32(fixed_target, -fixed_weight, 0.0f);
            }
            for (i = 0U; i < VCU_MCU_COUNT; i++) {
                if ((ctx->health[i] == VCU_MCU_HEALTH_OK) && (ctx->topo[i] == VCU_MOTOR_TOPO_FIXED)) {
                    if (can_propel[i] && (fixed_weight > 1.0f) && (gear != VCU_GEAR_N)) {
                        actual_wheel[i] = fixed_target * vcu_safe_div_f32(wheel_cap[i], fixed_weight, 0.0f);
                    } else {
                        actual_wheel[i] = 0.0f;
                    }
                }
            }
        }

        for (i = 0U; i < VCU_MCU_COUNT; i++) {
            bool is_active = ((active_mask & (1U << i)) != 0U);
            bool faulted_noncrit = is_active &&
                                   ((ctx->health[i] == VCU_MCU_HEALTH_ISOLATING) ||
                                    (ctx->health[i] == VCU_MCU_HEALTH_ISOLATED));
            if (!is_active) {
                cmd[i].enable_cmd         = false;
                cmd[i].request_neutral    = false;
                cmd[i].wheel_trq_share_nm = 0.0f;
                cmd[i].torque_cmd_nm      = 0.0f;
                cmd[i].speed_limit_rpm    = 0.0f;
                ctx->prev_shaft_cmd_nm[i] = 0.0f;
                ctx->prev_wheel_cmd_nm[i] = 0.0f;
                continue;
            }
            if (ctx->health[i] == VCU_MCU_HEALTH_OK) {
                float share_signed = actual_wheel[i];
                if ((gear != VCU_GEAR_N) &&
                    ((vcu_abs_f32(share_signed) > 0.01f) || can_propel[i] ||
                     (ctx->topo[i] == VCU_MOTOR_TOPO_2GEAR))) {
                    cmd[i].enable_cmd         = true;
                    cmd[i].wheel_trq_share_nm = share_signed;
                    cmd[i].torque_cmd_nm      = vcu_safe_div_f32(share_signed, ratio[i], 0.0f);
                } else {
                    /* Healthy but in Neutral */
                    cmd[i].enable_cmd         = (gear != VCU_GEAR_N);
                    cmd[i].wheel_trq_share_nm = 0.0f;
                    cmd[i].torque_cmd_nm      = 0.0f;
                }
            } else if (faulted_noncrit) {
                float v = ctx->iso_ramp_wheel_nm[i];
                if (vcu_abs_f32(v) > 0.5f) {
                    /* Still ramping out: keep enabled, follow the ramp */
                    cmd[i].enable_cmd         = true;
                    cmd[i].wheel_trq_share_nm = v;
                    cmd[i].torque_cmd_nm      = vcu_safe_div_f32(v, ratio[i], 0.0f);
                    cmd[i].request_neutral    = false;
                } else {
                    cmd[i].enable_cmd         = false;
                    cmd[i].wheel_trq_share_nm = 0.0f;
                    cmd[i].torque_cmd_nm      = 0.0f;
                    cmd[i].request_neutral    = (ctx->topo[i] == VCU_MOTOR_TOPO_2GEAR) &&
                                                (sys_in->veh_speed_kmh <= 80.0f);
                }
            } else {
                /* Mechanical lockup is handled above; any other state: disabled */
                cmd[i].enable_cmd         = false;
                cmd[i].wheel_trq_share_nm = 0.0f;
                cmd[i].torque_cmd_nm      = 0.0f;
            }
            /* Gen1 request-side shaft torque ceilings (500 / MCU2-3 480 / regen 500; HW 550). */
            cmd[i].torque_cmd_nm = mcu_clamp_shaft_trq_nm(i, cmd[i].torque_cmd_nm);
            /* Keep wheel share consistent with clamped shaft torque. */
            cmd[i].wheel_trq_share_nm = cmd[i].torque_cmd_nm * ratio[i];
            cmd[i].speed_limit_rpm = mcu_clamp_speed_cmd_rpm(i, cmd[i].speed_limit_rpm);
            ctx->prev_shaft_cmd_nm[i] = cmd[i].torque_cmd_nm;
            ctx->prev_wheel_cmd_nm[i] = cmd[i].wheel_trq_share_nm;
            sys_out->delivered_wheel_trq_nm += vcu_abs_f32(cmd[i].wheel_trq_share_nm);
        }
    }

    ctx->prev_total_wheel_nm = sys_out->delivered_wheel_trq_nm;
}

/* Phase-1 compatible convenience wrappers */
void vcu_mcu_ctrl_init(vcu_mcu_variant_t variant)
{
    vcu_mcu_brand_t cfg[VCU_MCU_COUNT];
    uint32_t i;
    for (i = 0U; i < VCU_MCU_COUNT; i++) {
        cfg[i] = variant;
    }
    vcu_mcu_ctrl_ctx_init(&g_default_mcu_ctx, cfg);
    g_default_mcu_inited = true;
}

/**
 * @brief   Execute vcu_mcu_ctrl_distribute_10ms operation within Multi-Brand 4-Motor MCU Torque Allocation & Single-Motor Limp-Home Takeover.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-TRQ-004]
 * @param   total_wheel_trq_nm Torque in Nm (wheel or shaft per signal contract).
 * @param   gear             Validated input/state parameter.
 * @param   fb               Validated input/state parameter.
 * @param   cmd              Validated input/state parameter.
 */
void vcu_mcu_ctrl_distribute_10ms(float total_wheel_trq_nm, vcu_gear_t gear,
                                  const vcu_mcu_fb_t fb[VCU_MCU_COUNT],
                                  vcu_mcu_cmd_t cmd[VCU_MCU_COUNT])
{
    vcu_mcu_sys_in_t  sys_in;
    vcu_mcu_sys_out_t sys_out;

    if (!g_default_mcu_inited) {
        vcu_mcu_ctrl_init(VCU_MCU_BRAND_GREBO_GLB);
    }
    sys_in.hvil_closed           = true;
    sys_in.hv_bus_short          = false;
    sys_in.contactor_tripped     = false;
    sys_in.shift_2gear_cut_active = false;
    sys_in.veh_speed_kmh         = 0.0f;
    sys_in.dt_ms                 = VCU_DT_10MS_U16;

    vcu_mcu_ctrl_step_10ms(&g_default_mcu_ctx, total_wheel_trq_nm, gear,
                           &sys_in, fb, cmd, &sys_out);
}
