/**
 * @file    vcu_torque_arb.h
 * @brief   Windrose VCU Gen 2 Torque Arbiter (S-Curve, Closed-Loop Creep, Anti-Rollback, Regen Fade, 10 km/h Rev Cap)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#ifndef VCU_TORQUE_ARB_H
#define VCU_TORQUE_ARB_H

#include "vcu_types.h"
#include "vcu_config.h"

typedef struct {
    bool              hv_ready;
    vcu_gear_t        gear;
    vcu_drive_mode_t  drive_mode;
    vcu_mcu_variant_t mcu_variant;
    float             pedal_pct;            /* Validated 0..100% from safety_mon */
    float             veh_speed_kmh;        /* Non-negative vehicle speed magnitude */
    bool              brake_valid;
    bool              boa_latched;
    bool              force_zero_torque;
    float             safety_derate_factor; /* 0.0 .. 1.0 */
    float             mcu_max_temp_c;
    bool              use_per_motor_array;
    uint8_t           motor_active_mask;
    float             per_motor_temp_c[4];
    vcu_mcu_brand_t   per_motor_brand[4];
    bool              asr_active;
    float             asr_limit_trq_nm;     /* Non-negative cap when ASR active */
    uint8_t           regen_paddle_level;   /* 0=off, 1=low, 2=mid, 3=high */
    bool              shift_2gear_cut;      /* True during 2-gear TCU shift */

    /* Gen 2 closed-loop creep & anti-rollback inputs (0/false safe defaults) */
    float             signed_veh_speed_kmh; /* + forward, - backward (fused from MCU signed RPM + EBS) */
    bool              signed_speed_valid;   /* True when direction is measured (MCU RPM / signed sensor) */
    float             veh_mass_kg;          /* Estimated GVW/GCW (kg) from EBS CVW / ECAS; <=0 uses default */
    float             brake_pedal_pct;      /* 0..100% from EBS EBC1 0x18F0010B */
    bool              epb_applied;          /* EPB 0x18FE1250 */
    bool              autohold_active;      /* EPB 0x18FE1250 */
    float             actual_wheel_trq_nm;  /* Signed total wheel torque feedback (+ fwd, - rev) */
    bool              actual_trq_valid;
    float             ext_grade_pct;        /* Optional external world-frame grade (+ uphill fwd) */
    bool              ext_grade_valid;

    /* Gen 2 adaptive & power/speed limit inputs (0/false safe defaults) */
    bool              abs_active;               /* EBS ABS active -> inhibit brake-pedal regen */
    float             bms_dischg_power_limit_kw;/* BMS max discharge power (kW, >= 0) */
    float             bms_chg_power_limit_kw;   /* BMS max charge/regen power (kW, >= 0) */
    bool              bms_power_limit_valid;    /* True when BMS power limits are live */
    float             max_speed_limit_kmh;      /* Market config-word speed cap (<=0 -> 89 km/h default) */
    float             tire_radius_m;            /* Dynamic F010[11] tire radius (<=0.1 -> VCU_TIRE_ROLL_RADIUS_M fallback) */
    float             bms_soc_pct;              /* Real-time BMS pack SOC (0..100%) for full-charge regen gate */
    bool              bms_soc_valid;            /* True when BMS SOC frame is fresh/valid */
    float             bms_min_cell_temp_c;      /* Minimum cell temperature (degC), CMU TEMP_VOLT min across CMU1..6 */
    bool              bms_min_cell_temp_valid;  /* True once a CMU TEMP_VOLT frame has been decoded (not the init default) */
} vcu_torque_in_t;

typedef struct {
    float   target_wheel_trq_nm;   /* S-curve rate-limited final drive torque (>= 0) */
    float   raw_arbitrated_trq_nm; /* Pre-rate-limiter arbitrated drive torque */
    float   regen_wheel_trq_nm;    /* Smooth low-speed-faded electric regen torque (>= 0 magnitude) */
    float   creep_trq_nm;
    float   creep_trq_cap_nm;      /* Active load/grade-scaled creep torque cap (Nm wheel) */
    float   grade_est_pct;         /* Active opposing grade % in selected gear (+ = uphill opposing) */
    float   thermal_derate_factor;
    bool    rev_speed_capped;
    bool    asr_clamped;
    bool    regen_low_speed_faded;
    bool    rollback_detected;
    bool    creep_saturated;
    bool    hill_hold_failed;
    bool    brake_handover_active;
    uint8_t mcu_pump_pwm_pct;
    bool    brake_regen_active;
    bool    bms_dischg_limited;
    bool    bms_regen_limited;
    bool    max_speed_limited;
    bool    soc_regen_inhibited;   /* True when BMS SOC >96% (hysteresis <=95%) inhibits regen */
    bool    cold_regen_inhibited;  /* True when min cell temp < 5 degC inhibits regen (pending Wen confirmation) */
} vcu_torque_out_t;

typedef struct {
    float      prev_trq_nm;
    float      prev_rate_nm_s;
    float      prev_regen_nm;
    float      prev_speed_kmh;
    float      regen_fall_ceiling_nm;
    bool       speed_seen;
    bool       regen_hold_no_rise;
    bool       regen_soc_inhibited; /* Gen1 OS:4162-4163 hysteresis latch (>96% cut, <=95% enable) */

    /* Closed-loop creep & anti-rollback state */
    float      creep_int_nm;
    float      grade_est_signed_pct; /* World-frame grade % (+ uphill forward) */
    float      prev_signed_spd_kmh;
    float      accel_filt_mps2;
    bool       signed_spd_seen;
    uint16_t   hold_fail_ms;
    bool       hold_fail_latched;
    vcu_gear_t prev_gear;
} vcu_torque_ctx_t;

/**
 * @brief Initialise the torque arbitration context: filters, previous outputs, creep and hill-hold
 *        states, grade estimator.
 * @param ctx  Torque context (NULL ignored).
 */
void vcu_torque_init(vcu_torque_ctx_t *ctx);
/**
 * @brief 10 ms torque arbitration: ECO-only drive map from pedal and speed, reverse speed cap, creep
 *        and hill-hold with mass/grade dependent cap, coast and brake regen with low-speed fade, SOC
 *        and low-temperature regen inhibit (min cell < 5 degC, pending confirmation), speed limiter,
 *        fault derate, and rate/jerk limited output torque.
 * @param ctx  Torque context.
 * @param in  Driver, vehicle and BMS inputs.
 * @param dt_s  Step in s.
 * @param out  Wheel torque request and limit flags.
 */
void vcu_torque_step(vcu_torque_ctx_t *ctx, const vcu_torque_in_t *in,
                     float dt_s, vcu_torque_out_t *out);

#endif /* VCU_TORQUE_ARB_H */
