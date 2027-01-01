/**
 * @file    vcu_config.h
 * @brief   Windrose VCU Gen 2 Vehicle & Multi-Brand MCU Configuration
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Explicit MCU thermal/cooling profile table for Grebo_GLB (格雷博),
 * Gen 2 targets Grebo only; Esprin_legacyHD (伊斯普林, formerly labeled HD, NOT 汉德)
 * remains an identification value used only to reject a non-Grebo MCU.
 */
#ifndef VCU_CONFIG_H
#define VCU_CONFIG_H

#include "vcu_types.h"

/* Scheduler base periods (ms) */
#define VCU_DT_10MS_S               (0.010f)
#define VCU_DT_10MS_U16             (10U) /* 10 ms scheduler period as integer milliseconds */

/* Safety-critical thresholds (immutable in production build) */
#define VCU_PEDAL_AD1_LOW_MV        (750.0f)
#define VCU_PEDAL_AD1_HIGH_MV       (3850.0f) /* Accelerator sensor 1 voltage at 100 % pedal, mV */
#define VCU_PEDAL_AD2_LOW_MV        (375.0f) /* Accelerator sensor 2 voltage at 0 % pedal, mV */
#define VCU_PEDAL_AD2_HIGH_MV       (1925.0f) /* Accelerator sensor 2 voltage at 100 % pedal, mV */
#define VCU_PEDAL_AD_MIN_VALID_MV   (200.0f) /* Minimum plausible accelerator sensor voltage, mV; below is out of range */
#define VCU_PEDAL_AD_MAX_VALID_MV   (4800.0f) /* Maximum plausible accelerator sensor voltage, mV; above is out of range */
#define VCU_PEDAL_PLAUS_DIFF_PCT    (10.0f) /* Maximum allowed difference between the two pedal sensors, % */
#define VCU_PEDAL_PLAUS_DEBOUNCE_MS (50U) /* Debounce time for pedal plausibility fault, ms */
#define VCU_PEDAL_DEADBAND_PCT      (1.5f) /* Accelerator pedal deadband, %; below this pedal is treated as released */

/* Brake Override Accelerator (BOA) - closes factory 0-20% blind spot */
#define VCU_BOA_PEDAL_TRIG_PCT      (2.0f)
#define VCU_BOA_PEDAL_RELEASE_PCT   (1.0f) /* Brake-override-accelerator release threshold, accelerator % */
#define VCU_BOA_DEBOUNCE_MS         (50U) /* Brake-override-accelerator debounce, ms */

/* Centralized CAN RX watchdog timeouts (ms) */
#define VCU_WDG_BMS_TIMEOUT_MS      (300U)
#define VCU_WDG_MCU_TIMEOUT_MS      (150U) /* MCU CAN receive timeout, ms */
#define VCU_WDG_EBS_TIMEOUT_MS      (200U) /* EBS CAN receive timeout, ms */
#define VCU_WDG_TCU_TIMEOUT_MS      (250U) /* TCU CAN receive timeout, ms */
#define VCU_MCU_HEARTBEAT_TIMEOUT_MS (50U)  /* Per-motor instant take-over threshold */

/* HV power-on & contactor protection
 * v2026.12.31.10 (Belgium 1-GDC-104 P0-1 fix):
 *  - VCU_HVIL_OPEN_DEBOUNCE_MS = 200 ms prevents boot-time zero-debounce HVIL latch
 *    before the first valid IPWM capture completes.
 *  - VCU_HV_PRECHARGE_TIMEOUT_MS raised from prior Gen 2 baseline 3000U -> 10000U
 *    to accommodate real-vehicle precharge + Grebo MCU FB2 startup latency. */
#define VCU_HVIL_OPEN_DEBOUNCE_MS   (200U)
#define VCU_HV_PRECHARGE_TIMEOUT_MS (10000U) /* Precharge timeout, ms; raised to 10000 for real precharge and Grebo startup */
#define VCU_HV_PRECHARGE_DELTA_V    (30.0f) /* Maximum bus-to-pack voltage difference for precharge complete, V */
#define VCU_HV_PRECHARGE_RATIO_MIN  (0.90f) /* Minimum bus/pack voltage ratio for precharge complete */
#define VCU_HV_WELD_DETECT_MS       (200U) /* Contactor weld detection window, ms */
#define VCU_HV_MIN_BUS_VOLT_V       (400.0f) /* Minimum HV bus voltage considered energised, V */

/* Torque, creep, regen & reverse speed limits (Volvo-benchmarked) */
#define VCU_REV_SPEED_TAPER_KMH     (6.0f)
#define VCU_REV_SPEED_CAP_KMH       (10.0f) /* Reverse speed cap, km/h */
#define VCU_CREEP_D_TARGET_KMH      (2.5f) /* Forward creep target speed, km/h */
#define VCU_CREEP_D_ZERO_KMH        (5.0f) /* Forward speed at which creep torque reaches zero, km/h */
#define VCU_CREEP_R_TARGET_KMH      (1.8f) /* Reverse creep target speed, km/h */
#define VCU_CREEP_R_ZERO_KMH        (4.0f) /* Reverse speed at which creep torque reaches zero, km/h */
#define VCU_CREEP_MAX_TRQ_NM        (90.0f)     /* Legacy open-loop ref (Gen 1 shaft Nm, not wheel Nm) */

/* Gen 2 closed-loop creep & anti-rollback parameters (pending bench/vehicle calibration).
 * Tire rolling radius 0.495 m verified from Gen 1 L138490.
 * Mass tiers align with Gen 1 CVW/ECAS thresholds: <=15 t empty, 25 t mid, 49 t GVW.
 * Absolute wheel torque cap 38,000 Nm holds 49 t on up to ~15% grade (~242 Nm/motor
 * shaft in 1st gear, 54% of 450 Nm nominal motor limit) and refuses unsafe overload. */
#define VCU_TIRE_ROLL_RADIUS_M          (0.495f)
#define VCU_VEH_MASS_DEFAULT_KG         (11000.0f) /* Default vehicle mass used when mass is unknown, kg */
#define VCU_VEH_MASS_MIN_KG             (9000.0f) /* Minimum accepted vehicle mass, kg */
#define VCU_VEH_MASS_MAX_KG             (55000.0f) /* Maximum accepted vehicle mass, kg */
#define VCU_VEH_MASS_LOW_TIER_KG        (15000.0f) /* Low mass tier boundary, kg (empty, <= 15 t) */
#define VCU_VEH_MASS_MID_TIER_KG        (25000.0f) /* Mid mass tier boundary, kg (25 t) */
#define VCU_VEH_MASS_FULL_GVW_KG        (49000.0f) /* Full gross vehicle weight tier, kg (49 t) */
#define VCU_CREEP_CAP_LOW_MASS_WHEEL_NM   (2500.0f) /* Creep torque cap at low mass tier, wheel Nm */
#define VCU_CREEP_CAP_MID_MASS_WHEEL_NM   (5500.0f) /* Creep torque cap at mid mass tier, wheel Nm */
#define VCU_CREEP_CAP_HIGH_MASS_WHEEL_NM  (10000.0f) /* Creep torque cap at high mass tier, wheel Nm */
/* v2026.12.31.2 (Wen Han 2026-12-31 13:39): never above Gen 1 V01.01.03L.
 * Creep / hill-hold absolute ceiling = Gen 1 Sport 100% pedal at 0 km/h (35,000 Nm wheel),
 * and the arbiter additionally clamps creep to the Gen 1 full-pedal envelope at the
 * current speed, so full throttle is never below the creep/hill-hold cap.
 * Rates restored to the pre-.1 (v2026.12.31.0) values, which are below the Gen 1
 * per-motor rate-limiter minimum (1 Nm shaft per 10 ms = 100 Nm/s shaft). */
/* v2026.12.31.3 (Wen Han standing rule: never more aggressive than Gen 1 by default):
 * Creep / hill-hold absolute ceiling = Gen 1 creep level, derived from Gen 1 V01.01.03L source
 * WH11_12_15_VDC_V1_1_03L_GLB_BW.c:
 *   Creep_MaxACrpTrq_Const_val = 90.0F (line 3641; B/D2/R variants also 90.0F, lines 3642-3646);
 *   the 460.0F clamp (lines 143085, 143118) is only a saturation and never binds at 90;
 *   the creep torque is then split per motor: Switch4_pzz = UkYk1_ke / 2 (line 143270) and
 *   Abs3_dt /= 2 (line 143323), so each 2-speed motor (MCU1, MCU4) gets 45 Nm shaft;
 *   1st-gear ratio C_FD_Gear1Ratio = 63.85 (line 3342).
 *   Wheel = 2 motors x 45 Nm x 63.85 = 5,746.5 Nm. (The fixed-ratio motors MCU2/MCU3 get
 *   ConstRatio_MaxCrpTrq_Const 80 / 2 = 40 Nm only in the 2nd-gear-start special path.)
 * Holding on steeper grades relies on brake hold / EPB / HSA, as in Gen 1. */
#define VCU_GEN1_CREEP_GEAR1_RATIO            (63.85f)
#define VCU_GEN1_CREEP_WHEEL_NM               (5746.5f) /* 2 x (90/2) x 63.85 */
#define VCU_CREEP_ABS_MAX_WHEEL_NM        (VCU_GEN1_CREEP_WHEEL_NM) /* Absolute creep/hill-hold ceiling, wheel Nm, equal to Gen 1 creep level */
#define VCU_CREEP_RISE_RATE_WHEEL_NM_S    (18000.0f) /* Hill-hold / rollback arrest total wheel rate */
#define VCU_OUT_SLEW_HILLHOLD_WHEEL_NM_S  (24000.0f)  /* Per-motor wheel slew during active rollback arrest / slope brake handover */
#define VCU_CREEP_ROLLBACK_TRIG_KMH       (-0.05f)   /* Opposite to selected gear */
#define VCU_CREEP_HOLD_FAIL_SPD_KMH       (-0.30f) /* Rollback speed, km/h opposite to selected gear, that counts toward hill-hold failure */
#define VCU_CREEP_HOLD_FAIL_MS            (500U) /* Time rollback must persist before hill-hold is declared failed, ms */
#define VCU_CREEP_BRK_HANDOVER_PCT        (25.0f)    /* Brake-release pre-load handover zone */
#define VCU_CREEP_GRADE_HANDOVER_PCT      (1.5f)     /* Min opposing grade % for brake handover */

/* Drive wheel torque ceilings (explicit _WHEEL_NM suffix; aligned with E700 4-motor e-axle
 * physics & Gen 1 V01.01.03L wheel-torque maps: 1st-gear 4-motor capability = 156.852 * 450
 * = 70,583 Nm wheel; 2nd-gear capability = 62.286 * 450 = 28,029 Nm wheel).
 * 1st-gear POWER 60,000 Nm = 382.5 Nm/motor shaft (85% of 450 Nm nominal) and >= 38,000 Nm
 * hill-hold ceiling (zero inversion). Smooth speed taper over 20..35 km/h matches 2nd gear. */
/* v2026.12.31.2: driver demand comes from the Gen 1 V01.01.03L pedal x speed maps
 * (wheel Nm), see vcu_torque_arb.c. These ceilings are only outer bounds:
 * POWER = Gen 1 Sport map peak 35,000 Nm; ECO = Gen 1 ECO map peak 32,000 Nm;
 * reverse = Gen 1 R map peak 36,000 Nm (absolute outer clamp of the output). */
#define VCU_MAX_WHEEL_TRQ_POWER_WHEEL_NM      (35000.0f)
#define VCU_MAX_WHEEL_TRQ_ECO_WHEEL_NM        (32000.0f) /* ECO drive wheel torque outer ceiling, wheel Nm (Gen 1 ECO map peak) */
#define VCU_MAX_WHEEL_TRQ_REVERSE_WHEEL_NM    (36000.0f) /* Reverse wheel torque outer ceiling, wheel Nm (Gen 1 R map peak) */
#define VCU_GEN1_CREEP_MAX_SHAFT_NM           (90.0f)  /* Gen 1 Creep_MaxACrpTrq_Const_val, per-motor shaft */
#define VCU_TRQ_RISE_RATE_WHEEL_NM_S          (24000.0f) /* v2026.12.31.11: ~1.3 s to 32,000 Nm wheel */
#define VCU_TRQ_FALL_RATE_WHEEL_NM_S          (32000.0f) /* v2026.12.31.11: ~1.0 s pedal-release drop */
#define VCU_TRQ_JERK_LIMIT_WHEEL_NM_S2        (120000.0f) /* v2026.12.31.11: ~0.2 s S-curve slope build to 24,000 Nm/s */
#define VCU_TRQ_JERK_LIMIT_HILLHOLD_WHEEL_NM_S2 (180000.0f) /* v2026.12.31.11: hill-hold fast-path jerk bound */

/* Electric regen smoothness & low-speed fade-out (Gen 1 Slid_New_Map_0205B peak = 18,600 Nm wheel;
 * in 2nd gear = 298.6 Nm/motor shaft, ~0.86 m/s^2 retardation at 49 t GVW / 80 km/h) */
#define VCU_REGEN_MAX_TRQ_WHEEL_NM            (18600.0f)
#define VCU_REGEN_FADE_START_KMH              (5.0f) /* Speed below which regen is linearly faded to zero, km/h */
#define VCU_REGEN_STEP_RATE_WHEEL_NM_S        (15000.0f) /* v2026.12.31.11: ~1.2 s to 18,600 Nm peak regen */
/* v2027.01.01.1 low-temperature regen cut: regen target goes to 0 when the minimum cell
 * temperature is below 5 degC (strictly below; 5 degC itself still allows regen).
 * Source: unsigned 华霆 technical requirements, section 2.3.2.4
 * ("温度低于 5℃时不允许能量回收"). Threshold pending Wen confirmation. */
#define VCU_REGEN_COLD_CUT_BELOW_C            (5.0f)
/* Gen 2 smoothness: fault derate factor rate limits (per second), pending calibration */
#define VCU_DERATE_DOWN_RATE_PER_S            (1.5f)
#define VCU_DERATE_UP_RATE_PER_S              (0.5f) /* Fault derate factor recovery rate, 1/s */
/* Gen 2 smoothness: final per-motor wheel torque slew limit outside shift / isolation (Nm/s) */
#define VCU_OUT_SLEW_WHEEL_NM_S               (18000.0f) /* v2026.12.31.11: per-motor wheel slew scaled to 32k/33k Nm map */
/* Per-motor wheel limit while a 2-gear shift or single-motor isolation ramp is active (Nm/s).
 * v2026.12.31.2: Gen 1 fastest torque-cut step is 22 Nm shaft / 10 ms = 2,200 Nm/s shaft,
 * = 140,468 wheel Nm/s on a 2-gear motor in 1st gear (x63.849). Use that as the ceiling. */
#define VCU_OUT_SLEW_SHIFT_WHEEL_NM_S         (140468.0f)

/* 4-motor Windrose e-axle gear ratios & per-motor shaft torque limit */
#define VCU_GEAR_RATIO_2SPD_LOW               (63.849f)
#define VCU_GEAR_RATIO_2SPD_HIGH              (16.566f) /* 2-speed axle ratio in high gear */
#define VCU_GEAR_RATIO_FIXED                  (14.577f) /* Fixed-ratio axle ratio (MCU2/MCU3) */
#define VCU_MOTOR_NOMINAL_MAX_SHAFT_NM        (450.0f) /* Nominal maximum motor shaft torque, Nm */

/* Backwards-compatible aliases (all internal code prefers explicit _WHEEL_NM / _SHAFT_NM) */
#define VCU_CREEP_CAP_LOW_MASS_NM             VCU_CREEP_CAP_LOW_MASS_WHEEL_NM
#define VCU_CREEP_CAP_MID_MASS_NM             VCU_CREEP_CAP_MID_MASS_WHEEL_NM /* Alias of VCU_CREEP_CAP_MID_MASS_WHEEL_NM (wheel Nm) */
#define VCU_CREEP_CAP_HIGH_MASS_NM            VCU_CREEP_CAP_HIGH_MASS_WHEEL_NM /* Alias of VCU_CREEP_CAP_HIGH_MASS_WHEEL_NM (wheel Nm) */
#define VCU_CREEP_ABS_MAX_TRQ_NM              VCU_CREEP_ABS_MAX_WHEEL_NM /* Alias of VCU_CREEP_ABS_MAX_WHEEL_NM (wheel Nm) */
#define VCU_CREEP_RISE_RATE_NM_S              VCU_CREEP_RISE_RATE_WHEEL_NM_S /* Alias of VCU_CREEP_RISE_RATE_WHEEL_NM_S (wheel Nm/s) */
#define VCU_OUT_SLEW_HILLHOLD_NM_S            VCU_OUT_SLEW_HILLHOLD_WHEEL_NM_S /* Alias of VCU_OUT_SLEW_HILLHOLD_WHEEL_NM_S (wheel Nm/s) */
#define VCU_MAX_WHEEL_TRQ_POWER_NM            VCU_MAX_WHEEL_TRQ_POWER_WHEEL_NM /* Alias of VCU_MAX_WHEEL_TRQ_POWER_WHEEL_NM (wheel Nm) */
#define VCU_MAX_WHEEL_TRQ_ECO_NM              VCU_MAX_WHEEL_TRQ_ECO_WHEEL_NM /* Alias of VCU_MAX_WHEEL_TRQ_ECO_WHEEL_NM (wheel Nm) */
#define VCU_TRQ_RISE_RATE_NM_PER_S            VCU_TRQ_RISE_RATE_WHEEL_NM_S /* Alias of VCU_TRQ_RISE_RATE_WHEEL_NM_S (wheel Nm/s) */
#define VCU_TRQ_FALL_RATE_NM_PER_S            VCU_TRQ_FALL_RATE_WHEEL_NM_S /* Alias of VCU_TRQ_FALL_RATE_WHEEL_NM_S (wheel Nm/s) */
#define VCU_TRQ_JERK_LIMIT_NM_S2              VCU_TRQ_JERK_LIMIT_WHEEL_NM_S2 /* Alias of VCU_TRQ_JERK_LIMIT_WHEEL_NM_S2 (wheel Nm/s^2) */
#define VCU_REGEN_MAX_TRQ_NM                  VCU_REGEN_MAX_TRQ_WHEEL_NM /* Alias of VCU_REGEN_MAX_TRQ_WHEEL_NM (wheel Nm) */
#define VCU_REGEN_STEP_RATE_NM_S              VCU_REGEN_STEP_RATE_WHEEL_NM_S /* Alias of VCU_REGEN_STEP_RATE_WHEEL_NM_S (wheel Nm/s) */
#define VCU_OUT_SLEW_NM_S                     VCU_OUT_SLEW_WHEEL_NM_S /* Alias of VCU_OUT_SLEW_WHEEL_NM_S (wheel Nm/s) */
#define VCU_OUT_SLEW_SHIFT_NM_S               VCU_OUT_SLEW_SHIFT_WHEEL_NM_S /* Alias of VCU_OUT_SLEW_SHIFT_WHEEL_NM_S (wheel Nm/s) */
#define VCU_MOTOR_NOMINAL_MAX_NM              VCU_MOTOR_NOMINAL_MAX_SHAFT_NM /* Alias of VCU_MOTOR_NOMINAL_MAX_SHAFT_NM (shaft Nm) */

/* Dual-circuit air brake minimum safe pressure (kPa) */
#define VCU_AIR_BRAKE_MIN_KPA       (550.0f)

typedef struct {
    vcu_mcu_variant_t variant;
    const char       *name;
    float             overtemp_derate_start_c;
    float             overtemp_cutoff_c;
    uint8_t           pump_pwm_min_pct;
    uint8_t           pump_pwm_max_pct;
    float             pump_full_temp_c;
} vcu_mcu_profile_t;

/*
 * Thermal cutoffs 78 C / 95 C are factory-sourced from C_FD_VehCfg_MCUType_enum
 * (WH11_12_15_VDC_V1_1_03L_GLB_BW.c L123214-L123218). Derate-start ramps are
 * Gen 2 design around those cutoffs (not a separate factory constant).
 */
static inline vcu_mcu_profile_t vcu_get_mcu_profile(vcu_mcu_variant_t variant)
{
    vcu_mcu_profile_t p;
    /* One worldwide image: Grebo and Esprin selected per motor by F010[15..18].
     * Generic and illegal brands stay on the UNKNOWN envelope. */
    if (variant == VCU_MCU_ESPRIN_LEGACY_HD) {
        p.variant                 = VCU_MCU_ESPRIN_LEGACY_HD;
        p.name                    = "Esprin_legacyHD";
        p.overtemp_derate_start_c = 70.0f;
        p.overtemp_cutoff_c       = 78.0f;
        p.pump_pwm_min_pct        = 60U;
        p.pump_pwm_max_pct        = 90U;
        p.pump_full_temp_c        = 40.0f;
    } else if (variant == VCU_MCU_GREBO_GLB) {
        p.variant                 = VCU_MCU_GREBO_GLB;
        p.name                    = "Grebo_GLB";
        p.overtemp_derate_start_c = 85.0f;
        p.overtemp_cutoff_c       = 95.0f; /* factory MCUType!=0 */
        p.pump_pwm_min_pct        = 20U;
        p.pump_pwm_max_pct        = 100U;
        p.pump_full_temp_c        = 75.0f;
    } else {
        /* UNKNOWN: fail-safe zero envelope — never silently map to Grebo */
        p.variant                 = VCU_MCU_UNKNOWN;
        p.name                    = "UNKNOWN";
        p.overtemp_derate_start_c = 0.0f;
        p.overtemp_cutoff_c       = 0.0f;
        p.pump_pwm_min_pct        = 0U;
        p.pump_pwm_max_pct        = 0U;
        p.pump_full_temp_c        = 0.0f;
    }
    return p;
}

#endif /* VCU_CONFIG_H */
