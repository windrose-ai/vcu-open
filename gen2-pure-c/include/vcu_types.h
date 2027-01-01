/**
 * @file    vcu_types.h
 * @brief   Windrose VCU Gen 2 Core Types & Safe Math Helpers
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Strict C99, MISRA-C:2012-friendly, zero Simulink headers, zero dynamic memory.
 */
#ifndef VCU_TYPES_H
#define VCU_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define VCU_PRODUCTION_BUILD (1U) /* Production build flag: signal-injection bypasses are excluded */

typedef enum {
    VCU_GEAR_N = 0U,
    VCU_GEAR_D = 1U,
    VCU_GEAR_R = 2U
} vcu_gear_t;

typedef enum {
    VCU_MODE_ECO   = 0U,  /* Default startup mode */
    VCU_MODE_POWER = 1U
} vcu_drive_mode_t;

typedef enum {
    VCU_MCU_GREBO_GLB        = 0U, /* 格雷博 (Grebo GLB) */
    VCU_MCU_ESPRIN_LEGACY_HD = 1U, /* 伊斯普林 (Esprin, formerly HD; NOT 汉德) */
    VCU_MCU_GENERIC          = 2U, /* 可扩展通用 MCU 适配表 */
    VCU_MCU_UNKNOWN          = 3U  /* 未配置/非法：禁止默认为格雷博，扭矩隔离 */
} vcu_mcu_variant_t;

/* Explicit per-motor brand aliases */
typedef vcu_mcu_variant_t vcu_mcu_brand_t;
#define VCU_MCU_BRAND_GREBO_GLB        (VCU_MCU_GREBO_GLB) /* Brand alias: Grebo GLB (格雷博) */
#define VCU_MCU_BRAND_ESPRIN_LEGACY_HD (VCU_MCU_ESPRIN_LEGACY_HD) /* Brand alias: Esprin (伊斯普林, formerly labeled HD, not 汉德) */
#define VCU_MCU_BRAND_GENERIC          (VCU_MCU_GENERIC) /* Brand alias: generic MCU */
#define VCU_MCU_BRAND_UNKNOWN          (VCU_MCU_UNKNOWN) /* Brand alias: unknown MCU, torque isolated */

/**
 * 5-level deterministic vehicle fault severity hierarchy (L0 = normal .. L5 = emergency HV off).
 */
typedef enum {
    VCU_FAULT_L0_NONE         = 0U, /* Normal operation, 100% torque */
    VCU_FAULT_L1_WARN         = 1U, /* Warning lamp only, 100% torque */
    VCU_FAULT_L2_DERATE_70    = 2U, /* Mild derate: 70% torque */
    VCU_FAULT_L3_DERATE_40    = 3U, /* Limp-home derate: 40% torque */
    VCU_FAULT_L4_TORQUE_ZERO  = 4U, /* Immediate 0 Nm drive torque, HV kept for steering/brakes */
    VCU_FAULT_L5_EMERG_HV_OFF = 5U  /* Immediate 0 Nm + Emergency HV contactor open */
} vcu_fault_level_t;

/* Safe inline float helpers (no NaN/Inf propagation, no divide-by-zero) */
static inline bool vcu_is_finite_f32(float x)
{
    /* IEEE-754 finite check without math.h dependency: NaN fails x == x, Inf fails (x - x) == 0 */
    return (x == x) && ((x - x) == 0.0f);
}

/**
 * @brief Return the absolute value of a float.
 * @param x  Input.
 * @return |x|.
 */
static inline float vcu_abs_f32(float x)
{
    return (x < 0.0f) ? (-x) : x;
}

/**
 * @brief Return the smaller of two floats.
 * @param a  First value.
 * @param b  Second value.
 * @return min(a, b).
 */
static inline float vcu_min_f32(float a, float b)
{
    return (a < b) ? a : b;
}

/**
 * @brief Return the larger of two floats.
 * @param a  First value.
 * @param b  Second value.
 * @return max(a, b).
 */
static inline float vcu_max_f32(float a, float b)
{
    return (a > b) ? a : b;
}

/**
 * @brief Clamp a float to [lo, hi]; non-finite input returns lo (safe fallback).
 * @param x  Input.
 * @param lo  Lower bound.
 * @param hi  Upper bound.
 * @return Clamped value.
 */
static inline float vcu_clamp_f32(float x, float lo, float hi)
{
    if (!vcu_is_finite_f32(x)) {
        return lo;
    }
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

/**
 * @brief Divide two floats; returns fallback if either is non-finite or |den| < 1e-6.
 * @param num  Numerator.
 * @param den  Denominator.
 * @param fallback  Value returned on invalid division.
 * @return num / den or fallback.
 */
static inline float vcu_safe_div_f32(float num, float den, float fallback)
{
    if (!vcu_is_finite_f32(num) || !vcu_is_finite_f32(den)) {
        return fallback;
    }
    if (vcu_abs_f32(den) < 1.0e-6f) {
        return fallback;
    }
    return num / den;
}

#endif /* VCU_TYPES_H */
