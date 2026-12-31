/**
 * @file    vdc_cal_a2l.h
 * @brief   TC297B Calibration & Measurement Section Macros (Production Safe)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Zero production bypass hooks (*_val_open and *_SwtM fault masks are forbidden).
 */
#ifndef VDC_CAL_A2L_H
#define VDC_CAL_A2L_H

#include "vdc_types.h"

#if defined(__TRICORE__)
#define VDC_CAL_CONST   const volatile __attribute__((section(".rodata.vdc_cal")))
#define VDC_MEAS_VAR    volatile __attribute__((section(".bss.vdc_meas")))
#else
#define VDC_CAL_CONST   const volatile
#define VDC_MEAS_VAR    volatile
#endif

#endif /* VDC_CAL_A2L_H */
