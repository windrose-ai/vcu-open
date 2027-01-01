/**
 * @file    vcu_cal_a2l.h
 * @brief   TC297B Calibration & Measurement Section Macros (Production Safe)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Zero production bypass hooks (*_val_open and *_SwtM fault masks are forbidden).
 */
#ifndef VCU_CAL_A2L_H
#define VCU_CAL_A2L_H

#include "vcu_types.h"

#if defined(__TRICORE__)
#define VCU_CAL_CONST   const volatile __attribute__((section(".rodata.vcu_cal"))) /* Calibration constant qualifier; on TriCore placed in .rodata.vcu_cal for A2L */
#define VCU_MEAS_VAR    volatile __attribute__((section(".bss.vcu_meas"))) /* Measurement variable qualifier; on TriCore placed in .bss.vcu_meas for A2L */
#else
#define VCU_CAL_CONST   const volatile /* Calibration constant qualifier; on TriCore placed in .rodata.vcu_cal for A2L */
#define VCU_MEAS_VAR    volatile /* Measurement variable qualifier; on TriCore placed in .bss.vcu_meas for A2L */
#endif

#endif /* VCU_CAL_A2L_H */
