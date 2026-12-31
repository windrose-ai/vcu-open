/**
 * @file    vdc_hal_io.h
 * @brief   TC297B BSW Hardware I/O Abstraction (EV22297B01: 24 ADC, 16 DI, 8 HLSO, 8 OPWM, 4 IPWM, 4 PWR)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Exact channel indices mapped 1:1 from factory WH11_12_15_VDC_V1_1_03L_GLB_BW.c and EV22297B01.h.
 * Zero invented mappings.
 */
#ifndef VDC_HAL_IO_H
#define VDC_HAL_IO_H

#include "vdc_types.h"

/* 24 real factory ADC channels (raw 12-bit 0..4095 from F_Abstr_ADC_GetValue) */
typedef enum {
    VDC_ADC_AI_KEYON = 0U,      /* ABS_ADC_AI_KEYON : Key_AD (KL15 * 0.00896 V) */
    VDC_ADC_ACC_PEDAL1,         /* ABS_ADC_1        : SInVC_Acc_Pedal1 */
    VDC_ADC_TEMP_PRESS1,        /* ABS_ADC_2        : SInVC_Temp_Press1 */
    VDC_ADC_ACC_PEDAL2,         /* ABS_ADC_3        : SInVC_Acc_Pedal2 */
    VDC_ADC_TEMP_PRESS2,        /* ABS_ADC_4        : SInVC_Temp_Press2 */
    VDC_ADC_PRESS_SNSR1,        /* ABS_ADC_5        : SInVC_Press_Snsr1 */
    VDC_ADC_PRESS_SNSR2,        /* ABS_ADC_6        : SInVC_Press_Snsr2 */
    VDC_ADC_PRESS_TEMP1,        /* ABS_ADC_9        : SInVC_Press_Temp1 */
    VDC_ADC_PRESS_TEMP2,        /* ABS_ADC_10       : SInVC_Press_Temp2 */
    VDC_ADC_CHG2_CC2,           /* ABS_ADC_11       : SInVC_Chg2_CC2 (Right / Port B) */
    VDC_ADC_CHG1_CC2,           /* ABS_ADC_12       : SInVC_Chg1_CC2 (Left  / Port A) */
    VDC_ADC_CHR_T1,             /* ABS_ADC_13       : SInVC_chr_T1 */
    VDC_ADC_CHR_T2,             /* ABS_ADC_14       : SInVC_chr_T2 */
    VDC_ADC_EMERG_BRK_PRESS,    /* ABS_ADC_15       : SInVC_EmergencyBrkPress */
    VDC_ADC_CHR_T4,             /* ABS_ADC_16       : SInVC_chr_T4 */
    VDC_ADC_TEMP_SNSR1,         /* ABS_ADC_17       : SInVC_Temp_Snsr1 */
    VDC_ADC_TEMP_SNSR2,         /* ABS_ADC_18       : SInVC_Temp_Snsr2 */
    VDC_ADC_COM_EXH_T1,         /* ABS_ADC_19       : SInVC_Com_ExhTSnsr1 */
    VDC_ADC_AIR_PRESS2,         /* ABS_ADC_20       : SInVC_Air_press2 (Rear circuit) */
    VDC_ADC_AIR_PRESS1,         /* ABS_ADC_21       : SInVC_Air_press1 (Front circuit) */
    VDC_ADC_COM_EXH_T2,         /* ABS_ADC_22       : SInVC_Com_ExhTSnsr2 */
    VDC_ADC_CHR_T3,             /* ABS_ADC_23       : SInVC_chr_T3 */
    VDC_ADC_FUEL_OUT_TEMP,      /* ABS_ADC_24       : H_Fuel_ReactorAssyOutTemp */
    VDC_ADC_K30,                /* ABS_ADC_28       : K30_AD (24V battery * 0.00896 V) */
    VDC_HAL_ADC_CHANNELS
} vdc_adc_ch_t;

/* 16 real factory DI channels (F_Abstr_DI_GetValue) */
typedef enum {
    VDC_DI_WAKE1 = 0U,          /* ABS_DI_WAKE1 : Ignition / general wake */
    VDC_DI_WAKE2,               /* ABS_DI_WAKE2 : Charge wake 1 (Port A) */
    VDC_DI_WAKE3,               /* ABS_DI_WAKE3 : Charge wake 2 (Port B) */
    VDC_DI_01,                  /* ABS_DI01 */
    VDC_DI_BRK_SW1,             /* ABS_DI02     : SInVC_Brk_Switch1 */
    VDC_DI_03,                  /* ABS_DI03 */
    VDC_DI_04,                  /* ABS_DI04 */
    VDC_DI_07,                  /* ABS_DI07 */
    VDC_DI_08,                  /* ABS_DI08 */
    VDC_DI_09,                  /* ABS_DI09 */
    VDC_DI_13,                  /* ABS_DI13 */
    VDC_DI_14,                  /* ABS_DI14 */
    VDC_DI_BRK_SW2,             /* ABS_DI15     : SInVC_Brk_Switch2 */
    VDC_DI_16,                  /* ABS_DI16 */
    VDC_DI_19,                  /* ABS_DI19 */
    VDC_DI_20,                  /* ABS_DI20 */
    VDC_HAL_DI_CHANNELS
} vdc_di_ch_t;

/* 4 real factory IPWM channels (F_Abstr_IPWM_GetWF) */
typedef enum {
    VDC_IPWM_3WV_FAULT_R = 0U,  /* ABS_SPEED1 : SInVC_Bms_Threewvle_Fault_R */
    VDC_IPWM_3WV_FAULT_L,       /* ABS_SPEED2 : SInVC_Bms_Threewvle_Fault_L */
    VDC_IPWM_HVIL_IN,           /* ABS_SPEED3 : SInVC_HVIL_IN (HVIL PWM return) */
    VDC_IPWM_RESERVE4,          /* ABS_SPEED4 : SInVC_Reserve4 */
    VDC_HAL_IPWM_CHANNELS
} vdc_ipwm_ch_t;

/* 8 real factory HLSO channels (F_Abstr_HLSO_SwitchSet) */
typedef enum {
    VDC_HLSO_LSO01 = 0U,        /* LSO01 : Auxiliary / relay output */
    VDC_HLSO_LSO02_PUMP,        /* LSO02 : pump_Ctrl_out */
    VDC_HLSO_LSO11_BAT_FAN_RLY, /* LSO11 : SOutVC_BatCoolFanRelayEna */
    VDC_HLSO_HSO03_WAKE46,      /* HSO03 : SOutVC_Wake46 */
    VDC_HLSO_HSO07_DRY_REG,     /* HSO07 : DryRegEv */
    VDC_HLSO_HSO08_DRY_EXH,     /* HSO08 : SOutVC_DryExhEv */
    VDC_HLSO_HSO09_WAKE47,      /* HSO09 : SOutVC_Wake47 */
    VDC_HLSO_HSO10_WAKE19,      /* HSO10 : SOutVC_Wake19 */
    VDC_HAL_HLSO_CHANNELS
} vdc_hlso_ch_t;

/* 8 real factory OPWM channels (F_Abstr_OPWM_Set, duty in 0..10000 = 0..100.00% or 0..1000 x0.1%) */
typedef enum {
    VDC_OPWM_HSO01_DRV_PUMP = 0U, /* OPWM_HSO01 : Drive_Pump_Ctrl_out_F */
    VDC_OPWM_HSO02_EV_FAN,        /* OPWM_HSO02 : SOutVC_EvFan_UDS_Ob */
    VDC_OPWM_HSO05_OIL_PUMP3,     /* OPWM_HSO05 : Oil_Pump_Enable */
    VDC_OPWM_HSO06_AUX,           /* OPWM_HSO06 : Aux/FCU PWM */
    VDC_OPWM_LSO01_OIL_PUMP1,     /* OPWM_LSO01 : Oil_Pump_Enable */
    VDC_OPWM_LSO02_OIL_PUMP2,     /* OPWM_LSO02 : Oil_Pump_Enable */
    VDC_OPWM_LSO03_HVIL_OUT,      /* OPWM_LSO03 : HVILFreq_obser / HVILDuty_obser */
    VDC_OPWM_LSO04_BMS_3WV,       /* OPWM_LSO04 : BMS three-way valve PWM */
    VDC_HAL_OPWM_CHANNELS
} vdc_opwm_ch_t;

/* 4 real factory 5V sensor power channels (F_Abstr_Power_Turn) */
typedef enum {
    VDC_PWR_5V3 = 0U,           /* ABS_Power_PWR5V3 */
    VDC_PWR_5V4,                /* ABS_Power_PWR5V4 */
    VDC_PWR_5V5,                /* ABS_Power_PWR5V5 */
    VDC_PWR_5V6,                /* ABS_Power_PWR5V6 */
    VDC_HAL_PWR_CHANNELS
} vdc_pwr_ch_t;

/* Factory verified ADC scaling constants */
#define VDC_HAL_AD2VOLT_KEY_K30  (0.00896f)  /* ioPedaccPot1_facAd2Volt_val */
#define VDC_HAL_ADC_MAX_COUNTS   (4095.0f)
#define VDC_HAL_ADC_VREF_MV      (5000.0f)
#define VDC_HAL_KEYON_THRESH_V   (9.0f)      /* KL15 > 9V = Key ON (24V truck) */
#define VDC_HAL_HVIL_FREQ_HZ     (100U)
#define VDC_HAL_HVIL_DUTY_X10    (500U)      /* 50.0% duty */

typedef struct {
    uint16_t adc_raw[VDC_HAL_ADC_CHANNELS];       /* Raw 12-bit ADC counts (0..4095) */
    bool     di_state[VDC_HAL_DI_CHANNELS];
    uint32_t ipwm_period[VDC_HAL_IPWM_CHANNELS];  /* BSW period / freq */
    uint32_t ipwm_duty_x10[VDC_HAL_IPWM_CHANNELS];/* 0..1000 = 0.0%..100.0% */
} vdc_hal_in_t;

typedef struct {
    bool     hlso_cmd[VDC_HAL_HLSO_CHANNELS];
    uint16_t opwm_freq_hz[VDC_HAL_OPWM_CHANNELS];
    uint16_t opwm_duty_x10[VDC_HAL_OPWM_CHANNELS]; /* 0..1000 = 0.0%..100.0% */
    bool     power_turn_cmd[VDC_HAL_PWR_CHANNELS];
} vdc_hal_out_t;

void vdc_hal_io_init(void);
void vdc_hal_io_read_all(vdc_hal_in_t *in);
void vdc_hal_io_write_all(const vdc_hal_out_t *out);

/* Factory-sourced physical unit conversion helpers */
float vdc_hal_adc_to_key_volts(uint16_t raw_counts);
float vdc_hal_adc_to_5v_mv(uint16_t raw_counts);
float vdc_hal_adc_to_air_kpa(uint16_t raw_counts);
/* BSW-to-App PWM unit contract (TC297B EcoCoder BSW):
 *   BSW F_Abstr_OPWM_Set() and F_Abstr_IPWM_GetWF() BOTH use 0.01% per count (0..10000 = 0.00%..100.00%).
 *   Application layer uses 0.1% per count (0..1000 = 0.0%..100.0%, e.g. 50.0% = 500).
 *   Always convert via these helpers so OPWM and IPWM stay symmetric (fixes P0-3 10x HVIL bug). */
#define VDC_HAL_BSW_PWM_FULL_SCALE  (10000UL)
#define VDC_HAL_APP_PWM_FULL_SCALE  (1000UL)
#define VDC_HAL_BSW_TO_APP_PWM_DIV  (10UL)

uint32_t vdc_hal_bsw_pwm_to_duty_x10(uint32_t bsw_duty_x100);
uint32_t vdc_hal_duty_x10_to_bsw_pwm(uint16_t duty_x10);
bool  vdc_hal_ipwm_hvil_closed(uint32_t period, uint32_t duty_x10);

/* Host simulation / HIL accessors (compiled on host; safe no-op/shadow on target) */
void vdc_hal_sim_set_adc_raw(vdc_adc_ch_t ch, uint16_t raw_counts);
void vdc_hal_sim_set_adc_mv(vdc_adc_ch_t ch, float mv);
void vdc_hal_sim_set_di(vdc_di_ch_t ch, bool state);
void vdc_hal_sim_set_ipwm(vdc_ipwm_ch_t ch, uint32_t period, uint32_t duty_x10);
void vdc_hal_sim_get_out(vdc_hal_out_t *out);

#endif /* VDC_HAL_IO_H */
