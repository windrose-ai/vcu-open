/**
 * @file    vcu_hal_io.h
 * @brief   TC297B BSW Hardware I/O Abstraction (EV22297B01: 24 ADC, 16 DI, 8 HLSO, 8 OPWM, 4 IPWM, 4 PWR)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Exact channel indices mapped 1:1 from factory WH11_12_15_VDC_V1_1_03L_GLB_BW.c and EV22297B01.h.
 * Zero invented mappings.
 */
#ifndef VCU_HAL_IO_H
#define VCU_HAL_IO_H

#include "vcu_types.h"

/* 24 real factory ADC channels (raw 12-bit 0..4095 from F_Abstr_ADC_GetValue) */
typedef enum {
    VCU_ADC_AI_KEYON = 0U,      /* ABS_ADC_AI_KEYON : Key_AD (KL15 * 0.00896 V) */
    VCU_ADC_ACC_PEDAL1,         /* ABS_ADC_1        : SInVC_Acc_Pedal1 */
    VCU_ADC_TEMP_PRESS1,        /* ABS_ADC_2        : SInVC_Temp_Press1 */
    VCU_ADC_ACC_PEDAL2,         /* ABS_ADC_3        : SInVC_Acc_Pedal2 */
    VCU_ADC_TEMP_PRESS2,        /* ABS_ADC_4        : SInVC_Temp_Press2 */
    VCU_ADC_PRESS_SNSR1,        /* ABS_ADC_5        : SInVC_Press_Snsr1 */
    VCU_ADC_PRESS_SNSR2,        /* ABS_ADC_6        : SInVC_Press_Snsr2 */
    VCU_ADC_PRESS_TEMP1,        /* ABS_ADC_9        : SInVC_Press_Temp1 */
    VCU_ADC_PRESS_TEMP2,        /* ABS_ADC_10       : SInVC_Press_Temp2 */
    VCU_ADC_CHG2_CC2,           /* ABS_ADC_11       : SInVC_Chg2_CC2 (Right / Port B) */
    VCU_ADC_CHG1_CC2,           /* ABS_ADC_12       : SInVC_Chg1_CC2 (Left  / Port A) */
    VCU_ADC_CHR_T1,             /* ABS_ADC_13       : SInVC_chr_T1 */
    VCU_ADC_CHR_T2,             /* ABS_ADC_14       : SInVC_chr_T2 */
    VCU_ADC_EMERG_BRK_PRESS,    /* ABS_ADC_15       : SInVC_EmergencyBrkPress */
    VCU_ADC_CHR_T4,             /* ABS_ADC_16       : SInVC_chr_T4 */
    VCU_ADC_TEMP_SNSR1,         /* ABS_ADC_17       : SInVC_Temp_Snsr1 */
    VCU_ADC_TEMP_SNSR2,         /* ABS_ADC_18       : SInVC_Temp_Snsr2 */
    VCU_ADC_COM_EXH_T1,         /* ABS_ADC_19       : SInVC_Com_ExhTSnsr1 */
    VCU_ADC_AIR_PRESS2,         /* ABS_ADC_20       : SInVC_Air_press2 (Rear circuit) */
    VCU_ADC_AIR_PRESS1,         /* ABS_ADC_21       : SInVC_Air_press1 (Front circuit) */
    VCU_ADC_COM_EXH_T2,         /* ABS_ADC_22       : SInVC_Com_ExhTSnsr2 */
    VCU_ADC_CHR_T3,             /* ABS_ADC_23       : SInVC_chr_T3 */
    VCU_ADC_FUEL_OUT_TEMP,      /* ABS_ADC_24       : H_Fuel_ReactorAssyOutTemp */
    VCU_ADC_K30,                /* ABS_ADC_28       : K30_AD (24V battery * 0.00896 V) */
    VCU_HAL_ADC_CHANNELS
} vcu_adc_ch_t;

/* 16 real factory DI channels (F_Abstr_DI_GetValue) */
typedef enum {
    VCU_DI_WAKE1 = 0U,          /* ABS_DI_WAKE1 : Ignition / general wake */
    VCU_DI_WAKE2,               /* ABS_DI_WAKE2 : Charge wake 1 (Port A) */
    VCU_DI_WAKE3,               /* ABS_DI_WAKE3 : Charge wake 2 (Port B) */
    VCU_DI_01,                  /* ABS_DI01 */
    VCU_DI_BRK_SW1,             /* ABS_DI02     : SInVC_Brk_Switch1 */
    VCU_DI_03,                  /* ABS_DI03 */
    VCU_DI_04,                  /* ABS_DI04 */
    VCU_DI_07,                  /* ABS_DI07 */
    VCU_DI_08,                  /* ABS_DI08 */
    VCU_DI_09,                  /* ABS_DI09 */
    VCU_DI_13,                  /* ABS_DI13 */
    VCU_DI_14,                  /* ABS_DI14 */
    VCU_DI_BRK_SW2,             /* ABS_DI15     : SInVC_Brk_Switch2 */
    VCU_DI_16,                  /* ABS_DI16 */
    VCU_DI_19,                  /* ABS_DI19 */
    VCU_DI_20,                  /* ABS_DI20 */
    VCU_HAL_DI_CHANNELS
} vcu_di_ch_t;

/* 4 real factory IPWM channels (F_Abstr_IPWM_GetWF) */
typedef enum {
    VCU_IPWM_3WV_FAULT_R = 0U,  /* ABS_SPEED1 : SInVC_Bms_Threewvle_Fault_R */
    VCU_IPWM_3WV_FAULT_L,       /* ABS_SPEED2 : SInVC_Bms_Threewvle_Fault_L */
    VCU_IPWM_HVIL_IN,           /* ABS_SPEED3 : SInVC_HVIL_IN (HVIL PWM return) */
    VCU_IPWM_RESERVE4,          /* ABS_SPEED4 : SInVC_Reserve4 */
    VCU_HAL_IPWM_CHANNELS
} vcu_ipwm_ch_t;

/* 8 real factory HLSO channels (F_Abstr_HLSO_SwitchSet) */
typedef enum {
    VCU_HLSO_LSO01 = 0U,        /* LSO01 : Auxiliary / relay output */
    VCU_HLSO_LSO02_PUMP,        /* LSO02 : pump_Ctrl_out */
    VCU_HLSO_LSO11_BAT_FAN_RLY, /* LSO11 : SOutVC_BatCoolFanRelayEna */
    VCU_HLSO_HSO03_WAKE46,      /* HSO03 : SOutVC_Wake46 */
    VCU_HLSO_HSO07_DRY_REG,     /* HSO07 : DryRegEv */
    VCU_HLSO_HSO08_DRY_EXH,     /* HSO08 : SOutVC_DryExhEv */
    VCU_HLSO_HSO09_WAKE47,      /* HSO09 : SOutVC_Wake47 */
    VCU_HLSO_HSO10_WAKE19,      /* HSO10 : SOutVC_Wake19 */
    VCU_HAL_HLSO_CHANNELS
} vcu_hlso_ch_t;

/* 8 real factory OPWM channels (F_Abstr_OPWM_Set, duty in 0..10000 = 0..100.00% or 0..1000 x0.1%) */
typedef enum {
    VCU_OPWM_HSO01_DRV_PUMP = 0U, /* OPWM_HSO01 : Drive_Pump_Ctrl_out_F */
    VCU_OPWM_HSO02_EV_FAN,        /* OPWM_HSO02 : SOutVC_EvFan_UDS_Ob */
    VCU_OPWM_HSO05_OIL_PUMP3,     /* OPWM_HSO05 : Oil_Pump_Enable */
    VCU_OPWM_HSO06_AUX,           /* OPWM_HSO06 : Aux/FCU PWM */
    VCU_OPWM_LSO01_OIL_PUMP1,     /* OPWM_LSO01 : Oil_Pump_Enable */
    VCU_OPWM_LSO02_OIL_PUMP2,     /* OPWM_LSO02 : Oil_Pump_Enable */
    VCU_OPWM_LSO03_HVIL_OUT,      /* OPWM_LSO03 : HVILFreq_obser / HVILDuty_obser */
    VCU_OPWM_LSO04_BMS_3WV,       /* OPWM_LSO04 : BMS three-way valve PWM */
    VCU_HAL_OPWM_CHANNELS
} vcu_opwm_ch_t;

/* 4 real factory 5V sensor power channels (F_Abstr_Power_Turn) */
typedef enum {
    VCU_PWR_5V3 = 0U,           /* ABS_Power_PWR5V3 */
    VCU_PWR_5V4,                /* ABS_Power_PWR5V4 */
    VCU_PWR_5V5,                /* ABS_Power_PWR5V5 */
    VCU_PWR_5V6,                /* ABS_Power_PWR5V6 */
    VCU_HAL_PWR_CHANNELS
} vcu_pwr_ch_t;

/* Factory verified ADC scaling constants */
#define VCU_HAL_AD2VOLT_KEY_K30  (0.00896f)  /* ioPedaccPot1_facAd2Volt_val */
#define VCU_HAL_ADC_MAX_COUNTS   (4095.0f) /* Full-scale 12-bit ADC count */
#define VCU_HAL_ADC_VREF_MV      (5000.0f) /* ADC reference voltage, mV */
#define VCU_HAL_KEYON_THRESH_V   (9.0f)      /* KL15 > 9V = Key ON (24V truck) */
#define VCU_HAL_HVIL_FREQ_HZ     (100U) /* HVIL output PWM frequency, Hz */
#define VCU_HAL_HVIL_DUTY_X10    (500U)      /* 50.0% duty */

typedef struct {
    uint16_t adc_raw[VCU_HAL_ADC_CHANNELS];       /* Raw 12-bit ADC counts (0..4095) */
    bool     di_state[VCU_HAL_DI_CHANNELS];
    uint32_t ipwm_period[VCU_HAL_IPWM_CHANNELS];  /* BSW period / freq */
    uint32_t ipwm_duty_x10[VCU_HAL_IPWM_CHANNELS];/* 0..1000 = 0.0%..100.0% */
} vcu_hal_in_t;

typedef struct {
    bool     hlso_cmd[VCU_HAL_HLSO_CHANNELS];
    uint16_t opwm_freq_hz[VCU_HAL_OPWM_CHANNELS];
    uint16_t opwm_duty_x10[VCU_HAL_OPWM_CHANNELS]; /* 0..1000 = 0.0%..100.0% */
    bool     power_turn_cmd[VCU_HAL_PWR_CHANNELS];
} vcu_hal_out_t;

/**
 * @brief Initialise the HAL: clear input/output shadows; on the TC297B target initialise HLSO (including
 *        wake high-side drivers HSO03/HSO09/HSO10 for MCU, TCU, DC/DC, PDU, BDU, CMU), 24 ADC, 16 DI,
 *        4 IPWM (including HVIL input) and 8 OPWM channels, and turn on the four 5 V sensor supplies.
 */
void vcu_hal_io_init(void);
/**
 * @brief Read all ADC (raw counts clamped to 4095), DI and IPWM channels into the input structure.
 *        IPWM duty from the BSW (0.01 %/count) is converted to 0.1 %/count. On the host the simulated
 *        shadow values are returned.
 * @param in  Input structure to fill (NULL ignored).
 */
void vcu_hal_io_read_all(vcu_hal_in_t *in);
/**
 * @brief Write HLSO on/off commands, OPWM frequency and duty (duty clamped to 1000 = 100.0 %, converted
 *        to BSW 0.01 % units) and 5 V supply commands; stores them in the output shadow.
 * @param out  Output commands (NULL ignored).
 */
void vcu_hal_io_write_all(const vcu_hal_out_t *out);

/**
 * @brief Convert a raw 12-bit ADC count (clamped to 4095) of the KL15/K30 voltage input to volts using
 *        VCU_HAL_AD2VOLT_KEY_K30.
 * @param raw_counts  ADC counts.
 * @return Voltage in V.
 */
float vcu_hal_adc_to_key_volts(uint16_t raw_counts);
/**
 * @brief Convert a raw 12-bit ADC count (clamped to 4095) to millivolts with 5000 mV reference.
 * @param raw_counts  ADC counts.
 * @return Voltage in mV.
 */
float vcu_hal_adc_to_5v_mv(uint16_t raw_counts);
/**
 * @brief Convert a ratiometric air-pressure sensor ADC count to kPa: 0.5 V = 0 kPa, 4.5 V = 1200 kPa,
 *        clamped outside that range.
 * @param raw_counts  ADC counts.
 * @return Pressure in kPa, 0..1200.
 */
float vcu_hal_adc_to_air_kpa(uint16_t raw_counts);
/* BSW-to-App PWM unit contract (TC297B EcoCoder BSW):
 *   BSW F_Abstr_OPWM_Set() and F_Abstr_IPWM_GetWF() BOTH use 0.01% per count (0..10000 = 0.00%..100.00%).
 *   Application layer uses 0.1% per count (0..1000 = 0.0%..100.0%, e.g. 50.0% = 500).
 *   Always convert via these helpers so OPWM and IPWM stay symmetric (fixes P0-3 10x HVIL bug). */
#define VCU_HAL_BSW_PWM_FULL_SCALE  (10000UL)
#define VCU_HAL_APP_PWM_FULL_SCALE  (1000UL) /* Application PWM full scale, 0.1 %/count (1000 = 100.0 %) */
#define VCU_HAL_BSW_TO_APP_PWM_DIV  (10UL) /* Divisor converting BSW 0.01 % counts to application 0.1 % counts */

/**
 * @brief Convert BSW PWM duty (0.01 %/count, 0..10000) to application duty (0.1 %/count, 0..1000),
 *        rounded to nearest.
 * @param bsw_duty_x100  BSW duty.
 * @return Application duty_x10.
 */
uint32_t vcu_hal_bsw_pwm_to_duty_x10(uint32_t bsw_duty_x100);
/**
 * @brief Convert application duty (0.1 %/count, 0..1000) to BSW PWM duty (0.01 %/count, 0..10000).
 * @param duty_x10  Application duty.
 * @return BSW duty.
 */
uint32_t vcu_hal_duty_x10_to_bsw_pwm(uint16_t duty_x10);
/**
 * @brief Decide whether the HVIL PWM return is valid: period non-zero and duty within 20.0 %..80.0 %
 *        (duty_x10 200..800).
 * @param period  PWM period.
 * @param duty_x10  Duty in 0.1 %.
 * @return true if HVIL closed.
 */
bool  vcu_hal_ipwm_hvil_closed(uint32_t period, uint32_t duty_x10);

/**
 * @brief Host simulation: set an ADC channel raw value (clamped to 4095).
 * @param ch  ADC channel.
 * @param raw_counts  Raw counts.
 */
void vcu_hal_sim_set_adc_raw(vcu_adc_ch_t ch, uint16_t raw_counts);
/**
 * @brief Host simulation: set an ADC channel from millivolts (clamped 0..5000 mV) converted to counts.
 * @param ch  ADC channel.
 * @param mv  Voltage in mV.
 */
void vcu_hal_sim_set_adc_mv(vcu_adc_ch_t ch, float mv);
/**
 * @brief Host simulation: set a digital input state.
 * @param ch  DI channel.
 * @param state  Input state.
 */
void vcu_hal_sim_set_di(vcu_di_ch_t ch, bool state);
/**
 * @brief Host simulation: set an IPWM channel period and duty (0.1 %).
 * @param ch  IPWM channel.
 * @param period  Period.
 * @param duty_x10  Duty in 0.1 %.
 */
void vcu_hal_sim_set_ipwm(vcu_ipwm_ch_t ch, uint32_t period, uint32_t duty_x10);
/**
 * @brief Host simulation: copy the last written output shadow.
 * @param out  Output (NULL ignored).
 */
void vcu_hal_sim_get_out(vcu_hal_out_t *out);

#endif /* VCU_HAL_IO_H */
