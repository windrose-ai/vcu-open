/**
 * @file    vcu_hal_io.c
 * @brief   BSW-to-Application Hardware Abstraction Layer (ADC, DI, PWM, HLSO, Watchdog)
 * @details Execution cadence: 1 ms / 10 ms I/O sampling & actuation
 *          Translates TC297B BSW raw counts into verified SI/automotive physical units:
 *            - 12-bit ADC counts -> 5 V sensor mV and 24 V K30 battery voltage (V)
 *            - BSW PWM 0..10000 (0.01%/LSB) -> App duty_x10 0..1000 (0.1%/LSB) with rounding
 *            - HLSO Wake46 / KL15 keep-awake latch and cyclic watchdog kick interface.
 *          Safety rationale: explicit clamping prevents unsigned wraparound or out-of-range duty.
 *          Requirements: [REQ-WDT-002] [REQ-PWR-003]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_hal_io.c
 * @brief   TC297B BSW Hardware I/O Adapter (Real BSW on target, deterministic HIL bank on host)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_hal_io.h"
#include <string.h>

#ifdef VCU_TARGET_TC297B_BSW
#include "Abstraction_ADC.h"
#include "Abstraction_DI.h"
#include "Abstraction_HLSO.h"
#include "Abstraction_OPWM.h"
#include "Abstraction_IPWM.h"
#include "Abstraction_Power.h"

static const ABS_ADC_Channel_t k_adc_map[VCU_HAL_ADC_CHANNELS] = {
    ABS_ADC_AI_KEYON, ABS_ADC_1,  ABS_ADC_2,  ABS_ADC_3,  ABS_ADC_4,  ABS_ADC_5,
    ABS_ADC_6,        ABS_ADC_9,  ABS_ADC_10, ABS_ADC_11, ABS_ADC_12, ABS_ADC_13,
    ABS_ADC_14,       ABS_ADC_15, ABS_ADC_16, ABS_ADC_17, ABS_ADC_18, ABS_ADC_19,
    ABS_ADC_20,       ABS_ADC_21, ABS_ADC_22, ABS_ADC_23, ABS_ADC_24, ABS_ADC_28
};

static const ABS_DI_Channel_t k_di_map[VCU_HAL_DI_CHANNELS] = {
    ABS_DI_WAKE1, ABS_DI_WAKE2, ABS_DI_WAKE3, ABS_DI01,
    ABS_DI02,     ABS_DI03,     ABS_DI04,     ABS_DI07,
    ABS_DI08,     ABS_DI09,     ABS_DI13,     ABS_DI14,
    ABS_DI15,     ABS_DI16,     ABS_DI19,     ABS_DI20
};

static const ABS_IPWM_Channel_t k_ipwm_map[VCU_HAL_IPWM_CHANNELS] = {
    ABS_SPEED1, ABS_SPEED2, ABS_SPEED3, ABS_SPEED4
};

static const HLSO_Channel_t k_hlso_map[VCU_HAL_HLSO_CHANNELS] = {
    LSO01, LSO02, LSO11, HSO03, HSO07, HSO08, HSO09, HSO10
};

static const ABS_OPWM_Channel_t k_opwm_map[VCU_HAL_OPWM_CHANNELS] = {
    OPWM_HSO01, OPWM_HSO02, OPWM_HSO05, OPWM_HSO06,
    OPWM_LSO01, OPWM_LSO02, OPWM_LSO03, OPWM_LSO04
};

static const ABS_Power_Channel_t k_pwr_map[VCU_HAL_PWR_CHANNELS] = {
    ABS_Power_PWR5V3, ABS_Power_PWR5V4, ABS_Power_PWR5V5, ABS_Power_PWR5V6
};
#endif /* VCU_TARGET_TC297B_BSW */

static vcu_hal_in_t  g_hal_in_shadow;
static vcu_hal_out_t g_hal_out_shadow;

/**
 * @brief Initialise the HAL: clear input/output shadows; on the TC297B target initialise HLSO (including
 *        wake high-side drivers HSO03/HSO09/HSO10 for MCU, TCU, DC/DC, PDU, BDU, CMU), 24 ADC, 16 DI,
 *        4 IPWM (including HVIL input) and 8 OPWM channels, and turn on the four 5 V sensor supplies.
 */
void vcu_hal_io_init(void)
{
    (void)memset(&g_hal_in_shadow, 0, sizeof(g_hal_in_shadow));
    (void)memset(&g_hal_out_shadow, 0, sizeof(g_hal_out_shadow));

#ifdef VCU_TARGET_TC297B_BSW
    {
        uint32_t i;
        /* Match factory ASW_IO_Init.c & WH11_12_15_VDC_V1_1_03L_GLB_BW_initialize (L166210..166391):
         * v2026.12.31.7 (P0 fix for Belgium 1-GDC-104): Gen 1 initializes HLSO (incl. HSO03 Wake46,
         * HSO09 Wake47, HSO10 Wake19), ADC (24 ch), DI (16 ch), and IPWM (4 ch, incl. ABS_SPEED3
         * HVIL_IN) inside *_initialize(). Omitting HLSO_InitChannel left Wake19/46/47 high-side
         * drivers uninitialized so MCU1..4, GSM, TCU, DCDC1/2/H, PDU, BDU, and CMU1..6 never woke. */
        for (i = 0U; i < (uint32_t)VCU_HAL_HLSO_CHANNELS; i++) {
            F_Abstr_HLSO_InitChannel(k_hlso_map[i], 1U, 0U);
        }
        for (i = 0U; i < (uint32_t)VCU_HAL_ADC_CHANNELS; i++) {
            F_Abstr_ADC_InitChannel(k_adc_map[i]);
        }
        for (i = 0U; i < (uint32_t)VCU_HAL_DI_CHANNELS; i++) {
            F_Abstr_DI_InitChannel(k_di_map[i]);
        }
        for (i = 0U; i < (uint32_t)VCU_HAL_IPWM_CHANNELS; i++) {
            F_Abstr_IPWM_InitChannel(k_ipwm_map[i]);
        }
        for (i = 0U; i < (uint32_t)VCU_HAL_OPWM_CHANNELS; i++) {
            F_Abstr_OPWM_InitChannel(k_opwm_map[i], 1U, 1U, 0U);
        }
        for (i = 0U; i < (uint32_t)VCU_HAL_PWR_CHANNELS; i++) {
            (void)F_Abstr_Power_Turn(k_pwr_map[i], 1U);
            g_hal_out_shadow.power_turn_cmd[i] = true;
        }
    }
#endif
}

/**
 * @brief Read all ADC (raw counts clamped to 4095), DI and IPWM channels into the input structure.
 *        IPWM duty from the BSW (0.01 %/count) is converted to 0.1 %/count. On the host the simulated
 *        shadow values are returned.
 * @param in  Input structure to fill (NULL ignored).
 */
void vcu_hal_io_read_all(vcu_hal_in_t *in)
{
    uint32_t i;
    if (in == NULL) {
        return;
    }
#ifdef VCU_TARGET_TC297B_BSW
    for (i = 0U; i < (uint32_t)VCU_HAL_ADC_CHANNELS; i++) {
        uint16_t raw = F_Abstr_ADC_GetValue(k_adc_map[i]);
        if (raw > 4095U) {
            raw = 4095U;
        }
        g_hal_in_shadow.adc_raw[i] = raw;
        in->adc_raw[i] = raw;
    }
    for (i = 0U; i < (uint32_t)VCU_HAL_DI_CHANNELS; i++) {
        bool v = (F_Abstr_DI_GetValue(k_di_map[i]) != 0U);
        g_hal_in_shadow.di_state[i] = v;
        in->di_state[i] = v;
    }
    for (i = 0U; i < (uint32_t)VCU_HAL_IPWM_CHANNELS; i++) {
        uint32_t per = 0U;
        uint32_t duty_bsw_x100 = 0U;
        uint32_t duty_app_x10;
        /* BSW F_Abstr_IPWM_GetWF returns duty in 0.01% units (0..10000, 50% = 5000).
         * Convert to App 0.1% units (0..1000, 50% = 500) so HVIL [20.0%, 80.0%] check
         * compares apples to apples (v2026.12.31.6 P0-3 fix). */
        F_Abstr_IPWM_GetWF(k_ipwm_map[i], &per, &duty_bsw_x100);
        duty_app_x10 = vcu_hal_bsw_pwm_to_duty_x10(duty_bsw_x100);
        g_hal_in_shadow.ipwm_period[i]   = per;
        g_hal_in_shadow.ipwm_duty_x10[i] = duty_app_x10;
        in->ipwm_period[i]               = per;
        in->ipwm_duty_x10[i]             = duty_app_x10;
    }
#else
    for (i = 0U; i < (uint32_t)VCU_HAL_ADC_CHANNELS; i++) {
        in->adc_raw[i] = g_hal_in_shadow.adc_raw[i];
    }
    for (i = 0U; i < (uint32_t)VCU_HAL_DI_CHANNELS; i++) {
        in->di_state[i] = g_hal_in_shadow.di_state[i];
    }
    for (i = 0U; i < (uint32_t)VCU_HAL_IPWM_CHANNELS; i++) {
        in->ipwm_period[i]   = g_hal_in_shadow.ipwm_period[i];
        in->ipwm_duty_x10[i] = g_hal_in_shadow.ipwm_duty_x10[i];
    }
#endif
}

/**
 * @brief Write HLSO on/off commands, OPWM frequency and duty (duty clamped to 1000 = 100.0 %, converted
 *        to BSW 0.01 % units) and 5 V supply commands; stores them in the output shadow.
 * @param out  Output commands (NULL ignored).
 */
void vcu_hal_io_write_all(const vcu_hal_out_t *out)
{
    uint32_t i;
    if (out == NULL) {
        return;
    }
    for (i = 0U; i < (uint32_t)VCU_HAL_HLSO_CHANNELS; i++) {
        g_hal_out_shadow.hlso_cmd[i] = out->hlso_cmd[i];
#ifdef VCU_TARGET_TC297B_BSW
        F_Abstr_HLSO_SwitchSet(k_hlso_map[i], out->hlso_cmd[i] ? 1U : 0U);
#endif
    }
    for (i = 0U; i < (uint32_t)VCU_HAL_OPWM_CHANNELS; i++) {
        uint16_t duty = (out->opwm_duty_x10[i] > 1000U) ? 1000U : out->opwm_duty_x10[i];
        uint16_t freq = out->opwm_freq_hz[i];
        g_hal_out_shadow.opwm_freq_hz[i]  = freq;
        g_hal_out_shadow.opwm_duty_x10[i] = duty;
#ifdef VCU_TARGET_TC297B_BSW
        /* BSW F_Abstr_OPWM_Set uses 0..10000 for 0..100.00% (symmetric with IPWM / 10) */
        F_Abstr_OPWM_Set(k_opwm_map[i], (uint32_t)freq, vcu_hal_duty_x10_to_bsw_pwm(duty));
#endif
    }
    for (i = 0U; i < (uint32_t)VCU_HAL_PWR_CHANNELS; i++) {
        g_hal_out_shadow.power_turn_cmd[i] = out->power_turn_cmd[i];
#ifdef VCU_TARGET_TC297B_BSW
        (void)F_Abstr_Power_Turn(k_pwr_map[i], out->power_turn_cmd[i] ? 1U : 0U);
#endif
    }
}

/**
 * @brief Convert a raw 12-bit ADC count (clamped to 4095) of the KL15/K30 voltage input to volts using
 *        VCU_HAL_AD2VOLT_KEY_K30.
 * @param raw_counts  ADC counts.
 * @return Voltage in V.
 */
float vcu_hal_adc_to_key_volts(uint16_t raw_counts)
{
    uint16_t c = (raw_counts > 4095U) ? 4095U : raw_counts;
    return (float)c * VCU_HAL_AD2VOLT_KEY_K30;
}

/**
 * @brief Convert a raw 12-bit ADC count (clamped to 4095) to millivolts with 5000 mV reference.
 * @param raw_counts  ADC counts.
 * @return Voltage in mV.
 */
float vcu_hal_adc_to_5v_mv(uint16_t raw_counts)
{
    uint16_t c = (raw_counts > 4095U) ? 4095U : raw_counts;
    return ((float)c * VCU_HAL_ADC_VREF_MV) / VCU_HAL_ADC_MAX_COUNTS;
}

/**
 * @brief Convert a ratiometric air-pressure sensor ADC count to kPa: 0.5 V = 0 kPa, 4.5 V = 1200 kPa,
 *        clamped outside that range.
 * @param raw_counts  ADC counts.
 * @return Pressure in kPa, 0..1200.
 */
float vcu_hal_adc_to_air_kpa(uint16_t raw_counts)
{
    /* Standard ratiometric 0.5V..4.5V -> 0..1200 kPa air pressure transducer (410..3686 counts) */
    float mv = vcu_hal_adc_to_5v_mv(raw_counts);
    if (mv <= 500.0f) {
        return 0.0f;
    }
    if (mv >= 4500.0f) {
        return 1200.0f;
    }
    return ((mv - 500.0f) / 4000.0f) * 1200.0f;
}

/**
 * @brief Convert BSW PWM duty (0.01 %/count, 0..10000) to application duty (0.1 %/count, 0..1000),
 *        rounded to nearest.
 * @param bsw_duty_x100  BSW duty.
 * @return Application duty_x10.
 */
uint32_t vcu_hal_bsw_pwm_to_duty_x10(uint32_t bsw_duty_x100)
{
    /* Convert EcoCoder BSW PWM duty (0.01%/count, 0..10000) to App duty_x10 (0.1%/count, 0..1000). */
    uint32_t clamped = (bsw_duty_x100 > VCU_HAL_BSW_PWM_FULL_SCALE)
                       ? VCU_HAL_BSW_PWM_FULL_SCALE : bsw_duty_x100;
    return (uint32_t)((clamped + (VCU_HAL_BSW_TO_APP_PWM_DIV / 2UL)) / VCU_HAL_BSW_TO_APP_PWM_DIV);
}

/**
 * @brief Convert application duty (0.1 %/count, 0..1000) to BSW PWM duty (0.01 %/count, 0..10000).
 * @param duty_x10  Application duty.
 * @return BSW duty.
 */
uint32_t vcu_hal_duty_x10_to_bsw_pwm(uint16_t duty_x10)
{
    /* Convert App duty_x10 (0.1%/count, 0..1000) to EcoCoder BSW PWM duty (0.01%/count, 0..10000). */
    uint32_t clamped = ((uint32_t)duty_x10 > VCU_HAL_APP_PWM_FULL_SCALE)
                       ? VCU_HAL_APP_PWM_FULL_SCALE : (uint32_t)duty_x10;
    return clamped * VCU_HAL_BSW_TO_APP_PWM_DIV;
}

/**
 * @brief Decide whether the HVIL PWM return is valid: period non-zero and duty within 20.0 %..80.0 %
 *        (duty_x10 200..800).
 * @param period  PWM period.
 * @param duty_x10  Duty in 0.1 %.
 * @return true if HVIL closed.
 */
bool vcu_hal_ipwm_hvil_closed(uint32_t period, uint32_t duty_x10)
{
    /* Valid HVIL PWM return: non-zero frequency/period and duty within 20.0%..80.0% */
    return (period > 0UL) && (duty_x10 >= 200UL) && (duty_x10 <= 800UL);
}

/**
 * @brief Host simulation: set an ADC channel raw value (clamped to 4095).
 * @param ch  ADC channel.
 * @param raw_counts  Raw counts.
 */
void vcu_hal_sim_set_adc_raw(vcu_adc_ch_t ch, uint16_t raw_counts)
{
    if (ch < VCU_HAL_ADC_CHANNELS) {
        g_hal_in_shadow.adc_raw[ch] = (raw_counts > 4095U) ? 4095U : raw_counts;
    }
}

/**
 * @brief Host simulation: set an ADC channel from millivolts (clamped 0..5000 mV) converted to counts.
 * @param ch  ADC channel.
 * @param mv  Voltage in mV.
 */
void vcu_hal_sim_set_adc_mv(vcu_adc_ch_t ch, float mv)
{
    if (ch < VCU_HAL_ADC_CHANNELS) {
        float clamped = vcu_clamp_f32(mv, 0.0f, VCU_HAL_ADC_VREF_MV);
        uint16_t raw = (uint16_t)((clamped * VCU_HAL_ADC_MAX_COUNTS) / VCU_HAL_ADC_VREF_MV + 0.5f);
        g_hal_in_shadow.adc_raw[ch] = (raw > 4095U) ? 4095U : raw;
    }
}

/**
 * @brief Host simulation: set a digital input state.
 * @param ch  DI channel.
 * @param state  Input state.
 */
void vcu_hal_sim_set_di(vcu_di_ch_t ch, bool state)
{
    if (ch < VCU_HAL_DI_CHANNELS) {
        g_hal_in_shadow.di_state[ch] = state;
    }
}

/**
 * @brief Host simulation: set an IPWM channel period and duty (0.1 %).
 * @param ch  IPWM channel.
 * @param period  Period.
 * @param duty_x10  Duty in 0.1 %.
 */
void vcu_hal_sim_set_ipwm(vcu_ipwm_ch_t ch, uint32_t period, uint32_t duty_x10)
{
    if (ch < VCU_HAL_IPWM_CHANNELS) {
        g_hal_in_shadow.ipwm_period[ch]   = period;
        g_hal_in_shadow.ipwm_duty_x10[ch] = duty_x10;
    }
}

/**
 * @brief Host simulation: copy the last written output shadow.
 * @param out  Output (NULL ignored).
 */
void vcu_hal_sim_get_out(vcu_hal_out_t *out)
{
    if (out != NULL) {
        *out = g_hal_out_shadow;
    }
}
