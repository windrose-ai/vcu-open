/**
 * @file    vdc_diag_event.h
 * @brief   Complete diagnostic event log (success + failure paths)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Records NRC, timeout, security reject, unknown brand, adaptation rejected,
 * charge sequence faults, EEPROM failures — not only successes.
 */
#ifndef VDC_DIAG_EVENT_H
#define VDC_DIAG_EVENT_H

#include "vdc_types.h"

#define VDC_DIAG_EVENT_CAP (64U)

typedef enum {
    VDC_DEVT_NONE = 0U,
    VDC_DEVT_UDS_POS = 1U,
    VDC_DEVT_UDS_NRC = 2U,
    VDC_DEVT_UDS_TIMEOUT = 3U,
    VDC_DEVT_UDS_SEC_REJECT = 4U,
    VDC_DEVT_BRAND_UNKNOWN = 5U,
    VDC_DEVT_BRAND_ADAPT_REJECT = 6U,
    VDC_DEVT_CHARGE_FAULT = 7U,
    VDC_DEVT_EEPROM_FAIL = 8U,
    VDC_DEVT_DTC_CONFIRM = 9U,
    VDC_DEVT_REGEN_MOTOR = 10U,
    VDC_DEVT_CREEP_ROLLBACK = 11U,
    VDC_DEVT_CREEP_HOLD_FAIL = 12U,
    VDC_DEVT_CREEP_SATURATED = 13U
} vdc_diag_event_kind_t;

typedef struct {
    vdc_diag_event_kind_t kind;
    uint32_t stamp_ms;
    uint16_t sid_or_motor;
    uint16_t nrc_or_code;
    uint32_t detail;
} vdc_diag_event_t;

typedef struct {
    vdc_diag_event_t ring[VDC_DIAG_EVENT_CAP];
    uint16_t head;
    uint16_t count;
    uint32_t total_logged;
    uint32_t fail_logged;
} vdc_diag_event_log_t;

void vdc_diag_event_init(void);
void vdc_diag_event_log(vdc_diag_event_kind_t kind, uint16_t sid_or_motor,
                        uint16_t nrc_or_code, uint32_t detail);
const vdc_diag_event_log_t *vdc_diag_event_get_log(void);
uint32_t vdc_diag_event_fail_count(void);

#endif /* VDC_DIAG_EVENT_H */
