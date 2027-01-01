/**
 * @file    vcu_diag_event.h
 * @brief   Complete diagnostic event log (success + failure paths)
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Records NRC, timeout, security reject, unknown brand, adaptation rejected,
 * charge sequence faults, EEPROM failures — not only successes.
 */
#ifndef VCU_DIAG_EVENT_H
#define VCU_DIAG_EVENT_H

#include "vcu_types.h"

#define VCU_DIAG_EVENT_CAP (64U) /* Diagnostic event ring capacity, events */

typedef enum {
    VCU_DEVT_NONE = 0U,
    VCU_DEVT_UDS_POS = 1U,
    VCU_DEVT_UDS_NRC = 2U,
    VCU_DEVT_UDS_TIMEOUT = 3U,
    VCU_DEVT_UDS_SEC_REJECT = 4U,
    VCU_DEVT_BRAND_UNKNOWN = 5U,
    VCU_DEVT_BRAND_ADAPT_REJECT = 6U,
    VCU_DEVT_CHARGE_FAULT = 7U,
    VCU_DEVT_EEPROM_FAIL = 8U,
    VCU_DEVT_DTC_CONFIRM = 9U,
    VCU_DEVT_REGEN_MOTOR = 10U,
    VCU_DEVT_CREEP_ROLLBACK = 11U,
    VCU_DEVT_CREEP_HOLD_FAIL = 12U,
    VCU_DEVT_CREEP_SATURATED = 13U
} vcu_diag_event_kind_t;

typedef struct {
    vcu_diag_event_kind_t kind;
    uint32_t stamp_ms;
    uint16_t sid_or_motor;
    uint16_t nrc_or_code;
    uint32_t detail;
} vcu_diag_event_t;

typedef struct {
    vcu_diag_event_t ring[VCU_DIAG_EVENT_CAP];
    uint16_t head;
    uint16_t count;
    uint32_t total_logged;
    uint32_t fail_logged;
} vcu_diag_event_log_t;

/**
 * @brief Clear the diagnostic event ring buffer, counters and timestamp.
 */
void vcu_diag_event_init(void);
/**
 * @brief Append one event to the fixed ring buffer (overwrites the oldest when full). The timestamp
 *        advances 10 ms per logged event. Failure-type events also increment the failure counter.
 * @param kind  Event kind.
 * @param sid_or_motor  Service ID or motor index.
 * @param nrc_or_code  NRC or event code.
 * @param detail  Extra detail value.
 */
void vcu_diag_event_log(vcu_diag_event_kind_t kind, uint16_t sid_or_motor,
                        uint16_t nrc_or_code, uint32_t detail);
/**
 * @brief Return the diagnostic event log (ring, head, counts).
 * @return Pointer to the log (never NULL).
 */
const vcu_diag_event_log_t *vcu_diag_event_get_log(void);
/**
 * @brief Return the number of failure-type events logged since init.
 * @return Failure event count.
 */
uint32_t vcu_diag_event_fail_count(void);

#endif /* VCU_DIAG_EVENT_H */
