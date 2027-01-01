/**
 * @file    vcu_diag_event.c
 * @brief   Fixed-Size Diagnostic Event Ring Buffer (Rollback, Hill-Hold, Fault Trace)
 * @details Execution cadence: Event-driven O(1) logging
 *          Records timestamped edge-triggered vehicle events (creep rollback, saturation, hill-hold
 *          failure, brand conflicts) into a static ring buffer readable via UDS.
 *          Safety rationale: zero heap allocation; bounded O(1) write never stalls 10 ms control.
 *          Requirements: [REQ-DIAG-004]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vcu_diag_event.c
 * @brief   Diagnostic event ring buffer
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_diag_event.h"
#include <string.h>

static vcu_diag_event_log_t g_log;
static uint32_t g_stamp_ms;

/**
 * @brief Clear the diagnostic event ring buffer, counters and timestamp.
 */
void vcu_diag_event_init(void)
{
    (void)memset(&g_log, 0, sizeof(g_log));
    g_stamp_ms = 0U;
}

/**
 * @brief Append one event to the fixed ring buffer (overwrites the oldest when full). The timestamp
 *        advances 10 ms per logged event. Failure-type events also increment the failure counter.
 * @param kind  Event kind.
 * @param sid_or_motor  Service ID or motor index.
 * @param nrc_or_code  NRC or event code.
 * @param detail  Extra detail value.
 */
void vcu_diag_event_log(vcu_diag_event_kind_t kind, uint16_t sid_or_motor,
                        uint16_t nrc_or_code, uint32_t detail)
{
    vcu_diag_event_t *e;
    g_stamp_ms += 10U;
    e = &g_log.ring[g_log.head];
    e->kind = kind;
    e->stamp_ms = g_stamp_ms;
    e->sid_or_motor = sid_or_motor;
    e->nrc_or_code = nrc_or_code;
    e->detail = detail;
    g_log.head = (uint16_t)((g_log.head + 1U) % VCU_DIAG_EVENT_CAP);
    if (g_log.count < VCU_DIAG_EVENT_CAP) {
        g_log.count++;
    }
    g_log.total_logged++;
    if ((kind == VCU_DEVT_UDS_NRC) || (kind == VCU_DEVT_UDS_TIMEOUT) ||
        (kind == VCU_DEVT_UDS_SEC_REJECT) || (kind == VCU_DEVT_BRAND_UNKNOWN) ||
        (kind == VCU_DEVT_BRAND_ADAPT_REJECT) || (kind == VCU_DEVT_CHARGE_FAULT) ||
        (kind == VCU_DEVT_EEPROM_FAIL) ||
        (kind == VCU_DEVT_CREEP_HOLD_FAIL)) {
        g_log.fail_logged++;
    }
}

/**
 * @brief Return the diagnostic event log (ring, head, counts).
 * @return Pointer to the log (never NULL).
 */
const vcu_diag_event_log_t *vcu_diag_event_get_log(void)
{
    return &g_log;
}

/**
 * @brief Return the number of failure-type events logged since init.
 * @return Failure event count.
 */
uint32_t vcu_diag_event_fail_count(void)
{
    return g_log.fail_logged;
}
