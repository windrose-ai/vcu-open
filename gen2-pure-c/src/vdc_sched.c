/**
 * @file    vdc_sched.c
 * @brief   Deterministic Fixed-Rate Cooperative Real-Time Task Scheduler
 * @details Execution cadence: 1 ms base tick driving 1/5/10/20/50/100 ms slots
 *          Provides jitter-free cooperative scheduling with per-task execution counters and
 *          overrun detection without RTOS heap or dynamic timers.
 *          Safety rationale: guarantees bounded O(1) dispatch order (safety -> HV -> torque ->
 *          L2 monitor -> MCU actuation) on every 10 ms control frame.
 *          Requirements: [REQ-WDT-001]
 * @note    MISRA C:2012 aligned ISO C99: zero heap allocation, zero recursion.
 */
/**
 * @file    vdc_sched.c
 * @brief   Windrose VDC Gen 2 Deterministic Task Scheduler
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vdc_sched.h"

/**
 * @brief   Initialize module state and deterministic safe-default outputs for vdc_sched_init.
 * @details Zero-initializes persistent state so all actuators and torque outputs start in a safe passive state prior to first control cycle.
 *          Traceability: [REQ-WDT-001]
 * @param   sched            Validated input/state parameter.
 */
void vdc_sched_init(vdc_sched_t *sched)
{
    uint32_t i;
    if (sched == NULL) {
        return;
    }
    sched->enabled = false;
    sched->sys_tick_ms = 0U;
    for (i = 0U; i < (uint32_t)VDC_TASK_COUNT; i++) {
        sched->run_count[i]     = 0U;
        sched->overrun_count[i] = 0U;
        sched->in_progress[i]   = false;
        sched->callbacks[i]     = NULL;
    }
}

/**
 * @brief   Execute vdc_sched_set_enable operation within Deterministic Fixed-Rate Cooperative Real-Time Task Scheduler.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-WDT-001]
 * @param   sched            Validated input/state parameter.
 * @param   enable           Validated input/state parameter.
 */
void vdc_sched_set_enable(vdc_sched_t *sched, bool enable)
{
    if (sched != NULL) {
        sched->enabled = enable;
    }
}

/**
 * @brief   Execute vdc_sched_register operation within Deterministic Fixed-Rate Cooperative Real-Time Task Scheduler.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-WDT-001]
 * @param   sched            Validated input/state parameter.
 * @param   id               Validated input/state parameter.
 * @param   fn               Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
bool vdc_sched_register(vdc_sched_t *sched, vdc_task_id_t id, vdc_task_fn_t fn)
{
    if ((sched == NULL) || ((uint32_t)id >= (uint32_t)VDC_TASK_COUNT)) {
        return false;
    }
    sched->callbacks[id] = fn;
    return true;
}

/**
 * @brief   Execute vdc_sched_dispatch operation within Deterministic Fixed-Rate Cooperative Real-Time Task Scheduler.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-WDT-001]
 * @param   sched            Validated input/state parameter.
 * @param   id               Validated input/state parameter.
 */
void vdc_sched_dispatch(vdc_sched_t *sched, vdc_task_id_t id)
{
    if ((sched == NULL) || ((uint32_t)id >= (uint32_t)VDC_TASK_COUNT)) {
        return;
    }
    if (id == VDC_TASK_H1MS) {
        sched->sys_tick_ms++;
    }
    if (!sched->enabled) {
        return;
    }
    if (sched->in_progress[id]) {
        sched->overrun_count[id]++;
        return;
    }
    sched->in_progress[id] = true;
    sched->run_count[id]++;
    if (sched->callbacks[id] != NULL) {
        sched->callbacks[id]();
    }
    sched->in_progress[id] = false;
}

/**
 * @brief   Execute vdc_sched_get_ms operation within Deterministic Fixed-Rate Cooperative Real-Time Task Scheduler.
 * @details Deterministic bounded-time ISO C99 routine (no dynamic allocation, no recursion); validates pointer/range preconditions before state mutation.
 *          Traceability: [REQ-WDT-001]
 * @param   sched            Validated input/state parameter.
 * @return  Computed physical value, status code, or boolean validity flag.
 */
uint32_t vdc_sched_get_ms(const vdc_sched_t *sched)
{
    return (sched != NULL) ? sched->sys_tick_ms : 0U;
}
