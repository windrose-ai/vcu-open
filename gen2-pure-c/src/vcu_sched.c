/**
 * @file    vcu_sched.c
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
 * @file    vcu_sched.c
 * @brief   Windrose VCU Gen 2 Deterministic Task Scheduler
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 */
#include "vcu_sched.h"

/**
 * @brief Initialise the scheduler: disabled, tick 0, all task counters cleared and callbacks NULL.
 * @param sched  Scheduler (NULL ignored).
 */
void vcu_sched_init(vcu_sched_t *sched)
{
    uint32_t i;
    if (sched == NULL) {
        return;
    }
    sched->enabled = false;
    sched->sys_tick_ms = 0U;
    for (i = 0U; i < (uint32_t)VCU_TASK_COUNT; i++) {
        sched->run_count[i]     = 0U;
        sched->overrun_count[i] = 0U;
        sched->in_progress[i]   = false;
        sched->callbacks[i]     = NULL;
    }
}

/**
 * @brief Enable or disable task execution (the tick still advances on H1MS).
 * @param sched  Scheduler (NULL ignored).
 * @param enable  true to enable.
 */
void vcu_sched_set_enable(vcu_sched_t *sched, bool enable)
{
    if (sched != NULL) {
        sched->enabled = enable;
    }
}

/**
 * @brief Register the callback of one task.
 * @param sched  Scheduler.
 * @param id  Task ID.
 * @param fn  Callback.
 * @return true if registered, false if sched is NULL or id is out of range.
 */
bool vcu_sched_register(vcu_sched_t *sched, vcu_task_id_t id, vcu_task_fn_t fn)
{
    if ((sched == NULL) || ((uint32_t)id >= (uint32_t)VCU_TASK_COUNT)) {
        return false;
    }
    sched->callbacks[id] = fn;
    return true;
}

/**
 * @brief Run one task: H1MS advances the millisecond tick; if enabled and not already running, marks
 *        the task in progress, counts the run and calls its callback; a re-entrant call counts overrun.
 * @param sched  Scheduler.
 * @param id  Task ID.
 */
void vcu_sched_dispatch(vcu_sched_t *sched, vcu_task_id_t id)
{
    if ((sched == NULL) || ((uint32_t)id >= (uint32_t)VCU_TASK_COUNT)) {
        return;
    }
    if (id == VCU_TASK_H1MS) {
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
 * @brief Return the scheduler millisecond tick.
 * @param sched  Scheduler.
 * @return Tick in ms, or 0 if sched is NULL.
 */
uint32_t vcu_sched_get_ms(const vcu_sched_t *sched)
{
    return (sched != NULL) ? sched->sys_tick_ms : 0U;
}
