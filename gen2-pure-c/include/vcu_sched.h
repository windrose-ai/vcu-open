/**
 * @file    vcu_sched.h
 * @brief   Windrose VCU Gen 2 Deterministic Task Scheduler
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Matches TC297B BSW ASW_Schedule.c hooks (L1ms..L1000ms, H1ms..H20ms).
 */
#ifndef VCU_SCHED_H
#define VCU_SCHED_H

#include "vcu_types.h"

typedef enum {
    VCU_TASK_L1MS = 0U,
    VCU_TASK_L5MS,
    VCU_TASK_L10MS,
    VCU_TASK_L20MS,
    VCU_TASK_L50MS,
    VCU_TASK_L100MS,
    VCU_TASK_L200MS,
    VCU_TASK_L500MS,
    VCU_TASK_L1000MS,
    VCU_TASK_H1MS,
    VCU_TASK_H5MS,
    VCU_TASK_H10MS,
    VCU_TASK_H20MS,
    VCU_TASK_COUNT
} vcu_task_id_t;

typedef void (*vcu_task_fn_t)(void);

typedef struct {
    bool          enabled;
    uint32_t      sys_tick_ms;
    uint32_t      run_count[VCU_TASK_COUNT];
    uint32_t      overrun_count[VCU_TASK_COUNT];
    bool          in_progress[VCU_TASK_COUNT];
    vcu_task_fn_t callbacks[VCU_TASK_COUNT];
} vcu_sched_t;

/**
 * @brief Initialise the scheduler: disabled, tick 0, all task counters cleared and callbacks NULL.
 * @param sched  Scheduler (NULL ignored).
 */
void vcu_sched_init(vcu_sched_t *sched);
/**
 * @brief Enable or disable task execution (the tick still advances on H1MS).
 * @param sched  Scheduler (NULL ignored).
 * @param enable  true to enable.
 */
void vcu_sched_set_enable(vcu_sched_t *sched, bool enable);
/**
 * @brief Register the callback of one task.
 * @param sched  Scheduler.
 * @param id  Task ID.
 * @param fn  Callback.
 * @return true if registered, false if sched is NULL or id is out of range.
 */
bool vcu_sched_register(vcu_sched_t *sched, vcu_task_id_t id, vcu_task_fn_t fn);
/**
 * @brief Run one task: H1MS advances the millisecond tick; if enabled and not already running, marks
 *        the task in progress, counts the run and calls its callback; a re-entrant call counts overrun.
 * @param sched  Scheduler.
 * @param id  Task ID.
 */
void vcu_sched_dispatch(vcu_sched_t *sched, vcu_task_id_t id);
/**
 * @brief Return the scheduler millisecond tick.
 * @param sched  Scheduler.
 * @return Tick in ms, or 0 if sched is NULL.
 */
uint32_t vcu_sched_get_ms(const vcu_sched_t *sched);

#endif /* VCU_SCHED_H */
