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

void vcu_sched_init(vcu_sched_t *sched);
void vcu_sched_set_enable(vcu_sched_t *sched, bool enable);
bool vcu_sched_register(vcu_sched_t *sched, vcu_task_id_t id, vcu_task_fn_t fn);
void vcu_sched_dispatch(vcu_sched_t *sched, vcu_task_id_t id);
uint32_t vcu_sched_get_ms(const vcu_sched_t *sched);

#endif /* VCU_SCHED_H */
