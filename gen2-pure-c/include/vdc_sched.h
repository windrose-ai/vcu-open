/**
 * @file    vdc_sched.h
 * @brief   Windrose VDC Gen 2 Deterministic Task Scheduler
 * @author  Wen Han (韩文), Windrose Technology
 * @date    2026-12-29
 *
 * Matches TC297B BSW ASW_Schedule.c hooks (L1ms..L1000ms, H1ms..H20ms).
 */
#ifndef VDC_SCHED_H
#define VDC_SCHED_H

#include "vdc_types.h"

typedef enum {
    VDC_TASK_L1MS = 0U,
    VDC_TASK_L5MS,
    VDC_TASK_L10MS,
    VDC_TASK_L20MS,
    VDC_TASK_L50MS,
    VDC_TASK_L100MS,
    VDC_TASK_L200MS,
    VDC_TASK_L500MS,
    VDC_TASK_L1000MS,
    VDC_TASK_H1MS,
    VDC_TASK_H5MS,
    VDC_TASK_H10MS,
    VDC_TASK_H20MS,
    VDC_TASK_COUNT
} vdc_task_id_t;

typedef void (*vdc_task_fn_t)(void);

typedef struct {
    bool          enabled;
    uint32_t      sys_tick_ms;
    uint32_t      run_count[VDC_TASK_COUNT];
    uint32_t      overrun_count[VDC_TASK_COUNT];
    bool          in_progress[VDC_TASK_COUNT];
    vdc_task_fn_t callbacks[VDC_TASK_COUNT];
} vdc_sched_t;

void vdc_sched_init(vdc_sched_t *sched);
void vdc_sched_set_enable(vdc_sched_t *sched, bool enable);
bool vdc_sched_register(vdc_sched_t *sched, vdc_task_id_t id, vdc_task_fn_t fn);
void vdc_sched_dispatch(vdc_sched_t *sched, vdc_task_id_t id);
uint32_t vdc_sched_get_ms(const vdc_sched_t *sched);

#endif /* VDC_SCHED_H */
