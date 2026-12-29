#pragma once

#include <stdint.h>
#include "control/foc_types.h"
#include "control/observer_dual.h"
#include "control/safety_fsm.h"

typedef struct {
    safety_fsm_t safety;
    observer_dual_t observer;
    foc_dq_t measured_a;
    uint32_t fast_ticks, slow_ticks;
    unsigned divider;
} app_loop_t;

bool app_init(void);
void app_fast_isr(void);
void app_comm_task(void);
void app_diagnostic_task(void);

/* Single-writer ISR state. Host replay uses the same step without touching IO. */
void app_control_step(app_loop_t *loop, safety_inputs_t health,
                      observer_inputs_t angles, float iu_a, float iw_a);
