#pragma once

#include <stdbool.h>

typedef enum { OBS_NONE, OBS_ENCODER, OBS_HFI, OBS_SMO } angle_source_t;
/* qualified means fresh, time-aligned, locked and inside the validated domain. */
typedef struct { float rad; bool qualified; } angle_sample_t;
typedef struct {
    angle_sample_t encoder, hfi, smo;
    bool high_speed;
} observer_inputs_t;
typedef struct {
    angle_source_t source;
    float rad, offset;
} observer_dual_t;

/* Call before Park. Reject an unaligned handoff instead of guessing the angle. */
bool observer_select(observer_dual_t *state, observer_inputs_t in,
                     float max_jump_rad, float correction_per_tick);
