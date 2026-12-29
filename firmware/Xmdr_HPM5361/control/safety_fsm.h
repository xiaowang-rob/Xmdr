#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Stable fault mask for FD fault events. All states except RUN inhibit torque. */
enum {
    FAULT_OCP = 1u << 0, FAULT_OV = 1u << 1, FAULT_UV = 1u << 2,
    FAULT_OT = 1u << 3, FAULT_STALL = 1u << 4, FAULT_OBSERVER = 1u << 5,
    FAULT_SAMPLE = 1u << 6, FAULT_COMMS = 1u << 7
};
typedef enum { SAFE_IDLE, SAFE_RUN, SAFE_DEGRADED, SAFE_LATCHED } safety_state_t;
typedef struct {
    float bus_v, temp_c;
    bool hw_ocp, stalled, samples_ok, observer_ok, encoder_ok, command_fresh;
    bool arm, clear;
} safety_inputs_t;
typedef struct {
    safety_state_t state;
    uint16_t faults;
    unsigned degraded_ticks;
    bool arm_ready; /* require a healthy disarmed sample before each start */
} safety_fsm_t;

/* Zero-init in IDLE. Returns true only when policy permits normal control. */
bool safety_step(safety_fsm_t *fsm, safety_inputs_t in);
