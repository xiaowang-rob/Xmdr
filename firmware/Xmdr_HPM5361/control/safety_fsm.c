#include "control/safety_fsm.h"
#include "board/xdr_s_v2_board_cfg.h"
#include <math.h>

bool safety_step(safety_fsm_t *fsm, safety_inputs_t in)
{
    if (!fsm) return false;
    bool rising = in.arm && fsm->arm_ready;
    fsm->arm_ready = !in.arm && in.encoder_ok;
    uint16_t faults = 0;
    if (in.hw_ocp) faults |= FAULT_OCP;
    if (!in.samples_ok || !isfinite(in.bus_v) || !isfinite(in.temp_c)) faults |= FAULT_SAMPLE;
    if (in.bus_v >= XDR_OV_TRIP_V) faults |= FAULT_OV;
    if (in.bus_v < XDR_UV_TRIP_V) faults |= FAULT_UV;
    if (in.temp_c >= XDR_OT_TRIP_C) faults |= FAULT_OT;
    if (in.stalled) faults |= FAULT_STALL;
    if (!in.observer_ok) faults |= FAULT_OBSERVER;
    if (!in.command_fresh && (in.arm || fsm->state == SAFE_RUN)) faults |= FAULT_COMMS;

    if (faults) {
        fsm->faults |= faults;
        fsm->state = SAFE_LATCHED;
    } else if (fsm->state == SAFE_LATCHED) {
        if (in.clear && !in.arm && in.encoder_ok) *fsm = (safety_fsm_t){.arm_ready = true};
    } else if (fsm->state == SAFE_DEGRADED) {
        /* Retain the shadow estimate for diagnostics only. Never auto-resume. */
        if (++fsm->degraded_ticks >= XDR_DEGRADED_TICKS || !in.arm) {
            fsm->faults |= FAULT_OBSERVER;
            fsm->state = SAFE_LATCHED;
        }
    } else if (!in.arm || in.clear) {
        fsm->state = SAFE_IDLE;
    } else if (!in.encoder_ok) {
        fsm->state = SAFE_DEGRADED;
        fsm->degraded_ticks = 0;
    } else if (rising) {
        fsm->state = SAFE_RUN;
    }
    return fsm->state == SAFE_RUN;
}
