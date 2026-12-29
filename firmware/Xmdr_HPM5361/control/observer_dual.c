#include "control/observer_dual.h"
#include "control/foc_core.h"
#include <math.h>

static float wrap(float rad)
{
    return remainderf(rad, 6.283185307f);
}

bool observer_select(observer_dual_t *state, observer_inputs_t in,
                     float max_jump_rad, float correction_per_tick)
{
    if (!state) return false;
    angle_source_t source = OBS_ENCODER;
    angle_sample_t next = in.encoder;
    if (!next.qualified || !isfinite(next.rad)) {
        source = in.high_speed ? OBS_SMO : OBS_HFI;
        next = in.high_speed ? in.smo : in.hfi;
    }
    if (!next.qualified || !isfinite(next.rad) || !isfinite(max_jump_rad)
        || max_jump_rad <= 0 || !isfinite(correction_per_tick) || correction_per_tick <= 0) {
        return false;
    }
    if (state->source == OBS_NONE) {
        if (source != OBS_ENCODER) return false; /* no sensorless start */
        state->offset = 0;
    } else if (source != state->source) {
        float offset = wrap(state->rad - next.rad);
        if (!isfinite(offset) || fabsf(offset) > max_jump_rad) return false;
        state->offset = offset;
    } else {
        state->offset -= foc_limit(state->offset, correction_per_tick);
    }
    state->source = source;
    state->rad = wrap(next.rad + state->offset);
    return true;
}
