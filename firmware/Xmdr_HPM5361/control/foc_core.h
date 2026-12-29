#pragma once

#include <stdbool.h>
#include "control/foc_types.h"

/* Positive current flows from bridge to motor. Angles in electrical radians. */
float foc_limit(float value, float magnitude);
foc_ab_t foc_clarke_uw(float iu, float iw);
foc_dq_t foc_park(foc_ab_t ab, float theta);
foc_ab_t foc_inverse_park(foc_dq_t dq, float theta);
float foc_pi_step(foc_pi_t *pi, float error, float dt_s, float ff, float limit);
foc_dq_t foc_decouple(foc_dq_t current, float omega, float ld, float lq, float flux);
/* Returns false for invalid inputs. No duty value is a hardware inhibit. */
bool foc_svpwm(foc_ab_t voltage, float bus_v, foc_duty_t *out);
