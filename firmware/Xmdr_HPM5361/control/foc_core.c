#include "control/foc_core.h"
#include <math.h>

float foc_limit(float value, float magnitude)
{
    if (!isfinite(value) || !isfinite(magnitude) || magnitude <= 0) return 0;
    return fmaxf(-magnitude, fminf(magnitude, value));
}

foc_ab_t foc_clarke_uw(float iu, float iw)
{
    /* iv = -iu - iw */
    return (foc_ab_t){iu, (-iu - 2.0f * iw) * 0.577350269f};
}

foc_dq_t foc_park(foc_ab_t ab, float theta)
{
    float c = cosf(theta), s = sinf(theta);
    return (foc_dq_t){c * ab.alpha + s * ab.beta, c * ab.beta - s * ab.alpha};
}

foc_ab_t foc_inverse_park(foc_dq_t dq, float theta)
{
    float c = cosf(theta), s = sinf(theta);
    return (foc_ab_t){c * dq.d - s * dq.q, s * dq.d + c * dq.q};
}

float foc_pi_step(foc_pi_t *pi, float error, float dt_s, float ff, float limit)
{
    if (!pi || !isfinite(dt_s) || dt_s <= 0 || !isfinite(limit) || limit <= 0) return 0;
    float delta = pi->ki * error * dt_s;
    float base = pi->kp * error + pi->integral + ff;
    float candidate = base + delta;
    if (!isfinite(candidate)) return 0;
    /* Integrate only inside the rails or in the direction of recovery. */
    if (!((candidate > limit && delta > 0) || (candidate < -limit && delta < 0))) {
        pi->integral = foc_limit(pi->integral + delta, limit);
    }
    return foc_limit(pi->kp * error + pi->integral + ff, limit);
}

foc_dq_t foc_decouple(foc_dq_t current, float omega, float ld, float lq, float flux)
{
    return (foc_dq_t){-omega * lq * current.q, omega * (ld * current.d + flux)};
}

bool foc_svpwm(foc_ab_t voltage, float bus_v, foc_duty_t *out)
{
    if (!out || !isfinite(bus_v) || bus_v <= 0) return false;
    float u = voltage.alpha;
    float v = -0.5f * u + 0.866025404f * voltage.beta;
    float w = -0.5f * u - 0.866025404f * voltage.beta;
    if (!isfinite(u) || !isfinite(v) || !isfinite(w)) return false;
    float hi = fmaxf(u, fmaxf(v, w)), lo = fminf(u, fminf(v, w));
    float span = hi - lo;
    if (!isfinite(span)) return false;
    float mid = (hi + lo) * 0.5f;
    float scale = fmaxf(bus_v, span);
    *out = (foc_duty_t){0.5f + foc_limit((u - mid) / scale, 0.5f),
                        0.5f + foc_limit((v - mid) / scale, 0.5f),
                        0.5f + foc_limit((w - mid) / scale, 0.5f)};
    return true;
}
