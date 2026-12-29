#include "control/joint_compliance.h"
#include "control/foc_core.h"

float joint_torque(joint_target_t target, float q, float dq, float max_nm)
{
    if (target.kp < 0 || target.kd < 0) return 0;
    float tau = target.kp * (target.q - q) + target.kd * (target.dq - dq);
    return foc_limit(tau + target.tau_ff, max_nm);
}
