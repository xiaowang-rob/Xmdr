#pragma once

/* Joint-side SI units: rad, rad/s, Nm/rad, Nm*s/rad, Nm. */
typedef struct { float q, dq, kp, kd, tau_ff; } joint_target_t;
float joint_torque(joint_target_t target, float q, float dq, float max_nm);
