#include "mc_command.h"
#include "core/mc_config.h"
#include <math.h>

tCmdCfg cmd_default(eMotorState mode, const tParameter *p) {
    tCmdCfg cfg = {.mode = mode};
    if (mode == MOTOR_MIT_MODE) {
        cfg.config.mit.kp = p->mit_kp;
        cfg.config.mit.kd = p->mit_kd;
    }
    return cfg;
}

bool cmd_sl_ready(const tParameter *p, bool flux_calibration) {
    return p->motor_rs > 0 && p->motor_ld > 0 && p->motor_lq > 0 &&
           (flux_calibration || p->motor_psif > 0) &&
           fabsf(p->motor_lq - p->motor_ld) >= 0.05f * (p->motor_lq + p->motor_ld);
}

bool cmd_config_valid(const tCmdCfg *cmd, const tParameter *p) {
    if (!mc_mode_is_active(cmd->mode))
        return false;
    if (cmd->mode == MOTOR_MIT_MODE &&
        (!isfinite(cmd->config.mit.kp) || !isfinite(cmd->config.mit.kd)))
        return false;
    if (cmd->mode == MOTOR_OPENLOOP)
        return true;
    if (!(p->dclkp > 0 || p->dclki > 0 || p->qclkp > 0 || p->qclki > 0))
        return false;
    if (p->sensorless > SENSORLESS_HFISMO) return false;
    // A single-axis RL fit can seed Ld == Lq. A bounded stationary probe
    // measures the actual response without granting permission to run.
    if (cmd->sl_probe) return cmd->mode == MOTOR_CURRENT_MODE &&
        p->motor_rs > 0 && p->motor_ld > 0 && p->motor_lq > 0 &&
        (p->dclkp > 0 || p->dclki > 0) && (p->qclkp > 0 || p->qclki > 0);
    if (p->rotor_enc == ENC_NONE || (p->rotor_enc == ENC_ABI && p->sensorless == SENSORLESS_HFISMO)) {
        if (p->sensorless != SENSORLESS_HFISMO ||
            (p->rotor_enc == ENC_NONE && cmd->mode != MOTOR_SPEED_MODE && cmd->mode != MOTOR_CURRENT_MODE) ||
            !cmd_sl_ready(p, cmd->flux_calibration)) return false;
    }
    if (cmd->mode == MOTOR_SPEED_MODE || cmd->mode == MOTOR_POSITION_MODE) {
        if (!(p->dclkp > 0 || p->dclki > 0) || !(p->qclkp > 0 || p->qclki > 0))
            return false;
        bool velocity_pi = p->vlkp > 0 || p->vlki > 0;
        if (cmd->mode == MOTOR_POSITION_MODE)
            return (p->plkp > 0 || p->plki > 0) &&
                   (p->pos_pidmode == POS_PID_PC || velocity_pi);
        // Zero caps select the configured limits. Flux calibration uses its own PI.
        return (cmd->flux_calibration || velocity_pi) &&
               isfinite(cmd->calibration_speed) && cmd->calibration_speed >= 0 &&
               isfinite(cmd->speed_current_cap) && cmd->speed_current_cap >= 0 &&
               isfinite(cmd->acceleration_cap) && cmd->acceleration_cap >= 0 &&
               (!cmd->flux_calibration || (cmd->speed_current_cap > 0 && cmd->acceleration_cap > 0));
    }
    if (cmd->mode == MOTOR_MIT_MODE ||
        (cmd->mode == MOTOR_CURRENT_MODE && cmd->config.torque_control))
        return mc_torque_constant(p) > 0.0f;
    return true;
}

bool cmd_value_valid(const tCmdValue *cmd) {
    switch (cmd->mode) {
    case MOTOR_OPENLOOP:
        return isfinite(cmd->value.openloop.value) && isfinite(cmd->value.openloop.duty);
    case MOTOR_CURRENT_MODE:
        return isfinite(cmd->value.current);
    case MOTOR_SPEED_MODE:
        return isfinite(cmd->value.vel);
    case MOTOR_POSITION_MODE:
        return isfinite(cmd->value.position.pos);
    case MOTOR_MIT_MODE:
        return isfinite(cmd->value.mit.pos) && isfinite(cmd->value.mit.vel) &&
               isfinite(cmd->value.mit.tau_ff);
    default:
        return false;
    }
}
