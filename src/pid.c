#include "pid.h"

#include <math.h>
#include <string.h>

#include "attitude/quaternion.h"

static void clamp_abs(double* value, double limit) {
    if (limit <= 0.0) {
        return;
    }
    if (*value > limit) {
        *value = limit;
    } else if (*value < -limit) {
        *value = -limit;
    }
}

static int finite_quaternion(const double quaternion[4]) {
    double norm_squared = 0.0;
    for (int index = 0; index < 4; ++index) {
        if (!isfinite(quaternion[index])) {
            return 0;
        }
        norm_squared += quaternion[index] * quaternion[index];
    }
    return isfinite(norm_squared) && norm_squared > 1e-14;
}

static int cs_quaternion_error(const double q_des[4],
                               const double q_cur[4],
                               double error_out[3]) {
    if (!finite_quaternion(q_des) || !finite_quaternion(q_cur)) {
        return 0;
    }

    double q_des_n[4] = {q_des[0], q_des[1], q_des[2], q_des[3]};
    double q_cur_n[4] = {q_cur[0], q_cur[1], q_cur[2], q_cur[3]};
    quaternion_normalize(q_des_n);
    quaternion_normalize(q_cur_n);

    double q_err[4];
    if (!quaternion_relative(q_cur_n, q_des_n, q_err)) {
        return 0;
    }

    error_out[0] = 2.0 * q_err[1];
    error_out[1] = 2.0 * q_err[2];
    error_out[2] = 2.0 * q_err[3];
    return 1;
}

void cs_pid_init(cs_pid_controller_t* pid, const cs_pid_gains_t* gains) {
    (void)cs_pid_init_checked(pid, gains);
}

int cs_pid_init_checked(cs_pid_controller_t* pid, const cs_pid_gains_t* gains) {
    if (!pid || !gains || !isfinite(gains->kp) || !isfinite(gains->ki) ||
        !isfinite(gains->kd) || !isfinite(gains->integrator_limit) ||
        !isfinite(gains->output_limit) || gains->integrator_limit < 0.0 ||
        gains->output_limit < 0.0) {
        return 0;
    }
    const cs_pid_controller_t initialized = {
        .gains = *gains,
        .state = {.integrator = 0.0, .prev_error = 0.0, .has_prev = 0}
    };
    *pid = initialized;
    return 1;
}

void cs_pid_reset(cs_pid_controller_t* pid) {
    if (!pid) {
        return;
    }
    pid->state.integrator = 0.0;
    pid->state.prev_error = 0.0;
    pid->state.has_prev = 0;
}

double cs_pid_update(cs_pid_controller_t* pid,
                     double error,
                     double error_rate,
                     double dt) {
    double output = 0.0;
    (void)cs_pid_update_checked(pid, error, error_rate, dt, &output);
    return output;
}

int cs_pid_update_checked(cs_pid_controller_t* pid,
                          double error,
                          double error_rate,
                          double dt,
                          double* output) {
    if (output == NULL) {
        return 0;
    }
    *output = 0.0;
    if (pid == NULL || !isfinite(error) || !isfinite(error_rate) ||
        !isfinite(dt) || dt <= 0.0) {
        return 0;
    }

    const cs_pid_gains_t* g = &pid->gains;
    cs_pid_state_t* s = &pid->state;
    if (!isfinite(g->kp) || !isfinite(g->ki) || !isfinite(g->kd) ||
        !isfinite(g->integrator_limit) || !isfinite(g->output_limit) ||
        g->integrator_limit < 0.0 || g->output_limit < 0.0 ||
        !isfinite(s->integrator) || !isfinite(s->prev_error)) {
        return 0;
    }

    double next_output = 0.0;
    double next_integrator = s->integrator + g->ki * error * dt;
    if (!isfinite(next_integrator)) {
        return 0;
    }

    next_output += g->kp * error;

    clamp_abs(&next_integrator, g->integrator_limit);
    next_output += next_integrator;

    double d_term = g->kd * error_rate;
    next_output += d_term;
    if (!isfinite(next_output)) {
        return 0;
    }

    clamp_abs(&next_output, g->output_limit);

    s->integrator = next_integrator;
    s->prev_error = error;
    s->has_prev = 1;
    *output = next_output;
    return 1;
}

void cs_attitude_pid_init(cs_attitude_pid_t* ctrl,
                          const cs_pid_gains_t gains[3],
                          double rate_weight) {
    (void)cs_attitude_pid_init_checked(ctrl, gains, rate_weight);
}

int cs_attitude_pid_init_checked(cs_attitude_pid_t* ctrl,
                                 const cs_pid_gains_t gains[3],
                                 double rate_weight) {
    if (!ctrl || !gains || !isfinite(rate_weight) || rate_weight < 0.0) {
        return 0;
    }
    cs_attitude_pid_t initialized;
    for (int i = 0; i < 3; ++i) {
        if (!cs_pid_init_checked(&initialized.axes[i], &gains[i])) {
            return 0;
        }
    }
    initialized.rate_weight = rate_weight;
    *ctrl = initialized;
    return 1;
}

void cs_attitude_pid_reset(cs_attitude_pid_t* ctrl) {
    if (!ctrl) {
        return;
    }
    for (int i = 0; i < 3; ++i) {
        cs_pid_reset(&ctrl->axes[i]);
    }
}

void cs_attitude_pid_update(cs_attitude_pid_t* ctrl,
                            const cs_attitude_setpoint_t* setpoint,
                            const cs_state_t* state,
                            double dt,
                            cs_actuator_command_t* out_cmd) {
    (void)cs_attitude_pid_update_checked(ctrl, setpoint, state, dt, out_cmd);
}

int cs_attitude_pid_update_checked(cs_attitude_pid_t* ctrl,
                                   const cs_attitude_setpoint_t* setpoint,
                                   const cs_state_t* state,
                                   double dt,
                                   cs_actuator_command_t* out_cmd) {
    if (out_cmd == NULL) {
        return 0;
    }
    memset(out_cmd, 0, sizeof(*out_cmd));
    if (ctrl == NULL || setpoint == NULL || state == NULL ||
        !isfinite(dt) || dt <= 0.0 || !isfinite(ctrl->rate_weight) ||
        ctrl->rate_weight < 0.0) {
        return 0;
    }

    double attitude_error[3];
    if (!cs_quaternion_error(setpoint->quaternion, state->quaternion, attitude_error)) {
        return 0;
    }

    cs_pid_controller_t next_axes[3];
    memcpy(next_axes, ctrl->axes, sizeof(next_axes));
    double next_torque[3];

    for (int i = 0; i < 3; ++i) {
        if (!isfinite(setpoint->angular_rate[i]) || !isfinite(state->angular_rate[i])) {
            return 0;
        }
        double rate_error = setpoint->angular_rate[i] - state->angular_rate[i];
        rate_error *= ctrl->rate_weight;
        if (!cs_pid_update_checked(&next_axes[i], attitude_error[i], rate_error, dt,
                                   &next_torque[i])) {
            return 0;
        }
    }

    memcpy(ctrl->axes, next_axes, sizeof(next_axes));
    memcpy(out_cmd->body_torque, next_torque, sizeof(next_torque));
    return 1;
}
