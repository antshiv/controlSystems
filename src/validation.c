#include "control_validation.h"

#include <math.h>
#include <string.h>

#include "mixer.h"
#include "pid.h"

static int close_to(double actual, double expected, double tolerance) {
    return fabs(actual - expected) <= tolerance;
}

static void build_plus_quad(cs_rotor_config_t rotors[4]) {
    const double arm = 0.25;
    const double thrust_coeff = 1.0;
    const double torque_coeff = 0.05;

    rotors[0] = (cs_rotor_config_t){
        .position = {0.0, arm, 0.0}, .axis = {0.0, 0.0, 1.0},
        .direction = 1.0, .thrust_coeff = thrust_coeff, .torque_coeff = torque_coeff};
    rotors[1] = (cs_rotor_config_t){
        .position = {-arm, 0.0, 0.0}, .axis = {0.0, 0.0, 1.0},
        .direction = -1.0, .thrust_coeff = thrust_coeff, .torque_coeff = torque_coeff};
    rotors[2] = (cs_rotor_config_t){
        .position = {0.0, -arm, 0.0}, .axis = {0.0, 0.0, 1.0},
        .direction = 1.0, .thrust_coeff = thrust_coeff, .torque_coeff = torque_coeff};
    rotors[3] = (cs_rotor_config_t){
        .position = {arm, 0.0, 0.0}, .axis = {0.0, 0.0, 1.0},
        .direction = -1.0, .thrust_coeff = thrust_coeff, .torque_coeff = torque_coeff};
}

uint32_t control_validation_attitude(void) {
    const double pi = 3.14159265358979323846;
    const double angle = 10.0 * pi / 180.0;
    const cs_pid_gains_t gains[3] = {
        {2.0, 0.0, 0.0, 10.0, 10.0},
        {2.0, 0.0, 0.0, 10.0, 10.0},
        {1.0, 0.0, 0.5, 10.0, 10.0}
    };
    cs_attitude_pid_t controller;
    if (!cs_attitude_pid_init_checked(&controller, gains, 1.0)) {
        return CONTROL_VALIDATION_ATTITUDE;
    }

    cs_state_t state = {
        .quaternion = {1.0, 0.0, 0.0, 0.0},
        .angular_rate = {0.01, -0.02, 0.1}
    };
    const cs_attitude_setpoint_t setpoint = {
        .quaternion = {cos(angle / 2.0), sin(angle / 2.0), 0.0, 0.0},
        .angular_rate = {0.0, 0.0, 0.0}
    };
    cs_actuator_command_t command;
    uint32_t failures = 0;

    if (!cs_attitude_pid_update_checked(&controller, &setpoint, &state, 0.01, &command)) {
        return CONTROL_VALIDATION_ATTITUDE;
    }
    if (!close_to(command.body_torque[0], 4.0 * sin(angle / 2.0), 1e-12) ||
        !close_to(command.body_torque[1], 0.0, 1e-12) ||
        !close_to(command.body_torque[2], -0.05, 1e-12)) {
        failures |= CONTROL_VALIDATION_TORQUE;
    }

    const cs_attitude_pid_t before = controller;
    state.quaternion[0] = 0.0;
    if (cs_attitude_pid_update_checked(&controller, &setpoint, &state, 0.01, &command) ||
        command.body_torque[0] != 0.0 || command.body_torque[1] != 0.0 ||
        command.body_torque[2] != 0.0 || command.collective_thrust != 0.0) {
        failures |= CONTROL_VALIDATION_INVALID_STATE;
    }
    if (memcmp(&before, &controller, sizeof(controller)) != 0) {
        failures |= CONTROL_VALIDATION_STATE_MUTATION;
    }
    return failures;
}

uint32_t control_validation_mixer(void) {
    cs_rotor_config_t rotors[4];
    cs_mixer_t mixer;
    cs_actuator_command_t requested = {
        .body_torque = {0.1, -0.1, 0.02},
        .collective_thrust = 4.0
    };
    cs_actuator_command_t actual;
    double omega[CS_MAX_ROTORS] = {0.0};
    uint32_t failures = 0;

    build_plus_quad(rotors);
    if (cs_mixer_init(&mixer, rotors, 4) != 0) {
        return CONTROL_VALIDATION_MIXER_INIT;
    }
    if (cs_mixer_mix(&mixer, &requested, omega) != 0) {
        failures |= CONTROL_VALIDATION_MIXER_ROUND_TRIP;
    } else {
        if (cs_mixer_eval_checked(&mixer, omega, &actual) != 0 ||
            !close_to(actual.collective_thrust, requested.collective_thrust, 1e-12)) {
            failures |= CONTROL_VALIDATION_MIXER_ROUND_TRIP;
        }
        for (int axis = 0; axis < 3; ++axis) {
            if (!close_to(actual.body_torque[axis], requested.body_torque[axis], 1e-12)) {
                failures |= CONTROL_VALIDATION_MIXER_ROUND_TRIP;
            }
        }
    }

    requested.collective_thrust = NAN;
    if (cs_mixer_mix(&mixer, &requested, omega) != -2) {
        failures |= CONTROL_VALIDATION_INVALID_MIXER;
    }
    return failures;
}

uint32_t control_validation_run(void) {
    return control_validation_attitude() | control_validation_mixer();
}
