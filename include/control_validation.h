#ifndef CONTROL_SYSTEMS_VALIDATION_H
#define CONTROL_SYSTEMS_VALIDATION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum ControlValidationFailure {
    CONTROL_VALIDATION_ATTITUDE = 1u << 0,
    CONTROL_VALIDATION_TORQUE = 1u << 1,
    CONTROL_VALIDATION_INVALID_STATE = 1u << 2,
    CONTROL_VALIDATION_STATE_MUTATION = 1u << 3,
    CONTROL_VALIDATION_MIXER_INIT = 1u << 4,
    CONTROL_VALIDATION_MIXER_ROUND_TRIP = 1u << 5,
    CONTROL_VALIDATION_INVALID_MIXER = 1u << 6
};

/** Run deterministic controller and mixer fixtures without OS or heap dependencies. */
uint32_t control_validation_run(void);

uint32_t control_validation_attitude(void);
uint32_t control_validation_mixer(void);

#ifdef __cplusplus
}
#endif

#endif
