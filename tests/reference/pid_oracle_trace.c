#include <stddef.h>
#include <stdio.h>

#include "pid.h"

int main(void) {
    const cs_pid_gains_t gains = {
        .kp = 1.7,
        .ki = 0.4,
        .kd = 0.2,
        .integrator_limit = 0.25,
        .output_limit = 1.2
    };
    const double errors[] = {0.4, 0.3, -0.2, 1.0, 1.0, -0.8, -0.1, 0.0};
    const double rates[] = {-0.1, -0.2, 0.4, 0.3, -0.5, -0.6, 0.1, 0.0};
    const double steps[] = {0.01, 0.02, 0.01, 0.05, 0.2, 0.1, 0.03, 0.01};
    cs_pid_controller_t pid;

    if (!cs_pid_init_checked(&pid, &gains)) {
        return 1;
    }
    for (size_t index = 0; index < sizeof(errors) / sizeof(errors[0]); ++index) {
        double output;
        if (!cs_pid_update_checked(&pid, errors[index], rates[index],
                                   steps[index], &output)) {
            return 2;
        }
        printf("%zu,%.17g,%.17g\n", index, output, pid.state.integrator);
    }
    return 0;
}
