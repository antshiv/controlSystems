#include <stddef.h>
#include <stdio.h>

#include "mixer.h"

static void build_plus_quad(cs_rotor_config_t rotors[4]) {
    const double arm = 0.25;
    const double drag = 0.05;
    rotors[0] = (cs_rotor_config_t){{0.0, arm, 0.0}, {0.0, 0.0, 1.0}, 1.0, 1.0, drag};
    rotors[1] = (cs_rotor_config_t){{-arm, 0.0, 0.0}, {0.0, 0.0, 1.0}, -1.0, 1.0, drag};
    rotors[2] = (cs_rotor_config_t){{0.0, -arm, 0.0}, {0.0, 0.0, 1.0}, 1.0, 1.0, drag};
    rotors[3] = (cs_rotor_config_t){{arm, 0.0, 0.0}, {0.0, 0.0, 1.0}, -1.0, 1.0, drag};
}

int main(void) {
    const cs_actuator_command_t commands[] = {
        {{0.0, 0.0, 0.0}, 4.0},
        {{0.1, -0.1, 0.02}, 4.0},
        {{-0.15, 0.08, -0.03}, 5.0}
    };
    cs_rotor_config_t rotors[4];
    cs_mixer_t mixer;
    build_plus_quad(rotors);
    if (cs_mixer_init(&mixer, rotors, 4u) != 0) {
        return 1;
    }
    for (size_t index = 0; index < sizeof(commands) / sizeof(commands[0]); ++index) {
        double omega[CS_MAX_ROTORS] = {0.0};
        if (cs_mixer_mix(&mixer, &commands[index], omega) != 0) {
            return 2;
        }
        printf("%zu,%.17g,%.17g,%.17g,%.17g\n", index,
               omega[0], omega[1], omega[2], omega[3]);
    }
    return 0;
}
