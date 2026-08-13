#include <stdint.h>
#include <stdio.h>

#include "control_validation.h"

int main(void) {
    const uint32_t failures = control_validation_run();
    if (failures != 0u) {
        printf("FAIL: control validation mask=0x%08x\n", (unsigned int)failures);
        return 1;
    }
    printf("PASS: deterministic control contracts\n");
    return 0;
}
