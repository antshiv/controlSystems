#include <stdint.h>
#include <stdio.h>

#include "control_validation.h"

int main(void) {
    printf("CONTROL_VALIDATION attitude begin\n");
    uint32_t failures = control_validation_attitude();
    printf("CONTROL_VALIDATION attitude end mask=0x%08x\n", (unsigned int)failures);
    printf("CONTROL_VALIDATION mixer begin\n");
    failures |= control_validation_mixer();
    printf("CONTROL_VALIDATION mixer end mask=0x%08x\n", (unsigned int)failures);
    if (failures == 0u) {
        printf("CONTROL_VALIDATION PASS\n");
        return 0;
    }
    printf("CONTROL_VALIDATION FAIL mask=0x%08x\n", (unsigned int)failures);
    return 1;
}
