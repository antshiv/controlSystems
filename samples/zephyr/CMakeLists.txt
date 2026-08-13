cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(control_validation)

set(CONTROL_ROOT ${CMAKE_CURRENT_LIST_DIR}/../..)
set(ATTITUDE_ROOT ${CONTROL_ROOT}/external/attitudeMathLibrary)

target_include_directories(app PRIVATE
    ${CONTROL_ROOT}/include
    ${ATTITUDE_ROOT}/include
)
target_sources(app PRIVATE
    src/main.c
    ${CONTROL_ROOT}/src/pid.c
    ${CONTROL_ROOT}/src/mixer.c
    ${CONTROL_ROOT}/src/validation.c
    ${ATTITUDE_ROOT}/src/euler.c
    ${ATTITUDE_ROOT}/src/dcm.c
    ${ATTITUDE_ROOT}/src/quaternion.c
    ${ATTITUDE_ROOT}/src/vector3.c
    ${ATTITUDE_ROOT}/src/attitude_utils.c
)
