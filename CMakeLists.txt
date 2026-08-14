cmake_minimum_required(VERSION 3.15)
project(control_systems C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(CS_BUILD_TESTS "Build control systems tests" ON)

add_compile_definitions(_GNU_SOURCE)

set(ATTITUDE_MATH_DIR "${CMAKE_CURRENT_SOURCE_DIR}/external/attitudeMathLibrary")

if(EXISTS "${ATTITUDE_MATH_DIR}/CMakeLists.txt")
    if(NOT TARGET attitude)
        add_subdirectory(${ATTITUDE_MATH_DIR} ${CMAKE_BINARY_DIR}/attitudeMathLibrary)
    endif()
    set(HAVE_ATTITUDE 1)
else()
    set(HAVE_ATTITUDE 0)
endif()

set(CS_SOURCES
    src/pid.c
    src/mixer.c
    src/validation.c
)

add_library(control_systems STATIC ${CS_SOURCES})
target_include_directories(control_systems PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(HAVE_ATTITUDE)
    target_link_libraries(control_systems PUBLIC attitude)
    target_include_directories(control_systems PUBLIC ${ATTITUDE_MATH_DIR}/include)
endif()

target_link_libraries(control_systems PUBLIC m)

add_executable(attitude_hold_example examples/attitude_hold/main.c)
target_link_libraries(attitude_hold_example PRIVATE control_systems m)

if(CS_BUILD_TESTS)
    enable_testing()
    add_executable(test_pid tests/test_pid.c)
    target_link_libraries(test_pid PRIVATE control_systems m)
    add_test(NAME test_pid COMMAND test_pid)

    add_executable(test_mixer tests/test_mixer.c)
    target_link_libraries(test_mixer PRIVATE control_systems m)
    add_test(NAME test_mixer COMMAND test_mixer)

    add_executable(test_control_validation tests/test_control_validation.c)
    target_link_libraries(test_control_validation PRIVATE control_systems m)
    add_test(NAME test_control_validation COMMAND test_control_validation)

    find_program(OCTAVE_EXECUTABLE octave)
    if(OCTAVE_EXECUTABLE)
        add_executable(pid_oracle_trace tests/reference/pid_oracle_trace.c)
        target_link_libraries(pid_oracle_trace PRIVATE control_systems m)

        add_executable(mixer_oracle_trace tests/reference/mixer_oracle_trace.c)
        target_link_libraries(mixer_oracle_trace PRIVATE control_systems m)

        add_test(
            NAME test_octave_pid_mixer_parity
            COMMAND ${OCTAVE_EXECUTABLE} --quiet --no-gui
                    ${CMAKE_CURRENT_SOURCE_DIR}/tests/reference/test_octave_control_parity.m
                    $<TARGET_FILE:pid_oracle_trace>
                    $<TARGET_FILE:mixer_oracle_trace>
        )
    endif()
endif()
