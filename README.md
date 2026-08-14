# Control Systems

`controlSystems` is a C numerical library for attitude PID control and
multirotor control allocation. It consumes explicit state and setpoint values;
state estimation, sensor drivers, actuator protocols, RTOS integration, and
airframe policy belong to integration repositories.

## Validated Surface

- Discrete parallel PID using externally supplied error and error rate.
- Explicit integration timestep, integral clamp, and output clamp.
- Three-axis quaternion attitude-error PID.
- Rotor geometry to body-wrench allocation for up to eight rotors.
- Pseudoinverse mixing and forward wrench evaluation.
- Checked APIs that reject invalid gains, state, geometry, timing, and speeds.
- Independent GNU Octave parity for PID recurrence and plus-quad allocation.
- Deterministic heap-free fixtures suitable for host and embedded integration.

The repository does not currently implement accepted LQR, MPC, or H-infinity
controllers. Empty historical source placeholders are excluded from the
default library and are not advertised as capabilities.

## Build And Test

```bash
git clone --recursive https://github.com/antshiv/controlSystems.git
cd controlSystems
cmake -S . -B build \
  -DCS_BUILD_TESTS=ON \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_C_FLAGS="-Wall -Wextra -Wpedantic -Werror"
cmake --build build
ctest --test-dir build --output-on-failure
```

Debug is intentional for the strict test build because inherited tests use C
assertions that must not be compiled out. Octave parity is enabled
automatically when `octave` is available; the C library does not depend on it.

## Numerical Contract

The accepted scalar controller is:

```text
I[k] = clamp(I[k-1] + Ki * error[k] * dt)
u[k] = clamp(Kp * error[k] + I[k] + Kd * error_rate[k])
```

`error_rate` is supplied by the caller. The implementation does not estimate a
derivative from `prev_error`. In attitude control, quaternion orientation error
and scaled angular-rate error feed the three PID axes.

The mixer constructs an allocation matrix from rotor position, thrust axis,
spin direction, thrust coefficient, and reaction-torque coefficient. It maps
the requested body wrench into squared rotor speeds through a pseudoinverse.

## Known Boundary

Negative squared-speed requests are currently clipped to zero. The resulting
motor command may therefore no longer reproduce an infeasible requested
wrench. Constrained allocation, motor limits, prioritization, and desaturation
must be implemented and independently validated before flight use.

## Documentation

- [Compiled documentation site](https://antshiv.github.io/controlSystems/)
- [Control architecture](https://antshiv.github.io/controlSystems/architecture.html)
- [Numerical validation](https://antshiv.github.io/controlSystems/validation.html)
- [Generated C API](https://antshiv.github.io/controlSystems/api.html)

## Dependencies

- [attitudeMathLibrary](https://github.com/antshiv/attitudeMathLibrary), pinned
  as a Git submodule.
- CMake 3.15 or newer.
- A C99 compiler and the standard C math library.

## License

The repository does not currently contain a license file. Until one is added,
no open-source permission should be inferred from this source being public.
