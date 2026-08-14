args = argv();
if (numel(args) != 2)
  error("expected PID and mixer trace executable paths");
endif

function data = run_trace(path)
  output_file = tempname();
  [status, output] = system(["\"", path, "\" > \"", output_file, "\""]);
  if (status != 0)
    error("trace executable failed: %s", output);
  endif
  data = dlmread(output_file, ",");
  unlink(output_file);
endfunction

pid_actual = run_trace(args{1});
errors = [0.4, 0.3, -0.2, 1.0, 1.0, -0.8, -0.1, 0.0];
rates = [-0.1, -0.2, 0.4, 0.3, -0.5, -0.6, 0.1, 0.0];
steps = [0.01, 0.02, 0.01, 0.05, 0.2, 0.1, 0.03, 0.01];
integrator = 0.0;
pid_expected = zeros(8, 3);
for index = 1:8
  integrator += 0.4 * errors(index) * steps(index);
  integrator = min(0.25, max(-0.25, integrator));
  output = 1.7 * errors(index) + integrator + 0.2 * rates(index);
  output = min(1.2, max(-1.2, output));
  pid_expected(index, :) = [index - 1, output, integrator];
endfor

arm = 0.25;
drag = 0.05;
B = [ arm, 0.0, -arm, 0.0;
      0.0, arm, 0.0, -arm;
      drag, -drag, drag, -drag;
      1.0, 1.0, 1.0, 1.0 ];
commands = [0.0, 0.0, 0.0, 4.0;
            0.1, -0.1, 0.02, 4.0;
            -0.15, 0.08, -0.03, 5.0];
mixer_expected = zeros(3, 5);
for index = 1:3
  omega_squared = pinv(B) * commands(index, :)';
  omega = sqrt(max(0.0, omega_squared));
  mixer_expected(index, :) = [index - 1, omega'];
endfor
mixer_actual = run_trace(args{2});

pid_error = max(abs(pid_actual(:) - pid_expected(:)));
mixer_error = max(abs(mixer_actual(:) - mixer_expected(:)));
if (pid_error > 2e-12 || mixer_error > 2e-12)
  error("control parity failed: pid=%.3e mixer=%.3e", pid_error, mixer_error);
endif
printf("Octave control parity PASS: pid=%.3e mixer=%.3e\n", pid_error, mixer_error);
