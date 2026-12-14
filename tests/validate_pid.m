function res = validate_pid(ctrl)
%VALIDATE_PID Numerical checks for the shared filtered-PID implementation.

if nargin < 1 || isempty(ctrl)
    ctrl = pid_design(params());
end
p = ctrl.parameters;
road = make_bump(p);

assert(strcmp(ctrl.name, 'PID') && strcmp(ctrl.type, 'pid'));
assert(all(isfinite([ctrl.Kp, ctrl.Ki, ctrl.Kd, ctrl.Tf])));
assert(all([ctrl.Kp, ctrl.Ki, ctrl.Kd, ctrl.Tf] > 0));
assert(all(real(ctrl.poles) < 0), 'The selected linear closed loop is unstable.');
assert(ctrl.margins.gm_dB > 0, 'The gain margin must be positive.');
assert(ctrl.margins.pm_deg > 0, 'The phase margin must be positive.');
assert(strcmp(ctrl.antiwindup.method, 'backcalculation'));

legacyPlant = model1(p);
sharedPlant = quarter_car_displacement(p);
assert(isequal(legacyPlant.A, sharedPlant.A));
assert(isequal(legacyPlant.C, sharedPlant.C));
assert(isequal(legacyPlant.D, sharedPlant.D));
assert(sharedPlant.C(3, 3) == p.kt && sharedPlant.D(3, 2) == -p.kt);
legacyRoad = bump_road(p);
sharedRoad = make_bump(p);
assert(isequal(legacyRoad.t, sharedRoad.t));
assert(isequal(legacyRoad.zr, sharedRoad.zr));
assert(isequal(legacyRoad.zr_dot, sharedRoad.zr_dot));

passive = ctrl.simulate_passive(road);
linear = ctrl.simulate_linear(road, 'PID linear check');
limited = ctrl.simulate_limited(road, true, 'PID limited check', p);
repeated = ctrl.simulate_limited(road, true, 'PID repeatability check', p);

n = numel(road.t);
assert(isequal(size(passive.x), [n, 4]));
assert(isequal(size(linear.x), [n, 4]));
assert(isequal(size(limited.x), [n, 4]));
assert(isequal(size(linear.controllerStates), [n, 2]));
assert(isequal(size(limited.controllerStates), [n, 2]));
assert(all(isfinite(limited.outputs), 'all'));
assert(all(isfinite(limited.controllerStates), 'all'));
assert(norm(limited.x(1, :)) == 0 && norm(limited.controllerStates(1, :)) == 0);
assert(abs(limited.travel(1)) == 0 && abs(limited.accel(1)) == 0);
assert(max(abs(limited.u)) <= p.force_max + 1e-9);
assert(max(abs(passive.u)) == 0);
assert(max(abs(limited.totalTyreLoad - (p.static_load - limited.dFt))) < 1e-9);
assert(norm(limited.travel - repeated.travel, Inf) < 1e-12);
assert(norm(limited.u - repeated.u, Inf) < 1e-12);

pDemo = p;
pDemo.force_max = min(p.force_max, max(1, 0.25 * max(abs(linear.u))));
withoutAW = ctrl.simulate_limited(road, false, 'PID without AW check', pDemo);
withAW = ctrl.simulate_limited(road, true, 'PID with AW check', pDemo);
assert(max(abs(withoutAW.u)) <= pDemo.force_max + 1e-9);
assert(max(abs(withAW.u)) <= pDemo.force_max + 1e-9);
assert(all(isfinite(withoutAW.outputs), 'all'));
assert(all(isfinite(withAW.outputs), 'all'));
assert(max(abs(withAW.controllerStates(:, 1))) < 1, ...
    'Derivative clipping must not load the integral force.');
% No saturation, integral windup, and derivative clipping with either sign of I.
assert(pid_antiwindup(1000, 500, 2000, 0.05) == 0);
assert(abs(pid_antiwindup(1000, 1500, 2000, 0.05) + 500 / 0.05) < 1e-6);
assert(abs(pid_antiwindup(3000, 100, 2000, 0.05) + 100 / 0.05) < 1e-6);
assert(abs(pid_antiwindup(3000, -100, 2000, 0.05) - 100 / 0.05) < 1e-6);
assert(pid_antiwindup(3000, 0, 2000, 0.05) == 0);

res = struct('pass', true, 'gains', [ctrl.Kp, ctrl.Ki, ctrl.Kd], ...
    'poles', ctrl.poles, 'margins', ctrl.margins, ...
    'optimizer_exitflag', ctrl.evidence.optimizer.exitflag, ...
    'peak_force_N', max(abs(limited.u)), ...
    'rms_travel_m', sqrt(trapz(road.t, limited.travel.^2) / (road.t(end) - road.t(1))), ...
    'rms_acceleration_m_s2', sqrt(trapz(road.t, limited.accel.^2) / ...
    (road.t(end) - road.t(1))));
fprintf('\nPID validation: PASS (%d evaluated gain candidates).\n', ...
    height(ctrl.evidence.gain_sets));
fprintf('Optimizer exit flag: %d (positive indicates convergence).\n', ...
    res.optimizer_exitflag);
fprintf('Peak applied force: %.6g N; RMS travel: %.6g m; RMS acceleration: %.6g m/s^2.\n', ...
    res.peak_force_N, res.rms_travel_m, res.rms_acceleration_m_s2);
end
