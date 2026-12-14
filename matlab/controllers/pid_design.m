function ctrl = pid_design(p)
%PID_DESIGN Tune and analyse the filtered suspension-travel PID controller.
%   The implementation uses base MATLAB only. Tuning and nominal evaluation
%   use make_bump(p), so the resulting metrics are in-sample design evidence.

if nargin < 1 || isempty(p)
    p = params();
end

cfg = p.pid;
cfg.weights = p.cost.weights;               % shared objective (params.m)
cfg.travel_scale = p.cost.travel_scale;
cfg.acceleration_scale = p.cost.accel_scale;
cfg.tyre_scale_fraction = p.cost.tyre_scale_fraction;
model = simulation_model(p);
road = make_bump(p);

[gains, tuning_table, optimizer] = tune_pid(model, road, cfg);
closed_loop = closed_model(model, gains);
poles = eig(closed_loop.A);
assert(all(real(poles) < 0), 'pid_design:UnstableDesign', ...
    'The selected unsaturated PID closed loop is not stable.');

ctrl = struct();
ctrl.name = 'PID';
ctrl.type = 'pid';
ctrl.Kp = gains.Kp;
ctrl.Ki = gains.Ki;
ctrl.Kd = gains.Kd;
ctrl.Tf = gains.Tf;
ctrl.antiwindup = struct('method', 'backcalculation', ...
    'Kb', 1 / cfg.Taw, 'tracking_time', cfg.Taw);
ctrl.poles = poles;
ctrl.margins = loop_margins(model, gains);
ctrl.evidence = struct( ...
    'tuning', 'Local log-gain fminsearch on the shared nominal bump', ...
    'gain_sets', tuning_table, ...
    'optimizer', optimizer, ...
    'weights', cfg.weights, ...
    'in_sample', true);
ctrl.parameters = p;
ctrl.closed_loop = closed_loop;
ctrl.frequency = frequency_response(model, gains);

ctrl.simulate_passive = @(r) simulate_linear( ...
    passive_model(model), model, r, 'Passive reference');
ctrl.simulate_linear = @(r, name) simulate_linear( ...
    closed_loop, model, r, name);
ctrl.simulate_limited = @(r, antiwindup, name, parameters) ...
    simulate_limited(simulation_model(parameters), gains, r, cfg, ...
    antiwindup, name);

fprintf('Selected PID gains: Kp = %.6g N/m, Ki = %.6g N/(m s), Kd = %.6g N s/m.\n', ...
    ctrl.Kp, ctrl.Ki, ctrl.Kd);
fprintf('Derivative filter Tf = %.6g s; anti-windup tracking time = %.6g s.\n', ...
    ctrl.Tf, cfg.Taw);
fprintf('Loop margins: gain = %.6g dB at %.6g rad/s; phase = %.6g deg at %.6g rad/s.\n', ...
    ctrl.margins.gm_dB, ctrl.margins.wgm, ...
    ctrl.margins.pm_deg, ctrl.margins.wpm);
end

function model = simulation_model(p)
model = quarter_car_displacement(p);
model.ms = p.ms;
model.mu = p.mu;
model.g = p.g;
model.Fmax = p.force_max;
model.tmax = p.travel_max;
end

function sys = passive_model(model)
sys = struct('A', model.A, 'B', model.E, ...
    'C', [model.C; zeros(1, 4)], 'D', [model.D(:, 2); 0]);
end

function sys = closed_model(model, c)
cy = model.C(1, :);
force_row = [-(c.Kp + c.Kd / c.Tf) * cy, 1, -c.Kd / c.Tf];
ac = zeros(6);
ac(1:4, :) = [model.A, zeros(4, 2)] + model.B * force_row;
ac(5, 1:4) = -c.Ki * cy;
ac(6, 1:4) = -cy / c.Tf;
ac(6, 6) = -1 / c.Tf;
outputs = [model.C, zeros(3, 2)] + model.D(:, 1) * force_row;
sys = struct('A', ac, 'B', [model.E; 0; 0], ...
    'C', [outputs; force_row], 'D', [model.D(:, 2); 0]);
end

function d = simulate_linear(sys, model, road, name)
n = size(sys.A, 1);
dt = road.t(2) - road.t(1);
m = zeros(n + 2);
m(1:n, 1:n) = sys.A;
m(1:n, n + 1) = sys.B;
m(n + 1, n + 2) = 1;
h = expm(m * dt);
phi = h(1:n, 1:n);
gamma1 = h(1:n, n + 2) / dt;
gamma0 = h(1:n, n + 1) - gamma1;
state = zeros(numel(road.t), n);
x = zeros(n, 1);
for k = 1:numel(road.t) - 1
    x = phi * x + gamma0 * road.zr(k) + gamma1 * road.zr(k + 1);
    state(k + 1, :) = x';
end
y = state * sys.C' + road.zr * sys.D';
d = pack_result(model, road, state(:, 1:4), y(:, 4), y(:, 4), name);
d.controllerStates = state(:, 5:end);
end

function d = simulate_limited(model, c, road, cfg, antiwindup, name)
dt = road.t(2) - road.t(1);
options = odeset('RelTol', 1e-7, 'AbsTol', 1e-9, 'MaxStep', dt);
solution = ode15s(@rhs, [road.t(1), road.t(end)], zeros(6, 1), options);
state = deval(solution, road.t)';
error_signal = -state(:, 1:4) * model.C(1, :)';
request = c.Kp * error_signal + state(:, 5) + ...
    (c.Kd / c.Tf) * (error_signal - state(:, 6));
apply = max(-model.Fmax, min(model.Fmax, request));
d = pack_result(model, road, state(:, 1:4), request, apply, name);
d.controllerStates = state(:, 5:6);

    function dx = rhs(time, x)
        zr_now = interp1(road.t, road.zr, time, 'linear', 0);
        e = -model.C(1, :) * x(1:4);
        pd = c.Kp * e + (c.Kd / c.Tf) * (e - x(6));
        requested = pd + x(5);
        applied = max(-model.Fmax, min(model.Fmax, requested));
        integral_dot = c.Ki * e;
        if antiwindup
            integral_dot = integral_dot + ...
                pid_antiwindup(pd, x(5), model.Fmax, cfg.Taw);
        end
        dx = [model.A * x(1:4) + model.B * applied + model.E * zr_now; ...
            integral_dot; (e - x(6)) / c.Tf];
    end
end

function d = pack_result(model, road, x, requested, applied, name)
y = x * model.C' + [applied, road.zr] * model.D';
d = struct('name', name, 't', road.t, 'x', x, 'outputs', y, ...
    'travel', y(:, 1), 'accel', y(:, 2), 'dFt', y(:, 3), ...
    'uRequested', requested, 'u', applied);
d.totalTyreLoad = (model.ms + model.mu) * model.g - d.dFt;   % tyre force on wheel = -kt*x3, so contact load = static - kt*x3
d.saturated = abs(requested - applied) > 1e-6 * max(model.Fmax, 1);
end

function [best, tuning_table, info] = tune_pid(model, road, cfg)
history = struct([]);
options = optimset('Display', 'off', ...
    'MaxIter', cfg.max_iterations, 'MaxFunEvals', cfg.max_evaluations, ...
    'TolX', 1e-3, 'TolFun', 1e-5);
[theta, cost, exitflag, output] = fminsearch(@objective, log(cfg.initial_gains), options);
tuning_table = struct2table(history);
eligible = find(tuning_table.Stable & tuning_table.Feasible & isfinite(tuning_table.Score));
if isempty(eligible)
    eligible = find(tuning_table.Stable & isfinite(tuning_table.Score));
    assert(~isempty(eligible), 'pid_design:NoStableGains', ...
        'No stable gains found; inspect the tuning history.');
    warning('pid_design:InfeasibleDesign', ...
        'No stable candidate satisfies every nominal-road limit; using the best penalized design.');
end
[~, j] = min(tuning_table.Score(eligible));
chosen = eligible(j);
best = struct('Kp', tuning_table.Kp(chosen), ...
    'Ki', tuning_table.Ki(chosen), 'Kd', tuning_table.Kd(chosen), 'Tf', cfg.Tf);
info = struct('theta', theta, 'cost', cost, 'exitflag', exitflag, ...
    'output', output, 'selectedEvaluation', chosen);
g = [best.Kp, best.Ki, best.Kd];
if any(g < 1.05 * cfg.gain_lower | g > 0.95 * cfg.gain_upper)
    warning('pid_design:GainNearBound', ...
        'At least one selected gain is near a search bound.');
end

    function score = objective(theta_try)
        outside = max(log(cfg.gain_lower) - theta_try, 0) + ...
            max(theta_try - log(cfg.gain_upper), 0);
        if any(outside > 0)
            score = 1e6 + 1e4 * sum(outside.^2);
            return;
        end
        gain_try = exp(theta_try);
        c = struct('Kp', gain_try(1), 'Ki', gain_try(2), ...
            'Kd', gain_try(3), 'Tf', cfg.Tf);
        sys = closed_model(model, c);
        max_pole = max(real(eig(sys.A)));
        stable = max_pole < -1e-8;
        feasible = false;
        raw_cost = Inf;
        if stable
            d = simulate_linear(sys, model, road, 'Tuning candidate');
            scales = [cfg.travel_scale, cfg.acceleration_scale, ...
                cfg.tyre_scale_fraction * (model.ms + model.mu) * model.g, model.Fmax];
            normalized = [d.outputs, d.u] ./ scales;
            mean_squares = trapz(road.t, normalized.^2, 1) / ...
                (road.t(end) - road.t(1));
            raw_cost = sum(cfg.weights .* mean_squares);
            violations = [max(abs(d.travel)) / model.tmax - 1, ...
                max(abs(d.u)) / model.Fmax - 1, ...
                -min(d.totalTyreLoad) / ((model.ms + model.mu) * model.g)];
            feasible = all(violations(1:2) <= 1e-6) && min(d.totalTyreLoad) > 0;
            score = raw_cost + 1000 * sum(max(violations, 0).^2);
            if ~isfinite(score)
                score = 1e6;
            end
        else
            score = 1e6 + 1e4 * max(0, max_pole)^2;
        end
        row = struct('Evaluation', numel(history) + 1, ...
            'Kp', c.Kp, 'Ki', c.Ki, 'Kd', c.Kd, 'Tf_s', c.Tf, ...
            'MaxRealPole', max_pole, 'Stable', stable, 'Feasible', feasible, ...
            'Cost', raw_cost, 'Score', score);
        if isempty(history)
            history = row;
        else
            history(end + 1) = row;
        end
    end
end

function response = frequency_response(model, c)
w = logspace(-1, 3, 500)';
z = 1i * w;
g1 = zeros(size(w));
g2 = g1;
for k = 1:numel(w)
    resolvent = z(k) * eye(4) - model.A;
    g1(k) = model.C(1, :) * (resolvent \ model.B) + model.D(1, 1);
    g2(k) = model.C(1, :) * (resolvent \ model.E) + model.D(1, 2);
end
controller = c.Kp + c.Ki ./ z + c.Kd * z ./ (c.Tf * z + 1);
response = struct('w', w, 'G1', g1, 'G2', g2, ...
    'controller', controller, 'Troad', g2 ./ (1 + g1 .* controller));
end

function margins = loop_margins(model, c)
% Include the slow integral crossing near Ki/ks and both resonances.
w = logspace(-7, 5, 16001)';
loop = zeros(size(w));
for k = 1:numel(w)
    loop(k) = loop_at(model, c, w(k));
end
log_w = log(w);
log_mag = log10(abs(loop));
phase = unwrap(angle(loop));

gain_cross = crossings(log_mag);
pm_values = [];
wpm_values = [];
for k = gain_cross'
    fraction = -log_mag(k) / (log_mag(k + 1) - log_mag(k));
    wc = exp(log_w(k) + fraction * (log_w(k + 1) - log_w(k)));
    phase_at_cross = phase(k) + fraction * (phase(k + 1) - phase(k));
    pm_values(end + 1) = 180 + 180 / pi * phase_at_cross; %#ok<AGROW>
    wpm_values(end + 1) = wc; %#ok<AGROW>
end

imaginary = imag(loop);
phase_cross = crossings(imaginary);
gm_values = [];
wgm_values = [];
for k = phase_cross'
    if imaginary(k + 1) == imaginary(k)
        continue;
    end
    fraction = -imaginary(k) / (imaginary(k + 1) - imaginary(k));
    wc = exp(log_w(k) + fraction * (log_w(k + 1) - log_w(k)));
    loop_at_cross = loop_at(model, c, wc);
    if real(loop_at_cross) < 0
        gm_values(end + 1) = -20 * log10(abs(loop_at_cross)); %#ok<AGROW>
        wgm_values(end + 1) = wc; %#ok<AGROW>
    end
end

if isempty(gm_values)
    margins.gm_dB = Inf;
    margins.wgm = NaN;
else
    [margins.gm_dB, index] = min(gm_values);
    margins.wgm = wgm_values(index);
end
margins.gain_crossovers = wpm_values;
margins.phase_margins = pm_values;
if isempty(pm_values)
    margins.pm_deg = Inf;
    margins.wpm = NaN;
else
    [margins.pm_deg, index] = min(pm_values);
    margins.wpm = wpm_values(index);
end
end

function indices = crossings(values)
indices = find(values(1:end - 1) .* values(2:end) < 0);
end

function value = loop_at(model, c, w)
s = 1i * w;
g1 = model.C(1, :) * ((s * eye(4) - model.A) \ model.B) + model.D(1, 1);
controller = c.Kp + c.Ki / s + c.Kd * s / (c.Tf * s + 1);
value = g1 * controller;
end
