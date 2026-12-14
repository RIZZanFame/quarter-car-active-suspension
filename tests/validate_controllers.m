function validate_controllers(includeSimulink)
%VALIDATE_CONTROLLERS Check the shared plant, roads and three controller paths.
%   validate_controllers() uses MATLAB. Pass true to run all Simulink checks.
if nargin < 1, includeSimulink = false; end
p = params();
check = validate_plant(p);
assert(check.pass);
plant = build_plant(p);
w = weights(p);
% Cross-check the state/input quadratic against the four physical signals.
x = [0.012; -0.25; 0.004; 0.1];
u = 450;
signals = [x(1)/p.cost.travel_scale, (plant.Ca*x + plant.Da*u)/p.cost.accel_scale, ...
    p.kt*x(3)/(p.cost.tyre_scale_fraction*plant.static_load), u/p.force_max];
assert(abs(p.cost.weights * (signals.^2)' - ...
    (x'*w.Q*x + 2*x'*w.N*u + u'*w.R*u)) < 1e-12);
lqr = lqr_design(p);
assert(lqr.evidence.controllable && lqr.evidence.closed_loop_stable);
assert(norm(lqr.K - lqr_design(p, weights(p,'Comfort',4)).K) > 1);
mpc = mpc_design(p);
assert(norm(mpc.linear.K - lqr.K) < 1e-6 * norm(lqr.K));

state = rng;
r = make_random_road(p, p.road.seed_eval);
repeat = make_random_road(p, p.road.seed_eval);
tuning = make_random_road(p, p.road.seed_tuning);
mixed = make_random_road(p, p.road.seed_eval, struct('bumps',true));
assert(isequal(state, rng) && isequal(r, repeat) && ~isequal(r.zr, tuning.zr));
assert(abs(rms(r.zr(r.t >= r.meta.fade_in)) - p.road.rms) < 1e-12);
assert(~isempty(mixed.meta.bumps) && ~isequal(mixed.zr, r.zr));
assert(all(isfinite(mixed.zr_dot)) && mixed.zr_dot(1) == 0);

pid = pid_design(p);
validate_pid(pid);
assert(abs(pid.margins.wpm - pid.Ki/p.ks) < 0.01 * pid.Ki/p.ks, ...
    'Missing nominal low-frequency integral crossover.');
validate_mpc(mpc, false);
% Exercise the base solver even on machines with an optional toolbox.
mpc.solver = 'mpc_base_qp';
road = make_bump(p);
nominal = sim_closed_loop(mpc, road, p, 'mpc');
assert(all(nominal.exitflag > 0));
unprotected = p;
unprotected.mpc.tyre_min_fraction = NaN;
free = mpc_design(unprotected);
free.solver = 'mpc_base_qp';
baseline = sim_closed_loop(free, road, p, 'mpc');
assert(all(baseline.exitflag > 0));
assert(max(nominal.tyre_deflection) < max(baseline.tyre_deflection), ...
    'Tyre constraint did not improve minimum contact load on the nominal bump.');

if includeSimulink
    validate_simulink_pid();
    validate_simulink_lqr();
    validate_simulink_mpc();
end
disp('PASS: integrated quarter-car checks.');
end
