function res = validate_mpc(ctrl, showPlots)
%VALIDATE_MPC LQR-equivalence check, saturation test and timing for the MPC.
%   res = validate_mpc()  or  validate_mpc(ctrl, false) without figures.
%   Small bump (1 cm, no constraint active): MPC must give the LQR response.
%   Big bump (10 cm): LQR with clipped force vs MPC.
%   Own RK4 loop for now, to be replaced by run_test once it exists.

if nargin < 1 || isempty(ctrl), ctrl = mpc_design(params()); end
if nargin < 2, showPlots = true; end
p = ctrl.parameters;
umax = ctrl.constraints.force_max;
tmax = ctrl.constraints.travel_max;

fprintf('\nMPC: Ts = %g s, Np = %d, Nc = %d, %s, %s\n', ctrl.Ts, ctrl.Np, ctrl.Nc, ...
    ctrl.solver, ctrl.evidence.weights_source);

e = ctrl.evidence.lqr_equivalence_gain_error;
fprintf('gain check  |Kmpc - Klqr|/|Klqr| = %.1e\n', e);
assert(e < 1e-6, 'unconstrained MPC gain is not the LQR gain');
assert(ctrl.evidence.closed_loop_stable, 'closed loop unstable');
disp('K (discrete LQR) ='); disp(ctrl.K)

% small bump
rs = make_bump(p, struct('height', 0.01));
lqrS = sim_closed_loop(ctrl, rs, p, 'lqr');
mpcS = sim_closed_loop(ctrl, rs, p, 'mpc');
assert(all(mpcS.exitflag > 0), 'QP failure on small bump.');
inactive = max(abs(mpcS.force_requested)) < umax && max(abs(mpcS.travel)) < tmax;
if ctrl.constraints.tyre_soft
    contactLoad = ctrl.plant.static_load - p.kt * mpcS.tyre_deflection;
    inactive = inactive && min(contactLoad) > ctrl.constraints.tyre_min_fraction * ctrl.plant.static_load;
end
dTr = max(abs(mpcS.travel - lqrS.travel))/max(abs(lqrS.travel));
dAc = max(abs(mpcS.accel - lqrS.accel))/max(abs(lqrS.accel));
fprintf('small bump  constraints inactive: %d   diff travel %.1e   diff accel %.1e\n', inactive, dTr, dAc);
assert(inactive, 'a constraint is active on the small bump');
assert(dTr < 1e-3 && dAc < 1e-3, 'MPC does not match the LQR on the small bump');

% big bump
rb = make_bump(p, struct('height', p.test.big_bump_height));
logs = {sim_closed_loop(ctrl, rb, p, 'passive'), sim_closed_loop(ctrl, rb, p, 'lqr'), sim_closed_loop(ctrl, rb, p, 'mpc')};
names = {'passive', 'LQR', 'MPC'};
fprintf('\nbig bump 0.10 m   maxTravel[mm]  peakAcc  rmsAcc  peakF[N]  at limit[%%]\n');
for i = 1:3
    L = logs{i};
    fprintf('  %-8s %12.1f %9.2f %7.3f %9.0f %7.1f\n', names{i}, 1e3*max(abs(L.travel)), ...
        max(abs(L.accel)), rms(L.accel), max(abs(L.force_applied)), ...
        100*mean(abs(L.force_applied) >= umax*(1 - 1e-6)));
end

assert(all(logs{3}.exitflag > 0), 'QP failure on large bump.');
assert(max(abs(logs{3}.force_applied)) <= umax, 'MPC force limit exceeded.');
st = logs{3}.solve_time;
fprintf('\nQP time per step: mean %.2f ms, max %.2f ms   failed QPs: %d\n', ...
    1e3*mean(st), 1e3*max(st), sum(logs{3}.exitflag < 0));

res.gain_error = e;
res.small = struct('lqr', lqrS, 'mpc', mpcS);
res.big = struct('passive', logs{1}, 'lqr', logs{2}, 'mpc', logs{3});
res.solve_time = [mean(st) max(st)];

if showPlots
    figure('Name', 'MPC vs LQR, 1 cm bump');
    plot_logs({lqrS, mpcS}, {'LQR', 'MPC'}, {'-', '--'}, tmax, umax);
    figure('Name', 'MPC vs LQR, 10 cm bump');
    plot_logs(logs, {'passive', 'LQR (clipped)', 'MPC'}, {':', '-', '-'}, tmax, umax);
end
end

function plot_logs(logs, names, sty, tmax, umax)
sig = {'travel', 'accel', 'force_applied'};
lab = {'travel [m]', 'body acc [m/s^2]', 'force [N]'};
for j = 1:3
    subplot(3,1,j); hold on; grid on
    for i = 1:numel(logs)
        plot(logs{i}.t, logs{i}.(sig{j}), sty{i}, 'LineWidth', 1.2);
    end
    if j == 1, yline([-tmax tmax], 'k:'); end
    if j == 3, yline([-umax umax], 'k:'); end
    ylabel(lab{j});  xlim([0.5 4]);
end
xlabel('t [s]');
legend(names, 'Location', 'best');
end
