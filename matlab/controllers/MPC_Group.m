function out = MPC_Group(ctrl)
%MPC_GROUP All MPC results for the report: tables, figures and timing.
%   MPC_Group() designs the MPC with mpc_design(params()) and runs:
%     1. LQR-equivalence check (gain + 1 cm bump, no active constraint)
%     2. nominal bump (passive, LQR with clipped force, MPC without and with
%        the tyre-contact limit)
%     3. saturation test, 10 cm bump
%     4. sprung mass x0.8 and x1.3, controllers unchanged
%     5. irregular road and irregular road with random bumps (evaluation seed)
%     6. QP time per step
%   Tables go to report/tables/mpc_*.csv, figures to report/figures/fig_mpc_*.pdf
%   (.png copies in results/ for the slides). Metrics follow the compute_metrics.m contract;
%   switch to compute_metrics once it is implemented.
%   The LQR baseline is the discrete LQR with the same cost (ctrl.K): its
%   gain is checked against the terminal controller before simulation.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(genpath(fullfile(root, 'matlab')), fullfile(root, 'tests'));
figDir = fullfile(root, 'report', 'figures');
tabDir = fullfile(root, 'report', 'tables');
resDir = fullfile(root, 'results');
if ~exist(resDir, 'dir'), mkdir(resDir); end

if nargin < 1 || isempty(ctrl), ctrl = mpc_design(params()); end
p = ctrl.parameters;
p.force_max = ctrl.constraints.force_max;
p.travel_max = ctrl.constraints.travel_max;

% LQR baseline: same discrete cost
w = struct('Q', ctrl.Q, 'R', ctrl.R, 'N', ctrl.N);
lqrc = lqr_design(p, w);
assert(norm(lqrc.K - ctrl.K) <= 1e-6 * norm(ctrl.K), 'MPC terminal gain differs from LQR.');
pNo = p;  pNo.mpc.tyre_min_fraction = NaN;
ctrlNoTyre = mpc_design(pNo, w);
lqrSource = 'lqr_design.m';
fprintf('\nMPC results  (weights: %s, LQR: %s)\n', ctrl.evidence.weights_source, lqrSource);

% 1. equivalence -------------------------------------------------------------
gainErr = ctrl.evidence.lqr_equivalence_gain_error;
rs = make_bump(p, struct('height', 0.01));
eqL = sim_closed_loop(lqrc, rs, p, 'lqr');
eqM = sim_closed_loop(ctrl, rs, p, 'mpc');
assert(all(eqM.exitflag > 0), 'QP failed during equivalence test.');
eqTab = table(gainErr, max(abs(eqM.force_requested)), 1e3*max(abs(eqM.travel)), ...
    max(abs(eqM.travel - eqL.travel))/max(abs(eqL.travel)), ...
    max(abs(eqM.accel - eqL.accel))/max(abs(eqL.accel)), ...
    'VariableNames', {'GainRelError', 'PeakForce_N', 'PeakTravel_mm', 'TravelRelDiff', 'AccelRelDiff'});
writetable(eqTab, fullfile(tabDir, 'mpc_equivalence.csv'));
disp(eqTab)
f = figure('Name', 'MPC = LQR, 1 cm bump', 'Color', 'w', 'Position', [100 100 760 520]);
if isprop(f,'Theme'), theme(f,'light'); end
plot_runs(f, {eqL, eqM}, {'LQR', 'MPC'}, {'-', '--'}, {[0.18 0.43 0.71], [0.88 0.48 0]}, p, false);
save_fig(f, figDir, resDir, 'fig_mpc_equivalence');

% 2-3. nominal bump and saturation test -----------------------------------
H = [p.bump.height p.test.big_bump_height];
names = {'mpc_bump_metrics', 'mpc_saturation_metrics'};
figs = {'fig_mpc_bump', 'fig_mpc_saturation'};
runs = struct();
for i = 1:2
    r = make_bump(p, struct('height', H(i)));
    lg = {sim_closed_loop(ctrl, r, p, 'passive'), sim_closed_loop(lqrc, r, p, 'lqr'), ...
          sim_closed_loop(ctrlNoTyre, r, p, 'mpc'), sim_closed_loop(ctrl, r, p, 'mpc')};
    T = metrics_table(lg, {'Passive', 'LQR (clipped)', 'MPC (no tyre limit)', 'MPC'}, p, r);
    writetable(T, fullfile(tabDir, [names{i} '.csv']));
    fprintf('\nBump %.2f m\n', H(i)); disp(T)
    f = figure('Name', sprintf('Bump %.2f m', H(i)), 'Color', 'w', 'Position', [100 100 760 520]);
    if isprop(f,'Theme'), theme(f,'light'); end
    plot_runs(f, lg, {'Passive', 'LQR (force clipped)', 'MPC, no tyre limit', 'MPC'}, {':', '-', '--', '-'}, ...
        {[0.54 0.56 0.60], [0.18 0.43 0.71], [0.95 0.75 0.45], [0.88 0.48 0]}, p, true);
    save_fig(f, figDir, resDir, figs{i});
    runs(i).logs = lg;
end

% 4. sprung mass x0.8 / x1.3 ------------------------------------------------
fac = p.test.mass_factors;
rows = {};
for h = H
    r = make_bump(p, struct('height', h));
    for k = fac
        pk = p;  pk.ms = k*p.ms;  pk.static_load = (pk.ms + pk.mu)*pk.g;
        plk = build_plant(pk);
        cM = ctrl;  cM.plant = plk;
        cL = lqrc;   cL.plant = plk;
        for law = {'lqr', 'mpc'}
            if strcmp(law{1}, 'lqr'), lg = sim_closed_loop(cL, r, pk, 'lqr'); else, lg = sim_closed_loop(cM, r, pk, 'mpc'); end
            m = metrics(lg, pk, r);
            rows(end+1, :) = {h, k, upper(law{1}), m.max_travel*1e3, m.rms_accel, m.peak_accel, ...
                m.peak_force, 100*m.saturation_fraction, m.recovery_time}; %#ok<AGROW>
        end
    end
end
massTab = cell2table(rows, 'VariableNames', {'BumpHeight_m', 'MassFactor', 'Controller', ...
    'PeakTravel_mm', 'RMSBodyAccel_m_s2', 'PeakBodyAccel_m_s2', 'PeakForce_N', 'Saturation_pct', 'RecoveryTime_s'});
stab = arrayfun(@(k) max(abs(eig(discrete_cl(p, k, ctrl)))), fac);
writetable(massTab, fullfile(tabDir, 'mpc_mass_metrics.csv'));
fprintf('\nMass variation (linear closed-loop max |eig|: %s)\n', num2str(stab, '%.4f  ')); disp(massTab)

% 5. irregular road, with and without random bumps (evaluation seed) -------
roadTab = [];
roads = {struct(), struct('bumps', true)};
rNames = {'mpc_road_metrics', 'mpc_road_bumps_metrics'};
rFigs = {'fig_mpc_road', 'fig_mpc_road_bumps'};
for i = 1:2
    rr = make_random_road(p, p.road.seed_eval, roads{i});
    lg = {sim_closed_loop(ctrl, rr, p, 'passive'), sim_closed_loop(lqrc, rr, p, 'lqr'), ...
          sim_closed_loop(ctrlNoTyre, rr, p, 'mpc'), sim_closed_loop(ctrl, rr, p, 'mpc')};
    Tr = metrics_table(lg, {'Passive', 'LQR (clipped)', 'MPC (no tyre limit)', 'MPC'}, p, []);
    writetable(Tr, fullfile(tabDir, [rNames{i} '.csv']));
    fprintf('\nRoad: %s, seed %d, %d bumps\n', rr.meta.type, rr.meta.seed, numel(rr.meta.bumps)); disp(Tr)
    f = figure('Name', rr.meta.type, 'Color', 'w', 'Position', [100 100 760 620]);
    if isprop(f,'Theme'), theme(f,'light'); end
    plot_road(f, rr, lg, {'Passive', 'LQR (force clipped)', 'MPC, no tyre limit', 'MPC'}, {':', '-', '--', '-'}, ...
        {[0.54 0.56 0.60], [0.18 0.43 0.71], [0.95 0.75 0.45], [0.88 0.48 0]}, p);
    save_fig(f, figDir, resDir, rFigs{i});
    if i == 1, roadTab = Tr; else, roadTab = [roadTab; Tr]; end %#ok<AGROW>
end

% 6. timing -----------------------------------------------------------------
st = [runs(1).logs{4}.solve_time; runs(2).logs{4}.solve_time];
timeTab = table(numel(st), 1e3*mean(st), 1e3*median(st), 1e3*prctile(st, 99), 1e3*max(st), 1e3*ctrl.Ts, ...
    'VariableNames', {'Steps', 'Mean_ms', 'Median_ms', 'P99_ms', 'Max_ms', 'Budget_ms'});
writetable(timeTab, fullfile(tabDir, 'mpc_timing.csv'));
disp(timeTab)

% design summary --------------------------------------------------------------
pz = ctrl.evidence.closed_loop_poles_discrete;
sc = log(pz)/ctrl.Ts;
design = table(ctrl.Ts, ctrl.Np, ctrl.Nc, ctrl.K(1), ctrl.K(2), ctrl.K(3), ctrl.K(4), ...
    ctrl.evidence.n_constraints, max(abs(pz)), ...
    'VariableNames', {'Ts_s', 'Np', 'Nc', 'K1', 'K2', 'K3', 'K4', 'nConstraints', 'MaxPoleMagnitude'});
writetable(design, fullfile(tabDir, 'mpc_design.csv'));
poles = table(real(pz), imag(pz), abs(pz), abs(sc)/(2*pi), -real(sc)./abs(sc), ...
    'VariableNames', {'Re_z', 'Im_z', 'Abs_z', 'Freq_Hz', 'Damping'});
writetable(poles, fullfile(tabDir, 'mpc_poles.csv'));
disp(design); disp(poles)

out = struct('ctrl', ctrl, 'equivalence', eqTab, 'bump', {runs(1).logs}, 'saturation', {runs(2).logs}, ...
    'mass', massTab, 'road', roadTab, 'timing', timeTab, 'design', design, 'poles', poles);
save(fullfile(resDir, 'mpc_results.mat'), '-struct', 'out');
fprintf('\nTables in %s, figures in %s\n', tabDir, figDir);
end

% ============================================================================
function A = discrete_cl(p, k, ctrl)
pk = p;  pk.ms = k*p.ms;
plk = build_plant(pk);
discrete = expm(ctrl.Ts * [plk.A plk.B; zeros(1,5)]);
A = discrete(1:4,1:4) - discrete(1:4,5)*ctrl.K;
end

function m = metrics(lg, p, road)
assert(all(lg.exitflag > 0), 'QP failed. Refusing to report a fallback trajectory as MPC.');
t = lg.t;  a = lg.accel;  x1 = lg.travel;  F = lg.force_applied;
dFt = p.kt*lg.tyre_deflection;
m.rms_accel = rms(a);
m.peak_accel = max(abs(a));
m.max_travel = max(abs(x1));
m.travel_exceedance = trapz(t, double(abs(x1) > p.travel_max));
m.rms_tyre_load = rms(dFt);
m.peak_tyre_load = max(abs(dFt));
m.min_total_load = min(p.static_load - dFt);       % from the plant: tyre force on wheel = -kt*x3
m.rms_force = rms(F);
m.peak_force = max(abs(F));
m.saturation_fraction = mean(abs(lg.force_applied) >= p.force_max*(1 - 1e-6));   % time at the limit
m.recovery_time = NaN;
if ~isempty(road)
    tEnd = p.bump.start + p.bump.length;
    idx = find(t >= tEnd);
    last = find(abs(a(idx)) > p.metrics.settle_threshold, 1, 'last');
    if isempty(last), m.recovery_time = 0; else, m.recovery_time = t(idx(last)) - tEnd; end
end
end

function T = metrics_table(logs, names, p, road)
M = cellfun(@(l) metrics(l, p, road), logs);
T = table(string(names(:)), 1e3*[M.max_travel]', [M.travel_exceedance]', [M.rms_accel]', [M.peak_accel]', ...
    [M.recovery_time]', [M.rms_tyre_load]', [M.min_total_load]', [M.rms_force]', [M.peak_force]', ...
    100*[M.saturation_fraction]', 'VariableNames', {'Case', 'PeakTravel_mm', 'TravelExceedance_s', ...
    'RMSBodyAccel_m_s2', 'PeakBodyAccel_m_s2', 'RecoveryTime_s', 'RMSTyreLoad_N', 'MinTotalLoad_N', ...
    'RMSForce_N', 'PeakForce_N', 'Saturation_pct'});
end

function plot_runs(f, logs, names, sty, col, p, showLimits)
figure(f);
tl = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
sig = {@(l) 1e3*l.travel, @(l) l.accel, @(l) l.force_applied};
lab = {'Travel (mm)', 'Body acc. (m/s^2)', 'Force (N)'};
for j = 1:3
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'off');
    for i = 1:numel(logs)
        plot(ax, logs{i}.t, sig{j}(logs{i}), sty{i}, 'Color', col{i}, 'LineWidth', 1.4);
    end
    if showLimits && j == 1, yline(ax, 1e3*[-p.travel_max p.travel_max], ':', 'Color', [0.75 0.22 0.17]); end
    if showLimits && j == 3, yline(ax, [-p.force_max p.force_max], ':', 'Color', [0.75 0.22 0.17]); end
    ylabel(ax, lab{j});  xlim(ax, [0.8 4]);
    if j < 3, ax.XTickLabel = []; end
end
xlabel(ax, 'Time (s)');
lgd = legend(nexttile(tl, 1), names, 'Orientation', 'horizontal', 'Location', 'southoutside');
lgd.Layout.Tile = 'north';
end

function save_fig(f, dirName, pngDir, name)
exportgraphics(f, fullfile(dirName, [name '.pdf']), 'ContentType', 'vector');
exportgraphics(f, fullfile(pngDir, [name '.png']), 'Resolution', 200);   % for the slides
end

function plot_road(f, rr, logs, names, sty, col, p)
figure(f);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); plot(ax, rr.t, 1e3*rr.zr, 'k', 'LineWidth', 1); grid(ax, 'on'); box(ax, 'off');
ylabel(ax, 'Road (mm)'); ax.XTickLabel = [];
sig = {@(l) 1e3*l.travel, @(l) l.accel, @(l) p.static_load - p.kt*l.tyre_deflection};
lab = {'Travel (mm)', 'Body acc. (m/s^2)', 'Tyre load (N)'};
for j = 1:3
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'off');
    for i = 1:numel(logs)
        plot(ax, logs{i}.t, sig{j}(logs{i}), sty{i}, 'Color', col{i}, 'LineWidth', 1.1);
    end
    if j == 1, yline(ax, 1e3*[-p.travel_max p.travel_max], ':', 'Color', [0.75 0.22 0.17]); end
    if j == 3, yline(ax, 0, ':', 'Color', [0.75 0.22 0.17]); end
    ylabel(ax, lab{j});
    if j < 3, ax.XTickLabel = []; end
end
xlabel(ax, 'Time (s)');
lgd = legend(nexttile(tl, 2), names, 'Orientation', 'horizontal', 'Location', 'southoutside');
lgd.Layout.Tile = 'north';
end
