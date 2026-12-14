function study = run_simulink_pid()
%RUN_SIMULINK_PID Execute the Simulink filtered-PID simulation study and export report assets.
%
%   study = run_simulink_pid() runs models/quarter_car.slx across four studies:
%     1. Cross-validation & nominal bump metrics across ctrlMode 0..3
%        (passive, PID unlimited, PID limited + AW, PID limited without AW),
%        including post-bump settling/recovery time.
%     2. Actuator-saturation and back-calculation anti-windup study under
%        reduced actuator authority (Fmax = 0.25 * max|u_lin|),
%        comparing ctrlMode 1 (unlimited), ctrlMode 3 (no AW), ctrlMode 2
%        with nominal Taw = 0.05 s, and ctrlMode 2 with slower Taw = 2.0 s
%        to expose the internal Simulink integrator state I(t).
%     3. Parametric sprung-mass robustness sweep (0.8*ms, 1.0*ms, 1.3*ms)
%        with frozen nominal PID gains (ctrlMode 0 vs ctrlMode 2).
%     4. Physical constraint-hierarchy bump-height sweep (h = 0.02..0.14 m at
%        nominal Fmax = 2000 N), quantifying rattle-space, tyre-contact and
%        actuator-force margins directly from Simulink runs.
%
%   Exported report tables (report/tables/):
%     - pid_simulink_validation.csv
%     - pid_simulink_nominal_metrics.csv
%     - pid_simulink_saturation.csv
%     - pid_simulink_robustness.csv
%
%   Exported report figures (report/figures/) and guide diagram:
%     - fig_pid_simulink_nyquist.pdf
%     - fig_pid_simulink_saturation.pdf
%     - fig_pid_simulink_robustness.pdf
%     - docs/guides/quarter-car-overview.png
%
%   Owner: PID team.

modelDir = fileparts(mfilename('fullpath'));
projectRoot = fileparts(modelDir);
addpath(genpath(fullfile(projectRoot, 'matlab')), ...
    fullfile(projectRoot, 'models'), fullfile(projectRoot, 'tests'));

modelFile = fullfile(modelDir, 'quarter_car.slx');
if ~isfile(modelFile)
    build_simulink_model();
end

evalin('base', 'clear ctrlMode slOverrides');
cleanupWS = onCleanup(@() evalin('base', 'clear ctrlMode slOverrides')); %#ok<NASGU>

validation = validate_simulink_pid();
[pNom, ctrl, roadNom] = quarter_car_pid_init();

modelName = 'quarter_car';
load_system(modelFile);
cleanupModel = onCleanup(@() close_system(modelName, 0)); %#ok<NASGU>

% Refresh the Simulink top-level diagram PNG for documentation and report.
overviewPng = fullfile(projectRoot, 'docs', 'guides', 'quarter-car-overview.png');
print(['-s', modelName], '-dpng', '-r200', overviewPng);
copyfile(overviewPng, fullfile(projectRoot, 'report', 'figures', 'fig_pid_simulink_overview.png'));

% =========================================================================
% 1. Nominal 0.05 m bump in Simulink across ctrlMode 0, 1, 2, 3
% =========================================================================
modeLabels = { ...
    'Passive (ctrlMode 0)', ...
    'PID unlimited (ctrlMode 1)', ...
    'PID limited + AW (ctrlMode 2)', ...
    'PID limited, no AW (ctrlMode 3)'};
nominalRuns = cell(1, 4);
nominalRows = [];
for m = 0:3
    runNow = sim_case(modelName, m, struct('ctrl', ctrl), pNom, roadNom, modeLabels{m + 1});
    nominalRuns{m + 1} = runNow;
    nominalRows = [nominalRows; compute_sl_metrics(runNow, pNom, roadNom)]; %#ok<AGROW>
end
nominalTable = struct2table(nominalRows);

% =========================================================================
% 2. Saturation & anti-windup internal-integrator study (Fmax = 0.25*max|u_lin|)
% =========================================================================
fSat = 0.25 * max(abs(nominalRuns{2}.u));
pSat = pNom;
pSat.force_max = fSat;

satConfigs = { ...
    1, struct('ctrl', ctrl, 'force_max', fSat), 'PID unlimited (ctrlMode 1)'; ...
    3, struct('ctrl', ctrl, 'force_max', fSat), 'PID limited, no AW (ctrlMode 3)'; ...
    2, struct('ctrl', ctrl, 'force_max', fSat, 'Taw', 0.05), 'PID limited + AW, Taw = 0.05 s (ctrlMode 2)'; ...
    2, struct('ctrl', ctrl, 'force_max', fSat, 'Taw', 2.00), 'PID limited + AW, Taw = 2.0 s (ctrlMode 2)'};

satRuns = cell(1, size(satConfigs, 1));
satRows = [];
for k = 1:size(satConfigs, 1)
    runNow = sim_case(modelName, satConfigs{k, 1}, satConfigs{k, 2}, ...
        pSat, roadNom, satConfigs{k, 3});
    satRuns{k} = runNow;
    satRows = [satRows; compute_sl_metrics(runNow, pSat, roadNom)]; %#ok<AGROW>
end
saturationTable = struct2table(satRows);

% =========================================================================
% 3. Sprung-mass parametric uncertainty sweep (0.8x, 1.0x, 1.3x ms)
% =========================================================================
massFactors = pNom.test.mass_factors;
massRunsPassive = cell(1, numel(massFactors));
massRunsPID = cell(1, numel(massFactors));
massRows = [];
for k = 1:numel(massFactors)
    msNow = massFactors(k) * pNom.ms;
    pMass = pNom;
    pMass.ms = msNow;
    pMass.static_load = (pMass.ms + pMass.mu) * pMass.g;

    ov = struct('ctrl', ctrl, 'ms', msNow);
    tagPas = sprintf('Passive (ms = %g kg, %.1fx)', msNow, massFactors(k));
    tagPID = sprintf('PID limited + AW (ms = %g kg, %.1fx)', msNow, massFactors(k));

    rPas = sim_case(modelName, 0, ov, pMass, roadNom, tagPas);
    rPID = sim_case(modelName, 2, ov, pMass, roadNom, tagPID);
    massRunsPassive{k} = rPas;
    massRunsPID{k} = rPID;

    rowPas = compute_sl_metrics(rPas, pMass, roadNom);
    rowPas.SprungMass_kg = msNow;
    rowPas.MassFactor = massFactors(k);
    rowPID = compute_sl_metrics(rPID, pMass, roadNom);
    rowPID.SprungMass_kg = msNow;
    rowPID.MassFactor = massFactors(k);
    massRows = [massRows; rowPas; rowPID]; %#ok<AGROW>
end
robustnessTable = struct2table(massRows);

% =========================================================================
% 4. Bump-height physical-constraint sweep (h = 0.02..0.14 m, Fmax = 2000 N)
% =========================================================================
heights = (0.02:0.02:0.14)';
nH = numel(heights);
sweep = struct('height_m', heights, ...
    'passive_peak_travel_mm', zeros(nH, 1), ...
    'pid_peak_travel_mm', zeros(nH, 1), ...
    'passive_min_tyre_load_N', zeros(nH, 1), ...
    'pid_min_tyre_load_N', zeros(nH, 1), ...
    'pid_peak_force_N', zeros(nH, 1), ...
    'passive_rms_accel', zeros(nH, 1), ...
    'pid_rms_accel', zeros(nH, 1));

for k = 1:nH
    roadH = make_bump(pNom, struct('height', heights(k)));
    ovH = struct('ctrl', ctrl, 'road', roadH);
    rPasH = sim_case(modelName, 0, ovH, pNom, roadH, 'Passive sweep');
    rPIDH = sim_case(modelName, 2, ovH, pNom, roadH, 'PID sweep');

    sweep.passive_peak_travel_mm(k) = 1000 * max(abs(rPasH.travel));
    sweep.pid_peak_travel_mm(k) = 1000 * max(abs(rPIDH.travel));
    sweep.passive_min_tyre_load_N(k) = min(rPasH.totalTyreLoad);
    sweep.pid_min_tyre_load_N(k) = min(rPIDH.totalTyreLoad);
    sweep.pid_peak_force_N(k) = max(abs(rPIDH.u));
    sweep.passive_rms_accel(k) = sqrt(trapz(roadH.t, rPasH.accel.^2) / (roadH.t(end) - roadH.t(1)));
    sweep.pid_rms_accel(k) = sqrt(trapz(roadH.t, rPIDH.accel.^2) / (roadH.t(end) - roadH.t(1)));
end

% =========================================================================
% 5. Export figures and CSV tables
% =========================================================================
tablesDir = fullfile(projectRoot, 'report', 'tables');
figuresDir = fullfile(projectRoot, 'report', 'figures');

writetable(validation.errors, fullfile(tablesDir, 'pid_simulink_validation.csv'));
writetable(nominalTable, fullfile(tablesDir, 'pid_simulink_nominal_metrics.csv'));
writetable(saturationTable, fullfile(tablesDir, 'pid_simulink_saturation.csv'));
writetable(robustnessTable, fullfile(tablesDir, 'pid_simulink_robustness.csv'));

figSat = plot_saturation_study(satRuns, pSat);
prepare_figure(figSat);
exportgraphics(figSat, fullfile(figuresDir, 'fig_pid_simulink_saturation.pdf'), ...
    'ContentType', 'vector');

figRob = plot_robustness_study(massRunsPassive, massRunsPID, massFactors, sweep, pNom);
prepare_figure(figRob);
exportgraphics(figRob, fullfile(figuresDir, 'fig_pid_simulink_robustness.pdf'), ...
    'ContentType', 'vector');

[figNyquist, nyquistData] = plot_pid_nyquist(ctrl);
exportgraphics(figNyquist, fullfile(figuresDir, 'fig_pid_simulink_nyquist.pdf'), ...
    'ContentType', 'vector', 'BackgroundColor', 'white');
close([figSat, figRob, figNyquist]);

fprintf('\n=== SIMULINK NOMINAL BUMP METRICS ===\n');
disp(nominalTable);
fprintf('\n=== SIMULINK SATURATION & ANTI-WINDUP STUDY (Fmax = %.2f N) ===\n', fSat);
disp(saturationTable);
fprintf('\n=== SIMULINK SPRUNG-MASS ROBUSTNESS SWEEP ===\n');
disp(robustnessTable);

study = struct( ...
    'validation', validation, ...
    'nyquist', nyquistData, ...
    'nominal', nominalTable, ...
    'saturation', saturationTable, ...
    'robustness', robustnessTable, ...
    'bump_sweep', struct2table(sweep));
end

function d = sim_case(modelName, mode, overrides, pActive, road, label)
assignin('base', 'ctrlMode', mode);
assignin('base', 'slOverrides', overrides);
simOut = sim(modelName, 'StopTime', num2str(road.t(end)), ...
    'ReturnWorkspaceOutputs', 'on');
t = road.t;
d = struct();
d.name = label;
d.mode = mode;
d.t = t;
d.travel = sample_ts(simOut.get('sim_travel'), t);
d.accel = sample_ts(simOut.get('sim_acceleration'), t);
d.dFt = sample_ts(simOut.get('sim_tyre_load'), t);
d.uRequested = sample_ts(simOut.get('sim_force_requested'), t);
d.u = sample_ts(simOut.get('sim_force_applied'), t);
d.integralForce = sample_ts(simOut.get('sim_integral_force'), t);
d.totalTyreLoad = (pActive.ms + pActive.mu) * pActive.g - d.dFt;   % tyre force on wheel = -kt*x3, so contact load = static - kt*x3
d.saturated = abs(d.uRequested - d.u) > 1e-6 * max(pActive.force_max, 1);
end

function row = compute_sl_metrics(d, p, road)
duration = d.t(end) - d.t(1);
rmsVal = @(v) sqrt(trapz(d.t, v.^2) / duration);
bumpEnd = road.meta.start + road.meta.length;
postIdx = find(d.t >= bumpEnd);
aboveThresh = find(abs(d.accel(postIdx)) > p.metrics.settle_threshold, 1, 'last');
if isempty(aboveThresh)
    recTime = 0;
else
    lastIdx = min(numel(d.t), postIdx(aboveThresh));
    recTime = d.t(lastIdx) - bumpEnd;
end
exceedTime = trapz(d.t, double(abs(d.travel) > p.travel_max));

row = struct( ...
    'Case', string(d.name), ...
    'RMSTravel_m', rmsVal(d.travel), ...
    'PeakTravel_m', max(abs(d.travel)), ...
    'TravelExceedance_s', exceedTime, ...
    'RMSBodyAccel_m_s2', rmsVal(d.accel), ...
    'PeakBodyAccel_m_s2', max(abs(d.accel)), ...
    'RecoveryTime_s', recTime, ...
    'RMSTyreLoad_N', rmsVal(d.dFt), ...
    'PeakTyreLoad_N', max(abs(d.dFt)), ...
    'MinTotalTyreLoad_N', min(d.totalTyreLoad), ...
    'RMSForce_N', rmsVal(d.u), ...
    'PeakRequestedForce_N', max(abs(d.uRequested)), ...
    'PeakAppliedForce_N', max(abs(d.u)), ...
    'Saturation_pct', 100 * trapz(d.t, double(d.saturated)) / duration, ...
    'FinalIntegralForce_N', d.integralForce(end), ...
    'TravelLimitExceeded', max(abs(d.travel)) > p.travel_max, ...
    'ContactLost', min(d.totalTyreLoad) <= 0);
end

function fig = plot_saturation_study(runs, pSat)
fig = figure('Name', 'Simulink saturation and anti-windup dynamics', ...
    'Position', [90, 50, 980, 880], 'Visible', 'off');
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

colors = [ ...
    0.45, 0.45, 0.45; ... % Unlimited reference (grey)
    0.85, 0.33, 0.10; ... % Limited, no AW (orange-red)
    0.00, 0.45, 0.74; ... % Limited + AW Taw = 0.05 s (blue)
    0.00, 0.55, 0.30];    % Limited + AW Taw = 2.0 s (green)
styles = {':', '-', '--', '-.'};
widths = [1.2, 1.3, 1.35, 1.35];
shortNames = { ...
    'Unlimited PID (ctrlMode 1)', ...
    'Limited, no AW (ctrlMode 3)', ...
    'Limited + AW, T_{aw} = 0.05 s (ctrlMode 2)', ...
    'Limited + AW, T_{aw} = 2.0 s (ctrlMode 2)'};

ax1 = nexttile;
hold on;
for k = 1:numel(runs)
    plot(runs{k}.t, 1000 * runs{k}.travel, styles{k}, ...
        'Color', colors(k, :), 'LineWidth', widths(k), 'DisplayName', shortNames{k});
end
ylabel('Travel (mm)');
grid on;
legend('Location', 'northeast');

ax2 = nexttile;
hold on;
for k = 1:numel(runs)
    plot(runs{k}.t, runs{k}.accel, styles{k}, ...
        'Color', colors(k, :), 'LineWidth', widths(k));
end
ylabel('Body accel. (m/s^2)');
grid on;

ax3 = nexttile;
hold on;
for k = 1:numel(runs)
    plot(runs{k}.t, runs{k}.u, styles{k}, ...
        'Color', colors(k, :), 'LineWidth', widths(k));
end
yline(pSat.force_max, ':k', sprintf('+%.1f N limit', pSat.force_max), ...
    'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
yline(-pSat.force_max, ':k', sprintf('-%.1f N limit', pSat.force_max), ...
    'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
ylabel('Applied force (N)');
ylim([-1.45 * pSat.force_max, 1.45 * pSat.force_max]);
grid on;

ax4 = nexttile;
hold on;
for k = 2:numel(runs)
    plot(runs{k}.t, runs{k}.integralForce, styles{k}, ...
        'Color', colors(k, :), 'LineWidth', widths(k), 'DisplayName', shortNames{k});
end
ylabel('Integral state I(t) (N)');
xlabel('Time (s)');
grid on;
legend('Location', 'southeast');

linkaxes([ax1, ax2, ax3, ax4], 'x');
xlim([0.85, 3.6]);
end

function fig = plot_robustness_study(pasRuns, pidRuns, factors, sweep, pNom)
fig = figure('Name', 'Simulink sprung-mass robustness and constraint hierarchy', ...
    'Position', [90, 60, 1040, 740], 'Visible', 'off');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

massColors = [0.85, 0.33, 0.10; 0.00, 0.45, 0.74; 0.00, 0.55, 0.30];

% Top-left: Sprung-mass sweep on suspension travel
ax1 = nexttile(1);
hold on;
for k = 1:numel(factors)
    msVal = factors(k) * pNom.ms;
    plot(pasRuns{k}.t, 1000 * pasRuns{k}.travel, ':', ...
        'Color', massColors(k, :), 'LineWidth', 1.05, ...
        'DisplayName', sprintf('Passive (%g kg)', msVal));
    plot(pidRuns{k}.t, 1000 * pidRuns{k}.travel, '-', ...
        'Color', massColors(k, :), 'LineWidth', 1.35, ...
        'DisplayName', sprintf('PID (%g kg)', msVal));
end
xlim([0.85, 3.6]);
ylabel('Travel (mm)');
xlabel('Time (s)');
title('(a) Sprung-mass variation: suspension travel');
legend('Location', 'northeast', 'NumColumns', 2, 'FontSize', 8);
grid on;

% Bottom-left: Sprung-mass sweep on body acceleration
ax2 = nexttile(3);
hold on;
for k = 1:numel(factors)
    plot(pasRuns{k}.t, pasRuns{k}.accel, ':', ...
        'Color', massColors(k, :), 'LineWidth', 1.05);
    plot(pidRuns{k}.t, pidRuns{k}.accel, '-', ...
        'Color', massColors(k, :), 'LineWidth', 1.35);
end
xlim([0.85, 3.6]);
ylabel('Body accel. (m/s^2)');
xlabel('Time (s)');
title('(b) Sprung-mass variation: body acceleration');
grid on;
linkaxes([ax1, ax2], 'x');

% Top-right: Bump-height sweep vs rattle-space & actuator force limits
ax3 = nexttile(2);
yyaxis left;
plot(1000 * sweep.height_m, sweep.passive_peak_travel_mm, 'o--', ...
    'Color', [0, 0.45, 0.74], 'LineWidth', 1.25, 'MarkerSize', 5, ...
    'DisplayName', 'Passive peak travel');
hold on;
plot(1000 * sweep.height_m, sweep.pid_peak_travel_mm, 's-', ...
    'Color', [0, 0.55, 0.30], 'LineWidth', 1.35, 'MarkerSize', 5, ...
    'DisplayName', 'PID peak travel');
yline(1000 * pNom.travel_max, ':r', '80 mm travel limit', ...
    'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
ylabel('Peak |travel| (mm)');
ylim([0, 130]);

yyaxis right;
plot(1000 * sweep.height_m, sweep.pid_peak_force_N, 'd-.', ...
    'Color', [0.64, 0.08, 0.18], 'LineWidth', 1.25, 'MarkerSize', 5, ...
    'DisplayName', 'PID peak force');
yline(pNom.force_max, ':', 'Color', [0.64, 0.08, 0.18], ...
    'Label', '2000 N actuator limit', 'LabelHorizontalAlignment', 'right', ...
    'HandleVisibility', 'off');
ylabel('Peak |force| (N)');
ylim([0, 2300]);
ax3.YAxis(1).Color = [0.1 0.1 0.1];
ax3.YAxis(2).Color = [0.64, 0.08, 0.18];
xlabel('Bump height h (mm)');
title('(c) Constraint hierarchy: travel vs. actuator limit');
legend('Location', 'northwest', 'FontSize', 8);
grid on;

% Bottom-right: Minimum total tyre load vs wheel lift-off threshold
ax4 = nexttile(4);
plot(1000 * sweep.height_m, sweep.passive_min_tyre_load_N, 'o--', ...
    'Color', [0, 0.45, 0.74], 'LineWidth', 1.25, 'MarkerSize', 5, ...
    'DisplayName', 'Passive min. tyre load');
hold on;
plot(1000 * sweep.height_m, sweep.pid_min_tyre_load_N, 's-', ...
    'Color', [0, 0.55, 0.30], 'LineWidth', 1.35, 'MarkerSize', 5, ...
    'DisplayName', 'PID min. tyre load');
yline(0, '-r', '0 N tyre lift-off limit', 'LineWidth', 1.1, ...
    'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
yline(pNom.static_load, ':k', sprintf('Static load (%.0f N)', pNom.static_load), ...
    'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
xlabel('Bump height h (mm)');
ylabel('Min. total tyre load F_{t,min} (N)');
title('(d) Road-holding contact margin vs. bump height');
legend('Location', 'southwest', 'FontSize', 8);
grid on;
end

function prepare_figure(fig)
set(fig, 'Color', 'white', 'InvertHardcopy', 'off');
axesHandles = findall(fig, 'Type', 'axes');
for k = 1:numel(axesHandles)
    ax = axesHandles(k);
    set(ax, 'Color', 'white', 'XColor', 'black', 'GridColor', [0.75 0.75 0.75]);
    if numel(ax.YAxis) == 1
        ax.YColor = 'black';
    else
        ax.YAxis(1).Color = 'black';
        ax.YAxis(2).Color = [0.64, 0.08, 0.18];
    end
    ax.Title.Color = 'black';
    ax.XLabel.Color = 'black';
end
textHandles = findall(fig, 'Type', 'text');
for k = 1:numel(textHandles)
    if isequal(textHandles(k).Color, [1 1 1]) || mean(textHandles(k).Color) > 0.7
        textHandles(k).Color = 'black';
    end
end
legendHandles = findall(fig, 'Type', 'legend');
if ~isempty(legendHandles)
    set(legendHandles, 'Color', 'white', 'TextColor', 'black', 'EdgeColor', [0.7 0.7 0.7]);
end
end

function values = sample_ts(signal, time)
data = squeeze(signal.Data);
values = interp1(signal.Time, data(:), time, 'linear');
end
