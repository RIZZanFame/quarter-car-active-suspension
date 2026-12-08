function runResults = PID_Group(ctrl)
%PID_GROUP Reproduce the nominal filtered-PID bump simulation and report artifacts.
%   PID_Group() tunes the controller with pid_design(params()). PID_Group(ctrl)
%   reuses an existing design. Raw output is written under results/; the
%   figures and CSV tables used by the report are copied into report/.

clc;
close all;
scriptDirectory = fileparts(mfilename('fullpath'));
sourceRoot = fileparts(scriptDirectory);
projectRoot = fileparts(sourceRoot);
addpath(sourceRoot, fullfile(sourceRoot, 'plant'), ...
    fullfile(sourceRoot, 'roads'), fullfile(sourceRoot, 'controllers'));

if nargin < 1 || isempty(ctrl)
    p = params();
    ctrl = pid_design(p);
else
    p = ctrl.parameters;
end
cfg = p.pid;
road = make_bump(p);
gains = struct('Kp', ctrl.Kp, 'Ki', ctrl.Ki, 'Kd', ctrl.Kd, 'Tf', ctrl.Tf);
selectedPoles = ctrl.poles;
margins = ctrl.margins;
TuningTable = ctrl.evidence.gain_sets;
optimizerInfo = ctrl.evidence.optimizer;

fprintf('Shared road: %d samples, %.4g to %.4g s, peak %.4g m.\n', ...
    numel(road.t), road.t(1), road.t(end), max(road.zr));
fprintf('Shared limits: force +/-%.4g N; travel +/-%.4g m.\n', ...
    p.force_max, p.travel_max);

roadFigure = figure('Name', 'Shared raised-cosine road');
plot(road.t, 1000 * road.zr, 'k', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Road displacement (mm)');
title('Shared raised-cosine bump from make\_bump.m');

passive = ctrl.simulate_passive(road);
pidLinear = ctrl.simulate_linear(road, 'PID linear (unlimited)');
pidLimited = ctrl.simulate_limited(road, true, 'PID force-limited + AW', p);
cases = {passive, pidLinear, pidLimited};
ResultsTable = struct2table([metrics(passive, p), ...
    metrics(pidLinear, p), metrics(pidLimited, p)]);
fprintf('\nNOMINAL BUMP RESULTS (tuning and evaluation road are identical):\n');
disp(ResultsTable);
if any(ResultsTable.TravelLimitExceeded | ResultsTable.ContactLost)
    warning(['A response exceeds the travel envelope or predicts non-positive ', ...
        'tyre load. The linear model does not simulate impacts or lift-off.']);
end
fprintf('Travel RMS change vs passive (positive = reduction): %.2f%%\n', ...
    100 * (1 - ResultsTable.RMSTravel_m(3) / ResultsTable.RMSTravel_m(1)));
fprintf('Body acceleration RMS change vs passive (positive = reduction): %.2f%%\n', ...
    100 * (1 - ResultsTable.RMSBodyAccel_m_s2(3) / ResultsTable.RMSBodyAccel_m_s2(1)));
comparisonFigure = plotComparison(road, cases, p);

w = ctrl.frequency.w;
G1Response = ctrl.frequency.G1;
G2Response = ctrl.frequency.G2;
TroadResponse = ctrl.frequency.Troad;
frequencyFigure = figure('Name', 'Shared model: road-to-travel frequency response');
loglog(w, abs(G2Response), w, abs(TroadResponse), 'LineWidth', 1.2);
grid on;
xlabel('Frequency (rad/s)');
ylabel('|Travel / road| (m/m)');
legend('Passive reference', 'PID linear', 'Location', 'best');
title('Unsaturated nominal model; force clipping is not represented');
figures = [roadFigure, comparisonFigure, frequencyFigure];

AntiWindupTable = table();
antiWindupDemo = [];
if cfg.run_antiwindup_demo
    pDemo = p;
    pDemo.force_max = min(p.force_max, max(1, 0.25 * max(abs(pidLinear.u))));
    withoutAW = ctrl.simulate_limited(road, false, 'PID without AW', pDemo);
    withAW = ctrl.simulate_limited(road, true, 'PID with AW', pDemo);
    AntiWindupTable = struct2table([metrics(withoutAW, pDemo), metrics(withAW, pDemo)]);
    antiWindupDemo = struct('parameters', pDemo, ...
        'withoutAW', withoutAW, 'withAW', withAW);
    fprintf('\nAW diagnostic only: reduced force limit +/-%.4g N.\n', pDemo.force_max);
    disp(AntiWindupTable);
    figures(end + 1) = plotComparison(road, {withoutAW, withAW}, pDemo);
end

for k = 1:numel(figures)
    prepareForExport(figures(k));
end

outputDirectory = '';
if cfg.save_results
    outputDirectory = fullfile(projectRoot, 'results', ...
        ['PID_group_' datestr(now, 'yyyymmdd_HHMMSS')]);
    if ~isfolder(outputDirectory)
        mkdir(outputDirectory);
    end
    writetable(ResultsTable, fullfile(outputDirectory, 'PID_shared_road_metrics.csv'));
    gainsTable = struct2table(gains);
    writetable(gainsTable, fullfile(outputDirectory, 'PID_gains.csv'));
    writetable(TuningTable, fullfile(outputDirectory, 'PID_tuning_history.csv'));
    stabilityTable = table(margins.gm_dB, margins.wgm, margins.pm_deg, margins.wpm, ...
        max(real(selectedPoles)), 'VariableNames', {'GainMargin_dB', ...
        'PhaseCrossover_rad_s', 'PhaseMargin_deg', 'GainCrossover_rad_s', ...
        'MaxRealClosedLoopPole_rad_s'});
    writetable(stabilityTable, fullfile(outputDirectory, 'PID_stability.csv'));
    poleTable = table(real(selectedPoles), imag(selectedPoles), ...
        'VariableNames', {'Real_rad_s', 'Imag_rad_s'});
    writetable(poleTable, fullfile(outputDirectory, 'PID_poles.csv'));
    if ~isempty(AntiWindupTable)
        writetable(AntiWindupTable, fullfile(outputDirectory, 'PID_AW_diagnostic.csv'));
    end
    signals = table(road.t, road.zr, pidLimited.x(:, 1), pidLimited.x(:, 2), ...
        pidLimited.x(:, 3), pidLimited.x(:, 4), pidLimited.travel, ...
        pidLimited.accel, pidLimited.dFt, pidLimited.uRequested, pidLimited.u, ...
        'VariableNames', {'time_s', 'road_m', 'zs_m', 'zs_dot_m_s', 'zu_m', ...
        'zu_dot_m_s', 'travel_m', 'body_accel_m_s2', 'dynamic_tyre_load_N', ...
        'requested_force_N', 'applied_force_N'});
    writetable(signals, fullfile(outputDirectory, 'PID_limited_signals.csv'));
    save(fullfile(outputDirectory, 'PID_group_results.mat'), 'p', 'road', 'cfg', ...
        'gains', 'optimizerInfo', 'selectedPoles', 'margins', 'ResultsTable', ...
        'TuningTable', 'passive', 'pidLinear', 'pidLimited', 'AntiWindupTable', ...
        'antiWindupDemo', 'w', 'G1Response', 'G2Response', 'TroadResponse');
    for k = 1:numel(figures)
        exportgraphics(figures(k), fullfile(outputDirectory, ...
            sprintf('PID_group_figure_%02d.png', k)), 'Resolution', 200);
    end

    copyfile(fullfile(outputDirectory, 'PID_shared_road_metrics.csv'), ...
        fullfile(projectRoot, 'report', 'tables', 'pid_bump_metrics.csv'));
    copyfile(fullfile(outputDirectory, 'PID_gains.csv'), ...
        fullfile(projectRoot, 'report', 'tables', 'pid_gains.csv'));
    copyfile(fullfile(outputDirectory, 'PID_stability.csv'), ...
        fullfile(projectRoot, 'report', 'tables', 'pid_stability.csv'));
    copyfile(fullfile(outputDirectory, 'PID_poles.csv'), ...
        fullfile(projectRoot, 'report', 'tables', 'pid_poles.csv'));
    exportgraphics(comparisonFigure, fullfile(projectRoot, 'report', 'figures', ...
        'fig_pid_bump_comparison.pdf'), 'ContentType', 'vector');
    exportgraphics(frequencyFigure, fullfile(projectRoot, 'report', 'figures', ...
        'fig_pid_road_to_travel.pdf'), 'ContentType', 'vector');
    fprintf('\nResults saved in:\n%s\n', outputDirectory);
end

runResults = struct('directory', outputDirectory, 'metrics', ResultsTable, ...
    'gains', gains, 'margins', margins, 'poles', selectedPoles, ...
    'antiwindup', AntiWindupTable, 'controller', ctrl);
end

function prepareForExport(fig)
set(fig, 'Color', 'white', 'InvertHardcopy', 'off');
axesHandles = findall(fig, 'Type', 'axes');
set(axesHandles, 'Color', 'white', 'XColor', 'black', 'YColor', 'black');
textHandles = findall(fig, 'Type', 'text');
set(textHandles, 'Color', 'black');
legendHandles = findall(fig, 'Type', 'legend');
if ~isempty(legendHandles)
    set(legendHandles, 'Color', 'white', 'TextColor', 'black');
end
end

function row = metrics(d, p)
duration = d.t(end) - d.t(1);
rmsTime = @(v) sqrt(trapz(d.t, v.^2) / duration);
row = struct('Controller', string(d.name), 'RMSTravel_m', rmsTime(d.travel), ...
    'PeakTravel_m', max(abs(d.travel)), 'RMSBodyAccel_m_s2', rmsTime(d.accel), ...
    'PeakBodyAccel_m_s2', max(abs(d.accel)), 'RMSTyreLoad_N', rmsTime(d.dFt), ...
    'RMSForce_N', rmsTime(d.u), 'PeakForce_N', max(abs(d.u)), ...
    'Saturation_pct', 100 * trapz(d.t, double(d.saturated)) / duration, ...
    'MinTotalTyreLoad_N', min(d.totalTyreLoad), ...
    'TravelLimitExceeded', max(abs(d.travel)) > p.travel_max, ...
    'ContactLost', min(d.totalTyreLoad) <= 0);
end

function fig = plotComparison(road, cases, p)
fig = figure('Name', 'Shared-road PID comparison', 'Position', [100, 40, 1000, 1000]);
tiledlayout(5, 1, 'TileSpacing', 'compact');
ax = nexttile;
plot(road.t, 1000 * road.zr, 'k', 'LineWidth', 1.2);
ylabel('Road (mm)');
title('Exact road and time vector from make\_bump.m');
grid on;
axesToLink = ax;
fields = {'travel', 'accel', 'dFt', 'u'};
colors = [0, 0.4470, 0.7410; 0.8500, 0.3250, 0.0980; 0, 0.45, 0.25];
scales = [1000, 1, 1, 1];
labels = {'Travel (mm)', 'Body accel. (m/s^2)', ...
    'Tyre load variation (N)', 'Force (N)'};
for j = 1:4
    ax = nexttile;
    hold on;
    for k = 1:numel(cases)
        d = cases{k};
        plot(d.t, scales(j) * d.(fields{j}), 'Color', colors(k, :), ...
            'LineWidth', 1.1, 'DisplayName', d.name);
    end
    if j == 1
        yline(1000 * p.travel_max, ':k', 'HandleVisibility', 'off');
        yline(-1000 * p.travel_max, ':k', 'HandleVisibility', 'off');
        legend('Location', 'best', 'Interpreter', 'none');
    elseif j == 4
        yline(p.force_max, ':k', 'HandleVisibility', 'off');
        yline(-p.force_max, ':k', 'HandleVisibility', 'off');
    end
    ylabel(labels{j});
    grid on;
    axesToLink(end + 1) = ax; %#ok<AGROW>
end
xlabel('Time (s)');
linkaxes(axesToLink, 'x');
xlim([road.t(1), road.t(end)]);
end
