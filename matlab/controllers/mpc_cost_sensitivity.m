function out = mpc_cost_sensitivity()
%MPC_COST_SENSITIVITY Does the LQR vs MPC comparison hold with both costs?
%   Two costs:
%     A  weights.m   shared group cost (params.m, p.cost): weights
%                    [0.65 0.20 0.05 0.10], travel scale 5 mm (main design)
%     B  Bryson      travel 80 mm, tyre load 30 %, accel 1 m/s^2, force 2 kN
%                    (sensitivity only)
%   For each cost the MPC and the LQR use the SAME cost (only the limits
%   differ). We redo the equivalence check, the nominal bump and the 10 cm
%   bump. Writes report/tables/mpc_cost_sensitivity.csv and
%   report/figures/fig_mpc_cost_sensitivity.pdf.

root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(genpath(fullfile(root, 'matlab')), fullfile(root, 'tests'));
p = params();
pl = build_plant(p);

costs = {'A: shared cost (travel 5 mm)', 'B: Bryson (travel 80 mm)'};
W = {weights(p), bryson_cost(p, pl)};
H = [p.bump.height p.test.big_bump_height];
rows = {};
for c = 1:2
    ctrl = mpc_design(p, W{c});
    for h = H
        r = make_bump(p, struct('height', h));
        lg = {sim_closed_loop(ctrl, r, p, 'passive'), sim_closed_loop(ctrl, r, p, 'lqr'), sim_closed_loop(ctrl, r, p, 'mpc')};
        nm = {'Passive', 'LQR (clipped)', 'MPC'};
        for i = 1:3
            L = lg{i};
            assert(all(L.exitflag > 0), 'QP failed during cost sensitivity study.');
            dFt = p.kt*L.tyre_deflection;
            rows(end+1, :) = {costs{c}, h, nm{i}, ctrl.evidence.lqr_equivalence_gain_error, ...
                1e3*max(abs(L.travel)), 1e3*trapz(L.t, double(abs(L.travel) > p.travel_max)), ...
                rms(L.accel), max(abs(L.accel)), max(abs(L.force_requested)), max(abs(L.force_applied)), ...
                100*mean(abs(L.force_applied) >= p.force_max*(1 - 1e-6)), min(p.static_load - dFt)}; %#ok<AGROW>
        end
    end
end
T = cell2table(rows, 'VariableNames', {'Cost', 'BumpHeight_m', 'Case', 'GainRelError', 'PeakTravel_mm', ...
    'TimeOutside80mm_ms', 'RMSBodyAccel_m_s2', 'PeakBodyAccel_m_s2', 'PeakForceRequested_N', ...
    'PeakForceApplied_N', 'TimeAtForceLimit_pct', 'MinTotalLoad_N'});
writetable(T, fullfile(root, 'report', 'tables', 'mpc_cost_sensitivity.csv'));
disp(T)

% figure: peak travel and peak acceleration on the 10 cm bump, both costs
big = T(T.BumpHeight_m == p.test.big_bump_height & T.Case ~= "Passive", :);
f = figure('Name', 'Cost sensitivity', 'Color', 'w', 'Position', [100 100 760 330]);
if isprop(f,'Theme'), theme(f,'light'); end
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
lab = categorical({'A: shared (5 mm)', 'B: Bryson (80 mm)'});
lab = reordercats(lab, {'A: shared (5 mm)', 'B: Bryson (80 mm)'});
pas = T(T.BumpHeight_m == p.test.big_bump_height & T.Case == "Passive", :);
vals = {reshape(big.PeakTravel_mm, 2, 2)', reshape(big.PeakBodyAccel_m_s2, 2, 2)'};
ttl = {'Peak travel, 10 cm bump (mm)', 'Peak body acc., 10 cm bump (m/s^2)'};
ref = [pas.PeakTravel_mm(1), pas.PeakBodyAccel_m_s2(1)];
for j = 1:2
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'off');
    b = bar(ax, lab, vals{j});
    b(1).FaceColor = [0.18 0.43 0.71];  b(2).FaceColor = [0.88 0.48 0];
    yline(ax, ref(j), ':', 'passive', 'Color', [0.4 0.4 0.4]);
    if j == 1, yline(ax, 1e3*p.travel_max, '--', 'limit', 'Color', [0.75 0.22 0.17]); end
    title(ax, ttl{j}, 'FontWeight', 'normal');
end
legend(nexttile(tl, 1), {'LQR (clipped)', 'MPC'}, 'Location', 'southoutside', 'Orientation', 'horizontal');
exportgraphics(f, fullfile(root, 'report', 'figures', 'fig_mpc_cost_sensitivity.pdf'), 'ContentType', 'vector');
resDir = fullfile(root, 'results');
if ~exist(resDir, 'dir'), mkdir(resDir); end
exportgraphics(f, fullfile(resDir, 'fig_mpc_cost_sensitivity.png'), 'Resolution', 200);
out = T;
end

function w = bryson_cost(p, pl)
% Bryson: travel 8 cm, tyre load +-30% of static, body accel 1 m/s^2, force 2 kN
tyreMax = 0.3*pl.static_load/p.kt;
qa = 1;
w.Q = diag([1/p.travel_max^2, 0, 1/tyreMax^2, 0]) + qa*(pl.Ca'*pl.Ca);
w.R = 1/p.force_max^2 + qa*pl.Da^2;
w.N = qa*pl.Ca'*pl.Da;
end
