function plot_pid_report_figures(ctrl)
%PLOT_PID_REPORT_FIGURES Nominal-bump and frequency-response figures of the PID.
%   Writes report/figures/fig_pid_bump_comparison.pdf and
%   report/figures/fig_pid_road_to_travel.pdf from pid_design(params()).
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root, 'matlab')));
if nargin == 0, ctrl = pid_design(params()); end
p = ctrl.parameters;
road = make_bump(p);
cases = {ctrl.simulate_passive(road), ctrl.simulate_linear(road, 'PID linear'), ...
    ctrl.simulate_limited(road, true, 'PID limited + AW', p)};
names = {'Passive', 'PID linear (unlimited)', 'PID limited + AW'};
styles = {'k-', '-', '--'};
cols = {[0 0 0], [0.18 0.43 0.71], [0.88 0.48 0]};

f1 = figure('Color', 'w', 'Position', [100 60 820 900]);
if isprop(f1,'Theme'), theme(f1,'light'); end
tl = tiledlayout(f1, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
fields = {'travel', 'accel', 'totalTyreLoad', 'u'};
scale = [1000 1 1 1];
ylab = {'Travel (mm)', 'Body acc. (m/s^2)', 'Total tyre load (N)', 'Force (N)'};
for j = 1:4
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for k = 1:3
        if j == 4 && k == 1, continue; end
        plot(ax, road.t, scale(j)*cases{k}.(fields{j}), styles{k}, 'Color', cols{k}, 'LineWidth', 1.2);
    end
    if j == 1, yline(ax, 1000*[-p.travel_max p.travel_max], ':', 'Color', [0.75 0.22 0.17]); end
    if j == 3, yline(ax, 0, ':', 'Color', [0.75 0.22 0.17]); end
    if j == 4, yline(ax, [-p.force_max p.force_max], ':', 'Color', [0.75 0.22 0.17]); end
    xlim(ax, [0.8 4.0]); ylabel(ax, ylab{j});
end
xlabel(ax, 'Time (s)');
legend(nexttile(tl, 1), names, 'Location', 'northeast');
exportgraphics(f1, fullfile(root, 'report', 'figures', 'fig_pid_bump_comparison.pdf'), 'ContentType', 'vector');

% frequency response road displacement -> travel and -> body acceleration
fr = logspace(log10(0.2), log10(25), 600);  w = 2*pi*fr;
m = quarter_car_displacement(p);
cl = ctrl.closed_loop;
Hp = zeros(2, numel(w));  Hc = Hp;
for k = 1:numel(w)
    s = 1i*w(k);
    hp = m.C*((s*eye(4) - m.A)\m.E) + m.D(:, 2);
    hc = cl.C*((s*eye(size(cl.A)) - cl.A)\cl.B) + cl.D;
    Hp(:, k) = hp(1:2);  Hc(:, k) = hc(1:2);
end
modes = abs(eig(m.A))/(2*pi);  modes = unique(round(modes, 4));
fz = sqrt(p.kt/(p.ms + p.mu))/(2*pi);
f2 = figure('Color', 'w', 'Position', [100 100 820 620]);
if isprop(f2,'Theme'), theme(f2,'light'); end
tl2 = tiledlayout(f2, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
lab = {'|Y/Z_r| (-)', '|body acc./Z_r| (1/s^2)'};
for j = 1:2
    ax = nexttile(tl2); hold(ax, 'on'); grid(ax, 'on');
    loglog(ax, fr, abs(Hp(j, :)), 'k-', 'LineWidth', 1.2);
    loglog(ax, fr, abs(Hc(j, :)), '-', 'Color', cols{2}, 'LineWidth', 1.4);
    set(ax, 'XScale', 'log', 'YScale', 'log');
    xline(ax, [modes(:)' fz], ':', {'body', 'wheel', 'f_z'});
    ylabel(ax, lab{j}, 'Interpreter', 'tex');
end
xlabel(ax, 'Frequency (Hz)');
legend(nexttile(tl2, 1), {'Passive', 'PID'}, 'Location', 'southwest');
exportgraphics(f2, fullfile(root, 'report', 'figures', 'fig_pid_road_to_travel.pdf'), 'ContentType', 'vector');
end
