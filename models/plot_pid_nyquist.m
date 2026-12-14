function [fig, data] = plot_pid_nyquist(ctrl)
%PLOT_PID_NYQUIST Nyquist locus of the unsaturated quarter_car.slx travel loop.
%   From the project root: addpath(genpath(pwd)); plot_pid_nyquist();
%   Pass a controller returned by pid_design to reuse an existing tuning.
if nargin == 0
    ctrl = pid_design(params());
end
plant = build_plant(ctrl.parameters);
% Zero road velocity. Negative travel feedback gives characteristic 1 + L.
% Include the slow integral crossover as well as both mechanical modes.
w = logspace(-7, 5, 12001);
loop = arrayfun(@return_ratio, w);
[~, k] = min(abs(1 + loop));
wNear = fminbnd(@(v) abs(1 + return_ratio(v)), w(k-1), w(k+1));
near = return_ratio(wNear);
data = struct('omega', w, 'loop', loop, 'closestOmega', wNear, ...
    'minDistance', abs(1 + near));

fig = figure('Name', 'Quarter-car PID Nyquist diagram', 'Color', 'white', ...
    'Position', [100 100 970 480]);
layout = tiledlayout(fig, 1, 2, 'Padding', 'compact', 'TileSpacing', 'compact');
title(layout, 'Quarter-car suspension  |  PID Nyquist diagram', 'Color', 'black');
blue = [0.03 0.32 0.55];
orange = [0.73 0.30 0.08];
for panel = 1:2
    ax = nexttile(layout);
    hold(ax, 'on');
    selected = true(size(w));
    if panel == 2
        selected = w >= 0.01;
    end
    z = loop(selected);
    pos = plot(ax, real(z), imag(z), '-', 'Color', blue, 'LineWidth', 2);
    neg = plot(ax, real(z), -imag(z), '--', 'Color', orange, 'LineWidth', 1.35);
    axis(ax, 'equal');
    grid(ax, 'on');
    box(ax, 'on');
    ax.Color = 'white';
    ax.XColor = [0.13 0.16 0.2];
    ax.YColor = ax.XColor;
    xlabel(ax, 'Real part of L');
    ylabel(ax, 'Imaginary part of L');
    if panel == 1
        plot(ax, [-1 real(near)], [0 imag(near)], ':k', 'LineWidth', 1.5);
        plot(ax, -1, 0, 'x', 'Color', [0.67 0.08 0.15], 'MarkerSize', 10, 'LineWidth', 2);
        plot(ax, real(near), imag(near), 'ko', 'MarkerFaceColor', 'white');
        text(ax, -1, 0.10, sprintf('min |1 + L| = %.4f', data.minDistance), 'Color', 'black');
        xlim(ax, [-1.2 max(0.65, 1.1*max(real(z)))]);
        ylim(ax, [-1.1 1.1]);
        title(ax, 'Critical point and nearest approach', 'Color', 'black');
        lg = legend(ax, [pos neg], {'Positive frequency','Negative frequency'}, ...
            'Location', 'southwest');
        set(lg, 'TextColor', 'black', 'Color', 'white');
    else
        pad = 1.12 * max(abs(imag(z)));
        ylim(ax, [-pad pad]);
        % Mark motion along the positive-frequency branch near each resonance.
        poles = eig(plant.A);
        for hz = abs(poles(imag(poles) > 0))'/(2*pi)
            at = return_ratio(2*pi*hz);
            ahead = return_ratio(2*pi*hz*1.01);
            step = 0.045 * (ahead - at) / abs(ahead - at);
            quiver(ax, real(at), imag(at), real(step), imag(step), 0, ...
                'Color', blue, 'LineWidth', 1.5, 'MaxHeadSize', 1.4);
        end
        title(ax, 'Mechanical band  |  |\omega| \geq 0.01 rad/s', 'Color', 'black');
    end
end

    function value = return_ratio(omega)
        s = 1i * omega;
        compliance = plant.C_travel * ((s*eye(4) - plant.A) \ plant.B) + plant.D_travel;
        pid = ctrl.Kp + ctrl.Ki/s + ctrl.Kd*s/(1 + ctrl.Tf*s);
        value = compliance * pid;
    end
end
