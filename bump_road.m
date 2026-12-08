t  = (0:1e-3:5)';                 % time
h  = 0.05; T = 0.25; t0 = 0.5;    % height, duration, start
zr = (t >= t0 & t <= t0+T) .* h/2 .* (1 - cos(2*pi*(t - t0)/T));

figure;
plot(t, zr*100, 'LineWidth', 1.5)
xlim([0 1.5]); grid on
xlabel('Time [s]'); ylabel('Road profile z_r [cm]');
title('Road bump (raised cosine, 5 cm, 0.25 s)');