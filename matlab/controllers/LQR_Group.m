%% Continuous-time LQR illustration (requires Control System Toolbox)
% For the sampled, force-limited comparison use lqr_design and MPC_Group.
% Run it from the repository. Every number comes from params.m (single
% source of truth, DECISIONS.md D23): plant, limits, road and cost.

clc
close all
clear

%% Load the shared model, road and settings
addpath(genpath(fileparts(fileparts(mfilename('fullpath')))));
P0 = params();
m0 = quarter_car_displacement(P0);   % matrices A, B, E, C, D (state [zs; zs_dot; zu; zu_dot])
A = m0.A;  B = m0.B;  E = m0.E;  C = m0.C;  D = m0.D;
ms = P0.ms;  mu = P0.mu;  Fmax = P0.force_max;  tmax = P0.travel_max;
plant = ss(A, [B E], C, D);
road = make_bump(P0);                % time vector t and road profile zr
t = road.t;  zr = road.zr;
cs = control_settings();             % shared settings (same objective as the PID)

t  = t(:);                  % column vectors for lsim
zr = zr(:);

%% Controllability
% the controllability matrix must be full rank (= 4)
rank(ctrb(A,B))

%% LQR weights
% Same objective used to tune the PID:
% J = w1*(travel/s1)^2 + w2*(acc/s2)^2 + w3*(dFt/s3)^2 + w4*(Fa/s4)^2
w  = cs.weights;                              % [travel, acceleration, tyre load, force]
s1 = cs.travelScale;                          % travel scale [m]
s2 = cs.accelScale;                           % acceleration scale [m/s^2]
s3 = cs.tyreScaleFraction*(ms+mu)*P0.g;      % tyre load scale [N]
s4 = Fmax;                                     % force scale [N]

% rows of C used in the cost (from quarter_car_displacement.m)
C_travel = C(1,:);          % travel = zs - zu
C_acc    = C(2,:);          % body acceleration = C_acc*x + D_acc*Fa
D_acc    = D(2,1);
C_tyre   = C(3,:);          % dynamic tyre load (road = 0 in the design)

% the body acceleration depends also on Fa, so we need the cross term N
Q = w(1)/s1^2*(C_travel'*C_travel) + w(2)/s2^2*(C_acc'*C_acc) + w(3)/s3^2*(C_tyre'*C_tyre);
R = w(4)/s4^2 + w(2)/s2^2*D_acc^2;
N = w(2)/s2^2*C_acc'*D_acc;

%% LQR gain
% only B (actuator force) is used, not E (the road cannot be controlled)
K = lqr(A, B, Q, R, N)

% poles before and after the control
disp('Passive poles:')
damp(A)
disp('LQR closed-loop poles:')
damp(A - B*K)

%% Simulation
% passive suspension: Fa = 0
y_pass = lsim(plant, [zeros(size(t)) zr], t);

% LQR: Fa = -K*x, the only input is the road
sys_LQR = ss(A - B*K, E, C - D(:,1)*K, D(:,2));
[y_LQR, ~, x_LQR] = lsim(sys_LQR, zr, t);
Fa_LQR = -x_LQR*K';

% check the actuator limit
fprintf('Max force LQR = %.0f N (limit %.0f N)\n', max(abs(Fa_LQR)), Fmax)
if max(abs(Fa_LQR)) > Fmax
    disp('WARNING: the LQR force is above the actuator limit')
end

% check the travel limit
fprintf('Max travel LQR = %.1f mm (limit %.0f mm)\n', 1000*max(abs(y_LQR(:,1))), 1000*tmax)

%% Plots: passive vs LQR
figure('Name','Suspension travel'); hold on; grid on
plot(t, 1000*y_pass(:,1))
plot(t, 1000*y_LQR(:,1))
yline(1000*tmax,'k--'); yline(-1000*tmax,'k--');
legend('passive','LQR')
title('Suspension travel')
xlabel('Time [s]'); ylabel('z_s - z_u [mm]')

figure('Name','Body acceleration'); hold on; grid on
plot(t, y_pass(:,2))
plot(t, y_LQR(:,2))
legend('passive','LQR')
title('Body acceleration')
xlabel('Time [s]'); ylabel('acceleration [m/s^2]')

figure('Name','Dynamic tyre load'); hold on; grid on
plot(t, y_pass(:,3))
plot(t, y_LQR(:,3))
legend('passive','LQR')
title('Dynamic tyre load')
xlabel('Time [s]'); ylabel('\DeltaF_t [N]')

figure('Name','Actuator force'); hold on; grid on
plot(t, Fa_LQR)
yline(Fmax,'k--'); yline(-Fmax,'k--');
title('Actuator force LQR')
xlabel('Time [s]'); ylabel('F_a [N]')

%% Performance indices (positive = better than passive)
% RMS index
KPI_rms.travel = (1 - rms(y_LQR(:,1))/rms(y_pass(:,1)))*100;
KPI_rms.acc    = (1 - rms(y_LQR(:,2))/rms(y_pass(:,2)))*100;
KPI_rms.tyre   = (1 - rms(y_LQR(:,3))/rms(y_pass(:,3)))*100;

% peak index
KPI_max.travel = (1 - max(abs(y_LQR(:,1)))/max(abs(y_pass(:,1))))*100;
KPI_max.acc    = (1 - max(abs(y_LQR(:,2)))/max(abs(y_pass(:,2))))*100;
KPI_max.tyre   = (1 - max(abs(y_LQR(:,3)))/max(abs(y_pass(:,3))))*100;

KPI_rms
KPI_max

%% Frequency response (road -> travel and road -> acceleration)
figure('Name','Bode travel');
bodemag(plant(1,2), sys_LQR(1,1)); grid on
legend('passive','LQR'); title('Road to suspension travel')

figure('Name','Bode acceleration');
bodemag(plant(2,2), sys_LQR(2,1)); grid on
legend('passive','LQR'); title('Road to body acceleration')

%% Save the results
if cs.saveResults
    save(fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'results','LQR_results.mat'),'K','Q','R','N','t','zr','y_pass','y_LQR','Fa_LQR','KPI_rms','KPI_max')
end
