function s = control_settings()
%CONTROL_SETTINGS Settings shared by every controller (PID, LQR, MPC).
%   Compatibility adapter for the continuous LQR script. The sampled
%   designs and PID tuning read params.m directly.
%
%   Physical parameters, matrices and limits: params.m (plant via
%   quarter_car_displacement.m / build_plant.m). Road: make_bump.m.

p = params();

%% Objective: the SAME for every controller (from params.m, p.cost)
% Cost = w1*(travel/travelScale)^2 + w2*(accel/accelScale)^2
%      + w3*(dFt/(tyreScaleFraction*static load))^2 + w4*(Fa/Fmax)^2
% PID: tuning cost of fminsearch.  LQR and MPC: the same cost written as Q, R, N.
s.weights = p.cost.weights;                    % suspension travel, body accel., tyre-load variation, actuator force
s.travelScale = p.cost.travel_scale;           % m      normalization only; hard limit = p.travel_max
s.accelScale = p.cost.accel_scale;             % m/s^2  normalization only
s.tyreScaleFraction = p.cost.tyre_scale_fraction; % -   fraction of the static wheel load

%% Simulation with force limit (same solver accuracy for every controller)
s.odeRelTol = 1e-7;                 % relative tolerance of ode15s
s.odeAbsTol = 1e-9;                 % absolute tolerance of ode15s

%% Frequency-response analysis (same frequency grid for every controller)
s.freqMinExp = -1;                  % lowest frequency  = 10^freqMinExp rad/s
s.freqMaxExp = 3;                   % highest frequency = 10^freqMaxExp rad/s
s.freqPoints = 500;                 % number of frequencies

%% Diagnostics with a reduced force limit (never used for the main comparison)
s.demoForceFraction = 0.25;         % reduced limit = this fraction of the unlimited peak force

%% Output
s.saveResults = true;               % save CSV tables, figures and MAT files

%% MPC settings (from params.m, p.mpc; kept here so the whole group sees them)
s.mpcTs = p.mpc.Ts;                 % s      sampling time
s.mpcNp = p.mpc.Np;                 % -      prediction horizon (samples)
s.mpcNc = p.mpc.Nc;                 % -      control horizon (samples)
end
