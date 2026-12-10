function s = control_settings()
%CONTROL_SETTINGS Settings shared by every controller (PID, LQR, MPC).
%   s = control_settings() returns one struct with all the values that more
%   than one controller uses. Change a value ONLY here: PID_Group.m,
%   LQR_Group.m and the MPC script all read this file, so they update
%   automatically.
%
%   Physical parameters, matrices and limits (Fmax, tmax) stay in model1.m.
%   The road (time vector and bump) stays in bump_road.m.
%   Settings used by one controller only (e.g. PID filter, gain bounds) stay
%   in that controller's script.

%% Objective: the SAME for every controller
% Cost = w1*(travel/travelScale)^2 + w2*(accel/accelScale)^2
%      + w3*(dFt/(tyreScaleFraction*static load))^2 + w4*(Fa/Fmax)^2
% PID: tuning cost of fminsearch.  LQR and MPC: the same cost written as Q, R, N.
s.weights = [0.65 0.20 0.05 0.10];  % suspension travel, body accel., tyre-load variation, actuator force
s.travelScale = 0.005;              % m      normalization only; hard limit = tmax (model1.m)
s.accelScale = 1;                   % m/s^2  normalization only
s.tyreScaleFraction = 0.15;         % -      fraction of the static wheel load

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

%% MPC settings (used by the MPC only; kept here so the whole group sees them)
s.mpcTs = 0.01;                     % s      sampling time
s.mpcNp = 100;                      % -      prediction horizon (samples)
s.mpcNc = 10;                       % -      control horizon (samples)
end