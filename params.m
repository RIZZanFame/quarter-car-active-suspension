function p = params()
%PARAMS Single source of truth for every number used in the project.
%
%   p = params() returns a struct with the plant parameters, the force and
%   travel limits, the simulation settings, the road definitions and the MPC
%   settings.
%
%   RULE: no other file in this repository may define a physical or
%   simulation number. If a number is missing here, add it here and record
%   the change in docs/DECISIONS.md.
%
%   Owner: Person 1 (model owner). Status: frozen at the 6 Dec gate, except
%   for the force/travel limits which are confirmed with the lecturer on
%   3 Dec (docs/DECISIONS.md, D03).
%
%   Units: SI (m, s, kg, N, N*s/m). Displacements are deviations from static
%   equilibrium, positive upwards. Measuring from equilibrium cancels gravity
%   from the equations of motion.
%
%   See docs/WORKPLAN.md section 2 for the model and the parameter table.

% --- Plant (MathWorks Robust Control of Active Suspension example) --------
p.ms = 300;        % kg     sprung mass (a quarter of the body)
p.mu = 60;         % kg     unsprung mass (wheel, hub, brake)
p.ks = 16000;      % N/m    suspension spring stiffness
p.cs = 1000;       % N*s/m  suspension damping
p.kt = 190000;     % N/m    tyre vertical stiffness
p.g  = 9.81;       % m/s^2  gravity (used for the static tyre load only)

% --- Actuator and envelope limits (confirm 3 Dec: DECISIONS.md D03) ------
p.force_max  = 2000;   % N   |u| <= force_max (requested and applied)
p.travel_max = 0.08;   % m   |zs - zu| <= travel_max

% --- Simulation settings (identical for every controller) ----------------
p.sim.integrator = 'RK4';   % fixed-step Runge-Kutta 4
p.sim.dt         = 1e-3;    % s     fixed integration step for every run
p.sim.bump.T     = 10;      % s     bump test window
p.sim.road.T     = 30;      % s     irregular road window
p.sim.x0         = zeros(4,1);  % initial state, deviation from equilibrium

% --- Single bump: raised cosine (comparison protocol) --------------------
p.bump.height = 0.05;   % m     bump height
p.bump.length = 0.25;   % s     bump duration
p.bump.start  = 1.0;    % s     bump start time

% --- Irregular road: fixed seeds (never tune on the evaluation seed) -----
p.road.speed          = 20;         % m/s vehicle speed used to scale the profile
p.road.bandwidth      = [0.5 20];   % Hz  band-limited random signal
p.road.rms            = 0.01;       % m   target RMS road amplitude
p.road.seed_tuning    = 20261203;   % fixed seed for design and tuning
p.road.seed_eval      = 20261220;   % fixed seed for evaluation (do not tune on it)

% --- MPC baseline (provisional, DECISIONS.md D06) ------------------------
p.mpc.Ts         = 0.01;   % s   sampling time (5-10 ms allowed)
p.mpc.Np         = 100;    % -   prediction horizon in samples (1 s)
p.mpc.Nc         = 10;     % -   control horizon in samples
p.mpc.force_max  = p.force_max;
p.mpc.travel_max = p.travel_max;

% --- Metrics thresholds --------------------------------------------------
p.metrics.settle_threshold = 0.1;   % m/s^2  |accel| below this = recovered

% --- Static load reference -----------------------------------------------
p.static_load = (p.ms + p.mu) * p.g;   % N  total static tyre load

% --- Provenance ----------------------------------------------------------
p.version = '1.0';
p.date    = '2026-12-03';
end
