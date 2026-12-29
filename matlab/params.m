function p = params()
%PARAMS Single source of truth for every number used in the project.
%
%   p = params() returns a struct with the plant parameters, the force and
%   travel limits, the simulation settings, the road definitions and the PID
%   and MPC settings.
%
%   PLANT FORM (official project brief, Rajamani representation):
%       state        x = [zs - zu;  zs_dot;  zu - zr;  zu_dot]
%       input        u = Fa (actuator force, N)
%       disturbance  zr_dot (ROAD VELOCITY, m/s)
%   See docs/REQUIREMENTS.md section 3 and docs/WORKPLAN.md section 2.3.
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

% --- Plant: model1.m values of the PID team, D23 working values ---
%   Replaces the MathWorks example set of D02 (300 kg / 60 kg / 16 kN/m /
%   1 kN*s/m / 190 kN/m). Modes: body ~1.10 Hz, wheel ~11.5 Hz.
p.ms = 400;        % kg     sprung mass (a quarter of the body)        [mb]
p.mu = 50;         % kg     unsprung mass (wheel, hub, brake)         [mw]
p.ks = 20000;      % N/m    suspension spring stiffness               [ks]
p.bs = 2000;       % N*s/m  suspension damping (brief: b_s)           [bs]
p.kt = 250000;     % N/m    tyre vertical stiffness                   [kt]
p.g  = 9.81;       % m/s^2  gravity (static tyre load only)

% --- State representation (frozen: build_plant, run_test and logs rely on it)
p.state_names = {'zs-zu', 'zs_dot', 'zu-zr', 'zu_dot'};

% --- Actuator and envelope limits (confirm 3 Dec: DECISIONS.md D03) ------
p.force_max  = 2000;   % N   |u| <= force_max (requested and applied)
p.travel_max = 0.08;   % m   |x1| = |zs - zu| <= travel_max

% --- Simulation settings (identical for every controller) ----------------
p.sim.integrator = 'RK4';   % fixed-step Runge-Kutta 4
p.sim.dt         = 1e-3;    % s     fixed integration step for every run
p.sim.bump.T     = 10;      % s     bump test window
p.sim.road.T     = 30;      % s     irregular road window
p.sim.x0         = zeros(4,1);  % initial state, deviation from equilibrium

% --- Single bump: raised cosine (comparison protocol) --------------------
%   zr(t) = h/2 * (1 - cos(2*pi*(t-t0)/L)) on [t0, t0+L], zero elsewhere.
%   The plant input is zr_dot; make_bump returns both signals.
p.bump.height = 0.05;   % m     bump height
p.bump.length = 0.25;   % s     bump duration
p.bump.start  = 1.0;    % s     bump start time

% --- Test protocol shared by every controller -----------------------------
p.test.big_bump_height = 0.10;          % m   saturation test = largest bump of the design range
p.test.mass_factors    = [0.8 1.0 1.3]; % -   sprung-mass robustness (unladen, nominal, laden)
p.test.road_bump_height = [0.02 p.test.big_bump_height]; % m  random bumps on the irregular road

% Mixed course in metres. Each row gives start, length and signed height.
p.course.events = [25 12 .05; 105 4 .035; 111 4 .035; 185 5 -.04];
p.course.edges = [0 80 160 240 360 480];
p.course.sections = {'hump','pair','pothole','smooth','rough'};
p.course.speeds = [15 20 30]; % m/s
p.course.rms = [.003 .010];    % m before the boundary tapers
p.test.mild_height = .01;
% Separate design sweep. Each row scales travel, acceleration, tyre and force.
p.test.multipliers = [1 1 1 1; 1 2 1 1; 1 4 1 1; 1 8 2 1; 1 16 2 2];
p.test.pid_grid = [1 1 400; 1 1 1200; 5000 1000 800; 12000 3000 800];

% --- Irregular road: fixed seeds (never tune on the evaluation seed) -----
p.road.speed          = 20;         % m/s converts physical bump length to duration
p.road.bandwidth      = [0.5 20];   % Hz  band-limited random signal
p.road.rms            = 0.01;       % m   target RMS road displacement
p.road.seed_tuning    = 20261203;   % fixed seed for design and tuning
p.road.seed_eval      = 20261220;   % fixed seed for evaluation (do not tune on it)

% --- Shared objective (the SAME for PID, LQR and MPC; group cost, 13 Dec) --
%   J = w1*(travel/travel_scale)^2 + w2*(accel/accel_scale)^2
%     + w3*(dFt/(tyre_scale_fraction*static load))^2 + w4*(Fa/force_max)^2
%   PID: fminsearch cost. LQR and MPC: the same cost as Q, R, N (weights.m).
p.cost.weights             = [0.65 0.20 0.05 0.10]; % travel, accel, tyre load, force
p.cost.travel_scale        = 0.005;  % m      normalization only (limit = travel_max)
p.cost.accel_scale         = 1;      % m/s^2  normalization only
p.cost.tyre_scale_fraction = 0.15;   % -      fraction of the static tyre load

% --- Individual LQR Comfort only (design at nominal sprung mass) ----------
% Multipliers in cost order. The shared cost and the MPC are unchanged.
p.lqrComfort.mult = [.039 1 3.13 1.756];
p.lqrComfort.state = [74460 9200 317600 4133]; % N/m, Ns/m, N/m, Ns/m
p.lqrComfort.change = 464070; % N/m, tyre change per sample
p.lqrComfort.threshold = 3159; % N, internal signal dead band
p.lqrComfort.reverse = .4555; % fraction on the compression side
p.lqrComfort.knee = .04889; % m, projected travel soft stop
p.lqrComfort.lookahead = .00938; % s, extrapolate current relative velocity
p.lqrComfort.stiffness = 61190; % N/m

% --- Filtered PID design and local simulation-based tuning ----------------
p.pid.Tf = 0.01;                       % s    derivative-filter time constant
p.pid.Taw = 0.05;                      % s    anti-windup tracking time constant
p.pid.initial_gains = [12000 3000 800]; % [Kp Ki Kd], SI controller units
p.pid.gain_lower = [1 1 0.1];
p.pid.gain_upper = [200000 200000 10000];
p.pid.max_iterations = 200;
p.pid.max_evaluations = 400;
p.pid.run_antiwindup_demo = true;
p.pid.save_results = true;

% --- MPC baseline (DECISIONS.md D06) ------------------------
p.mpc.Ts         = 0.01;   % s   sampling time (5-10 ms allowed)
p.mpc.Np         = 100;    % -   prediction horizon in samples (1 s)
p.mpc.Nc         = 10;     % -   control horizon in samples
p.mpc.tyre_min_fraction = 0.60; % -  tyre load >= this fraction of static load in the prediction (NaN = off)

% --- Metrics thresholds --------------------------------------------------
p.metrics.settle_threshold = 0.1;   % m/s^2  |accel| below this = recovered

% --- Static load reference -----------------------------------------------
p.static_load = (p.ms + p.mu) * p.g;   % N  total static tyre load

% --- Provenance ----------------------------------------------------------
p.version = '2.0';
p.date    = '2026-12-13';
end
