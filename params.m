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

% --- Plant (MathWorks Active Suspension Control Design example) -----------
p.ms = 300;        % kg     sprung mass (a quarter of the body)        [mb]
p.mu = 60;         % kg     unsprung mass (wheel, hub, brake)         [mw]
p.ks = 16000;      % N/m    suspension spring stiffness               [ks]
p.bs = 1000;       % N*s/m  suspension damping (brief: b_s)           [bs]
p.kt = 190000;     % N/m    tyre vertical stiffness                   [kt]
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

% --- Irregular road: fixed seeds (never tune on the evaluation seed) -----
p.road.speed          = 20;         % m/s vehicle speed used to scale the profile
p.road.bandwidth      = [0.5 20];   % Hz  band-limited random signal
p.road.rms            = 0.01;       % m   target RMS road displacement
p.road.seed_tuning    = 20261203;   % fixed seed for design and tuning
p.road.seed_eval      = 20261220;   % fixed seed for evaluation (do not tune on it)

% --- Filtered PID design and local simulation-based tuning ----------------
p.pid.Tf = 0.01;                       % s    derivative-filter time constant
p.pid.Taw = 0.05;                      % s    anti-windup tracking time constant
p.pid.initial_gains = [12000 3000 800]; % [Kp Ki Kd], SI controller units
p.pid.gain_lower = [1 1 0.1];
p.pid.gain_upper = [200000 200000 10000];
p.pid.max_iterations = 200;
p.pid.max_evaluations = 400;
p.pid.weights = [0.20 0.60 0.10 0.10]; % travel, acceleration, tyre load, force
p.pid.travel_scale = 0.005;            % m    objective normalization only
p.pid.acceleration_scale = 1;          % m/s^2
p.pid.tyre_scale_fraction = 0.15;      % fraction of static tyre load
p.pid.run_antiwindup_demo = true;
p.pid.save_results = true;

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
p.version = '1.2';
p.date    = '2026-12-08';
end
