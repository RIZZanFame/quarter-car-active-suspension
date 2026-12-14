function [p, ctrl, road] = quarter_car_pid_init()
%QUARTER_CAR_PID_INIT Prepare the shared workspace data used by quarter_car.slx.
%
%   PLANT REPRESENTATION. Uses the official Rajamani state-space model from
%   build_plant(p) (docs/DECISIONS.md D14):
%       x = [zs - zu;  zs_dot;  zu - zr;  zu_dot]
%       x_dot = A*x + B*u + L*zr_dot
%   driven by the actuator force u and the road velocity zr_dot.
%
%   CONTROL MODE. The base-workspace variable ctrlMode selects which closed-loop
%   configuration quarter_car.slx simulates:
%       0  passive          controller disabled, actuator force identically zero
%       1  PID unlimited    filtered PID, actuator limit bypassed, no anti-windup
%       2  PID limited + AW filtered PID, +/-p.force_max, back-calculation AW (default)
%       3  PID limited      filtered PID, +/-p.force_max, anti-windup disabled
%
%   OVERRIDES FOR SWEEPS. An optional base-workspace struct slOverrides lets
%   validation and robustness scripts vary operating conditions while holding
%   the nominal tuned PID gains fixed:
%       slOverrides.p          parameter struct override (e.g. perturbed ms or force_max)
%       slOverrides.force_max  scalar actuator limit override [N]
%       slOverrides.ms         scalar sprung-mass override [kg]
%       slOverrides.Taw        scalar anti-windup tracking-time override [s]
%       slOverrides.road       road struct from make_bump or make_random_road
%       slOverrides.ctrl       precomputed controller struct from pid_design
%   Run `clear ctrlMode slOverrides` to return to nominal defaults.

modelDirectory = fileparts(mfilename('fullpath'));
sourceRoot = fullfile(fileparts(modelDirectory), 'matlab');
addpath(modelDirectory, sourceRoot, fullfile(sourceRoot, 'plant'), ...
    fullfile(sourceRoot, 'controllers'), fullfile(sourceRoot, 'roads'));

pNominal = params();
overrides = struct();
if evalin('base', 'exist(''slOverrides'', ''var'') == 1')
    candidate = evalin('base', 'slOverrides');
    if isstruct(candidate)
        overrides = candidate;
    end
end

% Cache the nominal tuned controller so mode/robustness sweeps do not retune.
if isfield(overrides, 'ctrl') && ~isempty(overrides.ctrl)
    ctrl = overrides.ctrl;
else
    cacheValid = evalin('base', ...
        'exist(''slNominalParams'', ''var'') == 1 && exist(''slNominalPID'', ''var'') == 1');
    if cacheValid
        cachedNominal = evalin('base', 'slNominalParams');
        cacheValid = isequal(cachedNominal, pNominal);
    end
    if cacheValid
        ctrl = evalin('base', 'slNominalPID');
    else
        ctrl = pid_design(pNominal);
        assignin('base', 'slNominalPID', ctrl);
        assignin('base', 'slNominalParams', pNominal);
    end
end

p = pNominal;
if isfield(overrides, 'p') && isstruct(overrides.p)
    p = overrides.p;
end
if isfield(overrides, 'ms') && ~isempty(overrides.ms)
    p.ms = overrides.ms;
    p.static_load = (p.ms + p.mu) * p.g;
end
if isfield(overrides, 'force_max') && ~isempty(overrides.force_max)
    p.force_max = overrides.force_max;
end

if isfield(overrides, 'road') && isstruct(overrides.road)
    road = overrides.road;
else
    road = make_bump(p);
end

slTaw = ctrl.antiwindup.tracking_time;
if isfield(overrides, 'Taw') && ~isempty(overrides.Taw)
    slTaw = overrides.Taw;
end
assert(isscalar(slTaw) && isfinite(slTaw) && slTaw > 0, ...
    'quarter_car_pid_init:BadTaw', 'Anti-windup tracking time slTaw must be positive.');

slPlant = build_plant(p);
roadInput = timeseries(road.zr, road.t, 'Name', 'Road displacement (m)');
roadVelInput = timeseries(road.zr_dot, road.t, 'Name', 'Road velocity (m/s)');

if evalin('base', 'exist(''ctrlMode'', ''var'') == 1')
    ctrlMode = evalin('base', 'ctrlMode');
else
    ctrlMode = 2;
end
assert(isscalar(ctrlMode) && any(ctrlMode == [0, 1, 2, 3]), ...
    'quarter_car_pid_init:BadCtrlMode', ...
    ['ctrlMode must be 0 (passive), 1 (PID unlimited), ', ...
    '2 (PID limited + AW) or 3 (PID limited, no AW), got %s.'], ...
    mat2str(ctrlMode));

assignin('base', 'p', p);
assignin('base', 'ctrl', ctrl);
assignin('base', 'slTaw', slTaw);
assignin('base', 'road', road);
assignin('base', 'slPlant', slPlant);
assignin('base', 'roadInput', roadInput);
assignin('base', 'roadVelInput', roadVelInput);
assignin('base', 'ctrlMode', ctrlMode);
assignin('base', 'slParamsVersion', pNominal.version);
assignin('base', 'simStopTime', road.t(end));
end
