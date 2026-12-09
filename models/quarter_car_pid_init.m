function [p, ctrl, road] = quarter_car_pid_init()
%QUARTER_CAR_PID_INIT Prepare the shared data used by quarter_car.slx.
%
%   CONTROL MODE. The base-workspace variable ctrlMode selects which case of
%   PID_Group.m the diagram reproduces, so the model covers the same three
%   curves the report plots:
%       0  passive        controller disabled, actuator force zero
%       1  PID unlimited  filtered PID, no force limit, no anti-windup
%       2  PID limited    filtered PID, +/-p.force_max, back-calculation AW
%   The default is 2. A value already present in the base workspace wins, so
%   tests/validate_simulink_pid.m can sweep all three modes without editing
%   the model; run `clear ctrlMode` to return to the default.

modelDirectory = fileparts(mfilename('fullpath'));
sourceRoot = fullfile(fileparts(modelDirectory), 'matlab');
addpath(modelDirectory, sourceRoot, fullfile(sourceRoot, 'plant'), ...
    fullfile(sourceRoot, 'controllers'), fullfile(sourceRoot, 'roads'));

p = params();
versionIsCurrent = evalin('base', ...
    'exist(''slParamsVersion'', ''var'') && strcmp(slParamsVersion, params().version)');
if versionIsCurrent && evalin('base', 'exist(''ctrl'', ''var'') == 1')
    ctrl = evalin('base', 'ctrl');
else
    ctrl = pid_design(p);
end
road = make_bump(p);
slPlant = quarter_car_displacement(p);
roadInput = timeseries(road.zr, road.t, 'Name', 'Road displacement (m)');

if evalin('base', 'exist(''ctrlMode'', ''var'') == 1')
    ctrlMode = evalin('base', 'ctrlMode');
else
    ctrlMode = 2;
end
assert(isscalar(ctrlMode) && any(ctrlMode == [0, 1, 2]), ...
    'quarter_car_pid_init:BadCtrlMode', ...
    'ctrlMode must be 0 (passive), 1 (PID unlimited) or 2 (PID limited), got %s.', ...
    mat2str(ctrlMode));

assignin('base', 'p', p);
assignin('base', 'ctrl', ctrl);
assignin('base', 'road', road);
assignin('base', 'slPlant', slPlant);
assignin('base', 'roadInput', roadInput);
assignin('base', 'ctrlMode', ctrlMode);
assignin('base', 'slParamsVersion', p.version);
assignin('base', 'simStopTime', p.sim.bump.T);
end
