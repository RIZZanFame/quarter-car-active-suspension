function [p, ctrl, road] = quarter_car_pid_init()
%QUARTER_CAR_PID_INIT Prepare the shared data used by quarter_car.slx.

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

assignin('base', 'p', p);
assignin('base', 'ctrl', ctrl);
assignin('base', 'road', road);
assignin('base', 'slPlant', slPlant);
assignin('base', 'roadInput', roadInput);
assignin('base', 'slParamsVersion', p.version);
assignin('base', 'simStopTime', p.sim.bump.T);
end
