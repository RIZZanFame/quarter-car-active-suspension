function quarter_car_mpc_init()
%QUARTER_CAR_MPC_INIT Data for quarter_car_mpc.slx (called by its InitFcn).
%   Bump height from the base variable mpcBumpHeight if it exists
%   (e.g. 0.10 for the saturation test), otherwise the nominal bump.

modelDir = fileparts(mfilename('fullpath'));
src = fullfile(fileparts(modelDir), 'matlab');
addpath(modelDir, src, fullfile(src, 'plant'), fullfile(src, 'controllers'), fullfile(src, 'roads'));

p = params();
pl = build_plant(p);
ctrl = mpc_design(p);

h = p.bump.height;
if evalin('base', 'exist(''mpcBumpHeight'', ''var'')')
    h = evalin('base', 'mpcBumpHeight');
end
road = make_bump(p, struct('height', h));

mpc_sl_step('init', ctrl);

assignin('base', 'mpcCtrl', ctrl);
assignin('base', 'mpcPlant', pl);
assignin('base', 'mpcRoad', road);
assignin('base', 'mpcRoadVel', [road.t road.zr_dot]);
assignin('base', 'mpcTs', ctrl.Ts);
assignin('base', 'mpcFmax', ctrl.constraints.force_max);
assignin('base', 'mpcDt', p.sim.dt);
assignin('base', 'mpcStopTime', road.t(end));
end
