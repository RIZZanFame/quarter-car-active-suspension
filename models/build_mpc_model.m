function build_mpc_model()
%BUILD_MPC_MODEL Build models/quarter_car_mpc.slx (quarter car + MPC).
%   Road velocity -> plant, full state -> ZOH (Ts) -> MPC (mpc_sl_step) ->
%   force limit -> plant. Fixed-step ode4 at p.sim.dt, same as the MATLAB loop.

mdl = 'quarter_car_mpc';
modelDir = fileparts(mfilename('fullpath'));
addpath(modelDir);
if bdIsLoaded(mdl), close_system(mdl, 0); end
f = fullfile(modelDir, [mdl '.slx']);
if exist(f, 'file'), delete(f); end

new_system(mdl, 'Model');
set_param(mdl, 'InitFcn', 'quarter_car_mpc_init;', ...
    'StopTime', 'mpcStopTime', 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', 'mpcDt', 'SignalLogging', 'off');

b = @(name) [mdl '/' name];
add_block('simulink/Sources/From Workspace', b('Road Velocity'), ...
    'VariableName', 'mpcRoadVel', 'Position', [40 250 130 280]);
add_block('simulink/Signal Routing/Mux', b('Plant In'), 'Inputs', '2', ...
    'Position', [400 150 405 260]);
add_block('simulink/Continuous/State-Space', b('Quarter Car'), ...
    'A', 'mpcPlant.A', 'B', '[mpcPlant.B mpcPlant.L]', 'C', 'eye(4)', 'D', 'zeros(4,2)', ...
    'X0', 'mpcPlant.x0', 'Position', [460 180 560 230]);
add_block('simulink/Discrete/Zero-Order Hold', b('Sample'), 'SampleTime', 'mpcTs', ...
    'Position', [120 95 155 125]);
add_block('simulink/User-Defined Functions/MATLAB Function', b('MPC'), ...
    'Position', [190 90 270 130]);
add_block('simulink/Discontinuities/Saturation', b('Force Limit'), ...
    'UpperLimit', 'mpcFmax', 'LowerLimit', '-mpcFmax', 'Position', [300 95 340 125]);
add_block('simulink/Math Operations/Gain', b('Travel'), 'Gain', '[1 0 0 0]', ...
    'Multiplication', 'Matrix(K*u)', 'Position', [640 160 690 190]);
add_block('simulink/Math Operations/Gain', b('Ca'), 'Gain', 'mpcPlant.Ca', ...
    'Multiplication', 'Matrix(K*u)', 'Position', [640 220 690 250]);
add_block('simulink/Math Operations/Gain', b('Da'), 'Gain', 'mpcPlant.Da', ...
    'Position', [640 280 690 310]);
add_block('simulink/Math Operations/Sum', b('Body Acc'), 'Inputs', '++', ...
    'Position', [730 235 750 275]);
add_block('simulink/Sinks/Scope', b('Scope'), 'NumInputPorts', '3', ...
    'Position', [880 150 920 320]);
add_block('simulink/Signal Routing/Mux', b('Log Mux'), 'Inputs', '3', ...
    'Position', [800 360 805 440]);
add_block('simulink/Sinks/To Workspace', b('To Workspace'), 'VariableName', 'mpcOut', ...
    'SaveFormat', 'Structure With Time', 'Position', [850 385 930 415]);

sf = sfroot;
ch = sf.find('-isa', 'Stateflow.EMChart', 'Path', b('MPC'));
ch.Script = sprintf(['function u = MPC(x)\n' ...
    'coder.extrinsic(''mpc_sl_step'');\n' ...
    'u = 0;\n' ...
    'u = mpc_sl_step(x);\n']);

add_line(mdl, 'Road Velocity/1', 'Plant In/2', 'autorouting', 'on');
add_line(mdl, 'Plant In/1', 'Quarter Car/1', 'autorouting', 'on');
add_line(mdl, 'Quarter Car/1', 'Sample/1', 'autorouting', 'on');
add_line(mdl, 'Sample/1', 'MPC/1', 'autorouting', 'on');
add_line(mdl, 'MPC/1', 'Force Limit/1', 'autorouting', 'on');
add_line(mdl, 'Force Limit/1', 'Plant In/1', 'autorouting', 'on');
add_line(mdl, 'Quarter Car/1', 'Travel/1', 'autorouting', 'on');
add_line(mdl, 'Quarter Car/1', 'Ca/1', 'autorouting', 'on');
add_line(mdl, 'Force Limit/1', 'Da/1', 'autorouting', 'on');
add_line(mdl, 'Ca/1', 'Body Acc/1', 'autorouting', 'on');
add_line(mdl, 'Da/1', 'Body Acc/2', 'autorouting', 'on');
add_line(mdl, 'Travel/1', 'Scope/1', 'autorouting', 'on');
add_line(mdl, 'Body Acc/1', 'Scope/2', 'autorouting', 'on');
add_line(mdl, 'Force Limit/1', 'Scope/3', 'autorouting', 'on');
add_line(mdl, 'Travel/1', 'Log Mux/1', 'autorouting', 'on');
add_line(mdl, 'Body Acc/1', 'Log Mux/2', 'autorouting', 'on');
add_line(mdl, 'Force Limit/1', 'Log Mux/3', 'autorouting', 'on');
add_line(mdl, 'Log Mux/1', 'To Workspace/1', 'autorouting', 'on');

save_system(mdl, f);
fprintf('saved %s\n', f);
end
