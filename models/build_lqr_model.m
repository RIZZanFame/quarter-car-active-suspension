function modelFile = build_lqr_model(comfort)
%BUILD_LQR_MODEL Create the standalone quarter-car LQR Simulink model.
%   modelFile = build_lqr_model() writes quarter_car_lqr.slx beside this
%   function and returns its path. An existing model file is reused.
%   Owner: LQR team. Use validate_simulink_lqr for the comparison test.

% Pass true for a separate model with the nonlinear comfort law.
if nargin<1, comfort = false; end
mdl = 'quarter_car_lqr';
if comfort, mdl = 'quarter_car_lqr_comfort'; end
modelDir = fileparts(mfilename('fullpath'));
modelFile = fullfile(modelDir, [mdl '.slx']);
if isfile(modelFile)
    fprintf('Using existing model: %s\n', modelFile);
    return
end

root = fileparts(modelDir);
addpath(genpath(fullfile(root, 'matlab')));
p = params();
if comfort, ctrl = lqr_comfort(p); else, ctrl = lqr_design(p); end
plant = ctrl.plant;
road = make_bump(p);

new_system(mdl, 'Model', 'ErrorIfShadowed');
closeNewModel = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>
set_param(mdl, 'StartTime', '0', 'StopTime', num2str(road.t(end), 17), ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
    'FixedStep', num2str(p.sim.dt, 17), 'SignalLogging', 'off', ...
    'ReturnWorkspaceOutputs', 'on');

% Embed the default run's data so the saved model can be opened and run
% directly, even in a fresh session with no variables in the base workspace.
ws = get_param(mdl, 'ModelWorkspace');
ws.DataSource = 'Model File';
assignin(ws, 'lqrPlant', plant);
assignin(ws, 'lqrK', ctrl.K);
assignin(ws, 'lqrTs', ctrl.Ts);
assignin(ws, 'lqrForceMax', ctrl.constraints.force_max);
assignin(ws, 'lqrRoadVel', [road.t road.zr_dot]);

b = @(name) [mdl '/' name];
add_block('simulink/Sources/From Workspace', b('Road Velocity'), ...
    'VariableName', 'lqrRoadVel', 'SampleTime', '0', 'Interpolate', 'on', ...
    'Position', [40 248 139 282]);
add_block('simulink/Signal Routing/Mux', b('Plant Inputs'), ...
    'Inputs', '2', 'Position', [189 209 194 281]);
add_block('simulink/Continuous/State-Space', b('Quarter Car'), ...
    'A', 'lqrPlant.A', 'B', '[lqrPlant.B lqrPlant.L]', ...
    'C', 'eye(4)', 'D', 'zeros(4,2)', 'X0', 'lqrPlant.x0', ...
    'Position', [246 222 355 268]);
add_block('simulink/Discrete/Zero-Order Hold', b('Sample States'), ...
    'SampleTime', 'lqrTs', 'Orientation', 'left', ...
    'Position', [419 93 491 127]);
add_block('simulink/Math Operations/Gain', b('LQR Feedback'), ...
    'Gain', '-lqrK', 'Multiplication', 'Matrix(K*u)', ...
    'Orientation', 'left', 'Position', [298 92 369 128]);
add_block('simulink/Discontinuities/Saturation', b('Force Limit'), ...
    'UpperLimit', 'lqrForceMax', 'LowerLimit', '-lqrForceMax', ...
    'Orientation', 'left', 'Position', [189 93 247 127]);

add_block('simulink/Math Operations/Gain', b('Suspension Travel'), ...
    'Gain', 'lqrPlant.C_travel', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [529 199 604 231]);
add_block('simulink/Math Operations/Gain', b('Acceleration from States'), ...
    'Gain', 'lqrPlant.Ca', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [529 259 604 291]);
add_block('simulink/Math Operations/Gain', b('Acceleration from Force'), ...
    'Gain', 'lqrPlant.Da', 'Position', [529 321 604 353]);
add_block('simulink/Math Operations/Sum', b('Body Acceleration'), ...
    'Inputs', '++', 'Position', [673 281 695 325]);
add_block('simulink/Sinks/Scope', b('Scope'), 'NumInputPorts', '3', ...
    'Position', [808 191 851 320]);
add_block('simulink/Signal Routing/Mux', b('Log Channels'), ...
    'Inputs', '3', 'Position', [764 400 769 485]);
add_block('simulink/Sinks/To Workspace', b('To Workspace'), ...
    'VariableName', 'lqrOut', 'SaveFormat', 'Structure With Time', ...
    'Position', [808 426 903 458]);

connect = @(from, to) add_line(mdl, from, to, 'autorouting', 'on');
connect('Road Velocity/1', 'Plant Inputs/2');
connect('Plant Inputs/1', 'Quarter Car/1');
set_param(connect('Quarter Car/1', 'Sample States/1'), 'Name', 'x');
connect('Sample States/1', 'LQR Feedback/1');
if comfort
    add_comfort_feedback(mdl,ctrl.comfort);
else
    set_param(connect('LQR Feedback/1', 'Force Limit/1'), 'Name', 'u requested');
end
set_param(connect('Force Limit/1', 'Plant Inputs/1'), 'Name', 'u applied');
connect('Quarter Car/1', 'Suspension Travel/1');
connect('Quarter Car/1', 'Acceleration from States/1');
connect('Force Limit/1', 'Acceleration from Force/1');
connect('Acceleration from States/1', 'Body Acceleration/1');
connect('Acceleration from Force/1', 'Body Acceleration/2');

% Keep the Scope and the logged channels in the same order.
connect('Suspension Travel/1', 'Scope/1');
connect('Body Acceleration/1', 'Scope/2');
connect('Force Limit/1', 'Scope/3');
connect('Suspension Travel/1', 'Log Channels/1');
connect('Body Acceleration/1', 'Log Channels/2');
connect('Force Limit/1', 'Log Channels/3');
connect('Log Channels/1', 'To Workspace/1');

save_system(mdl, modelFile);
fprintf('Created %s\n', modelFile);
end
