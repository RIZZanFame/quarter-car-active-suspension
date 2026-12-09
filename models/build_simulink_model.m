function modelFile = build_simulink_model()
%BUILD_SIMULINK_MODEL Generate the filtered-PID quarter-car Simulink model.

modelDirectory = fileparts(mfilename('fullpath'));
sourceRoot = fullfile(fileparts(modelDirectory), 'matlab');
addpath(modelDirectory, sourceRoot, fullfile(sourceRoot, 'plant'), ...
    fullfile(sourceRoot, 'controllers'), fullfile(sourceRoot, 'roads'));
load_system('simulink');

modelName = 'quarter_car';
modelFile = fullfile(modelDirectory, [modelName, '.slx']);
if bdIsLoaded(modelName)
    assert(strcmp(get_param(modelName, 'Dirty'), 'off'), ...
        'Save or close the edited quarter_car model before rebuilding.');
    close_system(modelName, 0);
end
new_system(modelName, 'Model');

[p, ~, ~] = quarter_car_pid_init();
initCallback = [ ...
    'modelDir = fileparts(get_param(bdroot, ''FileName'')); ' ...
    'addpath(modelDir); quarter_car_pid_init;'];
set_param(modelName, 'InitFcn', initCallback, ...
    'StopTime', 'simStopTime', ...
    'SolverType', 'Variable-step', 'Solver', 'ode15s', ...
    'MaxStep', num2str(p.sim.dt), 'RelTol', '1e-7', 'AbsTol', '1e-9', ...
    'Description', ['Two-degree-of-freedom quarter-car with suspension-travel ', ...
    'filtered PID, actuator saturation and back-calculation anti-windup. ', ...
    'Plant and controller data are initialized from params.m. The base ', ...
    'workspace variable ctrlMode selects which PID_Group case the diagram ', ...
    'reproduces: 0 = passive, 1 = PID without the force limit, 2 = PID with ', ...
    'the force limit and anti-windup (default).']);

% Keep the upper lane clear for measured travel returning to the controller.
pid = [modelName, '/Filtered PID'];
plant = [modelName, '/Quarter-Car Plant'];
add_subsystem(pid, [155 125 340 200]);
add_subsystem(plant, [435 130 635 265]);
build_pid_subsystem(pid);
build_plant_subsystem(plant);
set_param(pid, 'BackgroundColor', '[0.82 0.90 0.98]');
set_param(plant, 'BackgroundColor', '[0.84 0.93 0.86]');
add_block('simulink/Sources/From Workspace', [modelName, '/Road Profile'], ...
    'VariableName', 'roadInput', 'Interpolate', 'on', ...
    'Position', [155 220 340 245]);
add_logger(modelName, 'Road Log', 'sim_road', [435 310 560 340]);

connect(modelName, 'Filtered PID', 1, 'Quarter-Car Plant', 1);
connect(modelName, 'Road Profile', 1, 'Quarter-Car Plant', 2, 385);
tap(modelName, 'Road Profile', 1, 365, 'Road Log', 1);
add_output_scope(modelName);
connectBack(modelName, 'Quarter-Car Plant', 1, 'Filtered PID', 1, 70);
for subsystem = {pid, plant}
    set_param(subsystem{1}, 'ContentPreviewEnabled', 'off');
end
set_param(modelName, 'ZoomFactor', 'FitSystem');
save_system(modelName, modelFile);
close_system(modelName, 0);
fprintf('Simulink model generated: %s\n', modelFile);
end

function add_subsystem(path, position)
add_block('simulink/Ports & Subsystems/Subsystem', path, 'Position', position);
delete_line(path, 'In1/1', 'Out1/1');
delete_block([path, '/In1']);
delete_block([path, '/Out1']);
end

function add_output_scope(modelName)
scopeName = 'Suspension Response Scope';
scope = [modelName, '/', scopeName];
add_block('simulink/Sinks/Scope', scope, 'NumInputPorts', '3', ...
    'Position', [965 130 1045 265]);
config = get_param(scope, 'ScopeConfiguration');
config.LayoutDimensions = [3 1];
config.AxesScaling = 'Auto';
config.DataLoggingLimitDataPoints = false;
titles = {'Suspension travel (m)', 'Body acceleration (m/s²)', 'Dynamic tyre load (N)'};
variables = {'sim_travel', 'sim_acceleration', 'sim_tyre_load'};
ports = get_param([modelName, '/Quarter-Car Plant'], 'PortHandles');
for k = 1:3
    config.ActiveDisplay = k;
    config.Title = titles{k};
    connect(modelName, 'Quarter-Car Plant', k, scopeName, k);
    position = get_param(ports.Outport(k), 'Position');
    y = position(2);
    add_logger(modelName, variables{k}, variables{k}, [770 y-36 920 y-12]);
    set_param([modelName, '/', variables{k}], 'ShowName', 'off');
    tap(modelName, 'Quarter-Car Plant', k, 740, variables{k}, 1);
end
config.ActiveDisplay = 1;
end

function build_plant_subsystem(subsystem)
add_block('simulink/Sources/In1', [subsystem, '/Actuator Force'], ...
    'Port', '1', 'Position', [30, 45, 60, 65]);
add_block('simulink/Sources/In1', [subsystem, '/Road Displacement'], ...
    'Port', '2', 'Position', [30, 365, 60, 385]);
add_block('simulink/Signal Routing/Mux', [subsystem, '/Plant Input Mux'], ...
    'Inputs', '2', 'ShowName', 'off', 'Position', [115, 130, 120, 225]);
add_block('simulink/Continuous/State-Space', [subsystem, '/State Dynamics'], ...
    'A', 'slPlant.A', 'B', '[slPlant.B, slPlant.E]', ...
    'C', 'eye(4)', 'D', 'zeros(4, 2)', 'InitialCondition', 'zeros(4, 1)', ...
    'Position', [175, 135, 315, 220]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Suspension Travel'], ...
    'Gain', 'slPlant.C(1, :)', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [390, 110, 500, 145]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Acceleration State'], ...
    'Gain', 'slPlant.A(2, :)', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [390, 195, 500, 230]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Acceleration Force'], ...
    'Gain', 'slPlant.B(2)', 'Position', [390, 40, 500, 70]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Body Acceleration'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [595, 185, 625, 235]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Tyre State'], ...
    'Gain', 'slPlant.C(3, :)', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [390, 265, 500, 300]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Tyre Road Feedthrough'], ...
    'Gain', 'slPlant.D(3, 2)', 'Position', [390, 360, 500, 390]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Dynamic Tyre Load'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [595, 260, 625, 310]);
add_block('simulink/Sinks/Out1', [subsystem, '/Travel'], ...
    'Port', '1', 'Position', [720, 118, 750, 138]);
add_block('simulink/Sinks/Out1', [subsystem, '/Acceleration'], ...
    'Port', '2', 'Position', [720, 200, 750, 220]);
add_block('simulink/Sinks/Out1', [subsystem, '/Tyre Load'], ...
    'Port', '3', 'Position', [720, 275, 750, 295]);

connect(subsystem, 'Actuator Force', 1, 'Acceleration Force', 1);
tap(subsystem, 'Actuator Force', 1, 85, 'Plant Input Mux', 1);
connect(subsystem, 'Road Displacement', 1, 'Tyre Road Feedthrough', 1);
tap(subsystem, 'Road Displacement', 1, 85, 'Plant Input Mux', 2);
connect(subsystem, 'Plant Input Mux', 1, 'State Dynamics', 1);
connect(subsystem, 'State Dynamics', 1, 'Acceleration State', 1, 355);
tap(subsystem, 'State Dynamics', 1, 340, 'Suspension Travel', 1);
tap(subsystem, 'State Dynamics', 1, 350, 'Tyre State', 1);
connect(subsystem, 'Acceleration State', 1, 'Body Acceleration', 2);
connect(subsystem, 'Acceleration Force', 1, 'Body Acceleration', 1);
connect(subsystem, 'Tyre State', 1, 'Dynamic Tyre Load', 1);
connect(subsystem, 'Tyre Road Feedthrough', 1, 'Dynamic Tyre Load', 2);
connect(subsystem, 'Suspension Travel', 1, 'Travel', 1);
connect(subsystem, 'Body Acceleration', 1, 'Acceleration', 1);
connect(subsystem, 'Dynamic Tyre Load', 1, 'Tyre Load', 1);
end

function build_pid_subsystem(subsystem)
%   The diagram reproduces all three cases that PID_Group.m plots, selected
%   by the base-workspace variable ctrlMode (see quarter_car_pid_init.m):
%       0  passive        - Travel Error is gated to zero, so the requested
%                           and applied forces are identically zero.
%       1  PID unlimited  - force limit bypassed, anti-windup gated off;
%                           matches ctrl.simulate_linear.
%       2  PID limited    - force limit and back-calculation anti-windup;
%                           matches ctrl.simulate_limited(..., true, ...).
add_block('simulink/Sources/In1', [subsystem, '/Measured Travel'], ...
    'Port', '1', 'Position', [45, 135, 75, 155]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Travel Error'], ...
    'Gain', '-double(ctrlMode ~= 0)', 'Position', [135, 130, 190, 160]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Proportional'], ...
    'Gain', 'ctrl.Kp', 'Position', [315, 50, 425, 90]);
add_block('simulink/Continuous/Transfer Fcn', [subsystem, '/Filtered Derivative'], ...
    'Numerator', '[ctrl.Kd, 0]', 'Denominator', '[ctrl.Tf, 1]', ...
    'Position', [315, 120, 425, 170]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Integral Gain'], ...
    'Gain', 'ctrl.Ki', 'Position', [315, 215, 425, 255]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Force Request'], ...
    'Inputs', '+++', 'IconShape', 'rectangular', 'Position', [730, 95, 760, 195]);
add_block('simulink/Discontinuities/Saturation', [subsystem, '/Actuator Limit'], ...
    'UpperLimit', 'p.force_max', 'LowerLimit', '-p.force_max', ...
    'Position', [855, 125, 930, 165]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Integral Input'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [485, 210, 515, 270]);
add_block('simulink/Continuous/Integrator', [subsystem, '/Integral Force'], ...
    'InitialCondition', '0', 'Position', [575, 220, 625, 260]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Saturation Mismatch'], ...
    'Inputs', '-+', 'IconShape', 'rectangular', 'Position', [725, 330, 760, 390]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Back Calculation'], ...
    'Gain', 'double(ctrlMode == 2) / ctrl.antiwindup.tracking_time', ...
    'Position', [515, 340, 635, 380]);
add_block('simulink/Signal Routing/Switch', [subsystem, '/Applied Force Select'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', ...
    'Position', [975, 105, 1015, 185]);
add_block('simulink/Sources/Constant', [subsystem, '/Force Limit Bypass'], ...
    'Value', 'double(ctrlMode ~= 2)', 'Orientation', 'left', ...
    'Position', [1020, 250, 1100, 280]);
set_param([subsystem, '/Saturation Mismatch'], 'Orientation', 'left');
set_param([subsystem, '/Back Calculation'], 'Orientation', 'left');
add_block('simulink/Sinks/Out1', [subsystem, '/Applied Force (N)'], ...
    'Position', [1060 135 1090 155]);
add_logger(subsystem, 'Requested Force Log', 'sim_force_requested', [880 45 1030 75]);
add_logger(subsystem, 'Applied Force Log', 'sim_force_applied', [1060 210 1210 240]);

connect(subsystem, 'Measured Travel', 1, 'Travel Error', 1);
connect(subsystem, 'Travel Error', 1, 'Filtered Derivative', 1);
tap(subsystem, 'Travel Error', 1, 245, 'Proportional', 1);
tap(subsystem, 'Travel Error', 1, 245, 'Integral Gain', 1);
connect(subsystem, 'Proportional', 1, 'Force Request', 1);
connect(subsystem, 'Filtered Derivative', 1, 'Force Request', 2);
connect(subsystem, 'Integral Force', 1, 'Force Request', 3);
connect(subsystem, 'Integral Gain', 1, 'Integral Input', 1);
connect(subsystem, 'Integral Input', 1, 'Integral Force', 1);
connect(subsystem, 'Force Request', 1, 'Actuator Limit', 1);
% Unlimited mode takes the request straight to the plant; the limited mode
% takes the saturated value. Mode 0 falls out of the gated Travel Error.
connect(subsystem, 'Force Request', 1, 'Applied Force Select', 1, 830);
connect(subsystem, 'Actuator Limit', 1, 'Applied Force Select', 3, 952);
connect(subsystem, 'Force Limit Bypass', 1, 'Applied Force Select', 2, 968);
connect(subsystem, 'Applied Force Select', 1, 'Applied Force (N)', 1);
tap(subsystem, 'Force Request', 1, 790, 'Requested Force Log', 1);
tap(subsystem, 'Force Request', 1, 810, 'Saturation Mismatch', 1);
tap(subsystem, 'Actuator Limit', 1, 940, 'Saturation Mismatch', 2);
tap(subsystem, 'Applied Force Select', 1, 1035, 'Applied Force Log', 1);
connect(subsystem, 'Saturation Mismatch', 1, 'Back Calculation', 1);
connect(subsystem, 'Back Calculation', 1, 'Integral Input', 2, 455);
end

function connect(system, source, sourcePort, destination, destinationPort, laneX)
sourcePorts = get_param([system, '/', source], 'PortHandles');
destinationPorts = get_param([system, '/', destination], 'PortHandles');
start = get_param(sourcePorts.Outport(sourcePort), 'Position');
finish = get_param(destinationPorts.Inport(destinationPort), 'Position');
if nargin < 6 || isempty(laneX)
    if start(2) == finish(2)
        add_line(system, [start; finish]);
        return;
    end
    laneX = round((start(1) + finish(1)) / 2);
end
points = [start; laneX, start(2); laneX, finish(2); finish];
assert(size(points, 1) >= 2 && all(isfinite(points), 'all'), ...
    'Invalid route %s/%d to %s/%d: %s', source, sourcePort, ...
    destination, destinationPort, mat2str(points));
add_line(system, points);
end

function tap(system, source, sourcePort, x, destination, destinationPort)
% Begin on the existing horizontal trunk so the junction is at the turn.
src = get_param([system, '/', source], 'PortHandles');
dst = get_param([system, '/', destination], 'PortHandles');
origin = get_param(src.Outport(sourcePort), 'Position');
finish = get_param(dst.Inport(destinationPort), 'Position');
add_line(system, [x origin(2); x finish(2); finish]);
end

function connectBack(system, source, sourcePort, destination, destinationPort, laneY)
sourcePorts = get_param([system, '/', source], 'PortHandles');
destinationPorts = get_param([system, '/', destination], 'PortHandles');
start = get_param(sourcePorts.Outport(sourcePort), 'Position');
finish = get_param(destinationPorts.Inport(destinationPort), 'Position');
rightLane = max(start(1), finish(1)) + 40;
leftLane = finish(1) - 30;
add_line(system, [rightLane, start(2); rightLane, laneY; ...
    leftLane, laneY; leftLane, finish(2); finish]);
end

function add_logger(modelName, blockName, variableName, position)
add_block('simulink/Sinks/To Workspace', [modelName, '/', blockName], ...
    'VariableName', variableName, 'SaveFormat', 'Timeseries', ...
    'Position', position);
end
