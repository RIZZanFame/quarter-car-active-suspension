function modelFile = build_simulink_model()
%BUILD_SIMULINK_MODEL Generate the filtered-PID quarter-car Simulink model.
%
%   Builds models/quarter_car.slx on the official Rajamani quarter-car plant
%   from build_plant(p) (road velocity disturbance, four physical relative/
%   velocity states) with a four-mode filtered-PID controller subsystem:
%       ctrlMode 0  passive suspension baseline
%       ctrlMode 1  filtered PID without actuator saturation
%       ctrlMode 2  filtered PID with +/-p.force_max saturation and back-calculation AW
%       ctrlMode 3  filtered PID with +/-p.force_max saturation and AW disabled
%
%   All signal routing uses explicit horizontal and vertical integer lanes to
%   guarantee zero diagonal segments without relying on optional auto-routing
%   libraries.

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
if isfile(modelFile)
    delete(modelFile);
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
    'Description', ['Two-degree-of-freedom quarter-car (Rajamani state-space ', ...
    'representation) with suspension-travel filtered PID, actuator saturation ', ...
    'and back-calculation anti-windup. Plant and controller data initialize ', ...
    'from params.m via quarter_car_pid_init.m. Base-workspace ctrlMode selects ', ...
    '0 = passive, 1 = PID unlimited, 2 = PID limited + anti-windup (default), ', ...
    '3 = PID limited without anti-windup.']);

% Keep the upper lane clear for measured travel returning to the controller.
pid = [modelName, '/Filtered PID'];
plant = [modelName, '/Quarter-Car Plant'];
add_subsystem(pid, [155 120 340 195]);
add_subsystem(plant, [435 125 635 265]);
build_pid_subsystem(pid);
build_plant_subsystem(plant);
set_param(pid, 'BackgroundColor', '[0.82 0.90 0.98]');
set_param(plant, 'BackgroundColor', '[0.84 0.93 0.86]');

add_block('simulink/Sources/From Workspace', [modelName, '/Road Velocity'], ...
    'VariableName', 'roadVelInput', 'Interpolate', 'on', ...
    'Position', [155 218 340 246]);
add_block('simulink/Sources/From Workspace', [modelName, '/Road Profile'], ...
    'VariableName', 'roadInput', 'Interpolate', 'on', ...
    'Position', [155 320 340 348]);
add_logger(modelName, 'Road Log', 'sim_road', [435 319 560 349]);
add_logger(modelName, 'Road Velocity Log', 'sim_road_velocity', [435 382 595 412]);

connect(modelName, 'Filtered PID', 1, 'Quarter-Car Plant', 1, 405);
connect(modelName, 'Road Velocity', 1, 'Quarter-Car Plant', 2, 415);
tap(modelName, 'Road Velocity', 1, 365, 'Road Velocity Log', 1);
connect(modelName, 'Road Profile', 1, 'Road Log', 1);
add_output_scope(modelName);
connectBack(modelName, 'Quarter-Car Plant', 1, 'Filtered PID', 1, 65);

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
add_block('simulink/Sinks/Scope', scope, 'NumInputPorts', '4', ...
    'Position', [975 125 1060 315]);
config = get_param(scope, 'ScopeConfiguration');
config.LayoutDimensions = [4 1];
config.AxesScaling = 'Auto';
config.DataLoggingLimitDataPoints = false;
titles = {'Suspension travel (m)', 'Body acceleration (m/s²)', ...
    'Dynamic tyre load (N)', 'Applied actuator force (N)'};
variables = {'sim_travel', 'sim_acceleration', 'sim_tyre_load'};
ports = get_param([modelName, '/Quarter-Car Plant'], 'PortHandles');
for k = 1:3
    config.ActiveDisplay = k;
    config.Title = titles{k};
    connect(modelName, 'Quarter-Car Plant', k, scopeName, k, 700 + 10 * k);
    position = get_param(ports.Outport(k), 'Position');
    y = position(2);
    add_logger(modelName, variables{k}, variables{k}, [775 y-34 925 y-10]);
    set_param([modelName, '/', variables{k}], 'ShowName', 'off');
    tap(modelName, 'Quarter-Car Plant', k, 660 + 10 * k, variables{k}, 1);
end
config.ActiveDisplay = 4;
config.Title = titles{4};
pidPorts = get_param([modelName, '/Filtered PID'], 'PortHandles');
scopePorts = get_param(scope, 'PortHandles');
forceOrigin = get_param(pidPorts.Outport(1), 'Position');
forceFinish = get_param(scopePorts.Inport(4), 'Position');
add_line(modelName, [385, forceOrigin(2); 385, forceFinish(2); forceFinish]);
config.ActiveDisplay = 1;
end

function build_plant_subsystem(subsystem)
%   Rajamani state-space plant (build_plant.m):
%       x = [zs - zu; zs_dot; zu - zr; zu_dot]
%       travel      = C_travel * x = x1        (no direct feedthrough -> no algebraic loop)
%       body accel  = Ca * x + Da * u          (explicit actuator feedthrough)
%       tyre load   = C_tyre * x = kt * x3     (pure state output in Rajamani form)
add_block('simulink/Sources/In1', [subsystem, '/Actuator Force'], ...
    'Port', '1', 'Position', [30, 45, 60, 65]);
add_block('simulink/Sources/In1', [subsystem, '/Road Velocity'], ...
    'Port', '2', 'Position', [30, 190, 60, 210]);
add_block('simulink/Signal Routing/Mux', [subsystem, '/Plant Input Mux'], ...
    'Inputs', '2', 'ShowName', 'off', 'Position', [125, 130, 130, 225]);
add_block('simulink/Continuous/State-Space', [subsystem, '/State Dynamics'], ...
    'A', 'slPlant.A', 'B', '[slPlant.B, slPlant.L]', ...
    'C', 'eye(4)', 'D', 'zeros(4, 2)', 'InitialCondition', 'slPlant.x0', ...
    'Position', [185, 135, 325, 220]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Suspension Travel'], ...
    'Gain', 'slPlant.C_travel', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [410, 110, 530, 145]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Acceleration State'], ...
    'Gain', 'slPlant.Ca', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [410, 195, 530, 230]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Acceleration Force'], ...
    'Gain', 'slPlant.Da', 'Position', [410, 38, 530, 72]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Body Acceleration'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [605, 175, 635, 225]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Dynamic Tyre Load'], ...
    'Gain', 'slPlant.C_tyre', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [410, 275, 530, 310]);
add_logger(subsystem, 'State Vector Log', 'sim_states', [410, 350, 555, 380]);
add_block('simulink/Sinks/Out1', [subsystem, '/Travel'], ...
    'Port', '1', 'Position', [720, 118, 750, 138]);
add_block('simulink/Sinks/Out1', [subsystem, '/Acceleration'], ...
    'Port', '2', 'Position', [720, 190, 750, 210]);
add_block('simulink/Sinks/Out1', [subsystem, '/Tyre Load'], ...
    'Port', '3', 'Position', [720, 283, 750, 303]);

connect(subsystem, 'Actuator Force', 1, 'Acceleration Force', 1);
tap(subsystem, 'Actuator Force', 1, 90, 'Plant Input Mux', 1);
connect(subsystem, 'Road Velocity', 1, 'Plant Input Mux', 2, 80);
connect(subsystem, 'Plant Input Mux', 1, 'State Dynamics', 1);
connect(subsystem, 'State Dynamics', 1, 'Acceleration State', 1, 375);
tap(subsystem, 'State Dynamics', 1, 350, 'Suspension Travel', 1);
tap(subsystem, 'State Dynamics', 1, 360, 'Dynamic Tyre Load', 1);
tap(subsystem, 'State Dynamics', 1, 340, 'State Vector Log', 1);
connect(subsystem, 'Acceleration Force', 1, 'Body Acceleration', 1, 570);
connect(subsystem, 'Acceleration State', 1, 'Body Acceleration', 2, 560);
connect(subsystem, 'Suspension Travel', 1, 'Travel', 1);
connect(subsystem, 'Body Acceleration', 1, 'Acceleration', 1);
connect(subsystem, 'Dynamic Tyre Load', 1, 'Tyre Load', 1);
end

function build_pid_subsystem(subsystem)
%   Reproduces all four operating modes selected by ctrlMode:
%       0  passive          Travel Error gated to zero -> u_r = u = 0
%       1  PID unlimited    Force Limit Bypass active, anti-windup gated off
%       2  PID limited + AW Actuator Limit active, Back Calculation active
%       3  PID limited      Actuator Limit active, Back Calculation gated off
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
    'Inputs', '-++-', 'IconShape', 'rectangular', 'Position', [725, 320, 760, 400]);
% The excess that P + D would cause alone must not charge the integrator.
add_block('simulink/Math Operations/Sum', [subsystem, '/PD Request'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [515, 435, 545, 485]);
add_block('simulink/Discontinuities/Saturation', [subsystem, '/PD Limit'], ...
    'UpperLimit', 'p.force_max', 'LowerLimit', '-p.force_max', ...
    'Position', [640, 445, 715, 485]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Back Calculation'], ...
    'Gain', 'double(ctrlMode == 2) / slTaw', ...
    'Position', [515, 340, 635, 380]);
add_block('simulink/Signal Routing/Switch', [subsystem, '/Applied Force Select'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0.5', ...
    'Position', [975, 105, 1015, 185]);
add_block('simulink/Sources/Constant', [subsystem, '/Force Limit Bypass'], ...
    'Value', 'double(ctrlMode == 1)', 'Orientation', 'left', ...
    'Position', [1020, 250, 1100, 280]);
set_param([subsystem, '/Saturation Mismatch'], 'Orientation', 'left');
set_param([subsystem, '/Back Calculation'], 'Orientation', 'left');
add_block('simulink/Sinks/Out1', [subsystem, '/Applied Force (N)'], ...
    'Position', [1060 135 1090 155]);
add_logger(subsystem, 'Requested Force Log', 'sim_force_requested', [880 45 1030 75]);
add_logger(subsystem, 'Applied Force Log', 'sim_force_applied', [1060 210 1210 240]);
add_logger(subsystem, 'Integral Force Log', 'sim_integral_force', [730 265 885 295]);

connect(subsystem, 'Measured Travel', 1, 'Travel Error', 1);
connect(subsystem, 'Travel Error', 1, 'Filtered Derivative', 1);
tap(subsystem, 'Travel Error', 1, 245, 'Proportional', 1);
tap(subsystem, 'Travel Error', 1, 245, 'Integral Gain', 1);
connect(subsystem, 'Proportional', 1, 'Force Request', 1);
connect(subsystem, 'Filtered Derivative', 1, 'Force Request', 2);
connect(subsystem, 'Integral Force', 1, 'Force Request', 3, 678);
tap(subsystem, 'Integral Force', 1, 655, 'Integral Force Log', 1);
connect(subsystem, 'Integral Gain', 1, 'Integral Input', 1);
connect(subsystem, 'Integral Input', 1, 'Integral Force', 1);
connect(subsystem, 'Force Request', 1, 'Actuator Limit', 1);
connect(subsystem, 'Force Request', 1, 'Applied Force Select', 1, 830);
connect(subsystem, 'Actuator Limit', 1, 'Applied Force Select', 3, 952);
connect(subsystem, 'Force Limit Bypass', 1, 'Applied Force Select', 2, 968);
connect(subsystem, 'Applied Force Select', 1, 'Applied Force (N)', 1);
tap(subsystem, 'Force Request', 1, 790, 'Requested Force Log', 1);
tap(subsystem, 'Force Request', 1, 810, 'Saturation Mismatch', 1);
tap(subsystem, 'Actuator Limit', 1, 940, 'Saturation Mismatch', 2);
tap(subsystem, 'Applied Force Select', 1, 1035, 'Applied Force Log', 1);
tap(subsystem, 'Proportional', 1, 445, 'PD Request', 1);
tap(subsystem, 'Filtered Derivative', 1, 435, 'PD Request', 2);
connect(subsystem, 'PD Request', 1, 'PD Limit', 1);
connect(subsystem, 'PD Limit', 1, 'Saturation Mismatch', 4, 790);
% Carry the unclipped P + D force below its limiter to the mismatch sum.
pdPorts = get_param([subsystem, '/PD Request'], 'PortHandles');
sumPorts = get_param([subsystem, '/Saturation Mismatch'], 'PortHandles');
origin = get_param(pdPorts.Outport(1), 'Position');
finish = get_param(sumPorts.Inport(3), 'Position');
add_line(subsystem, [590, origin(2); 590, 525; 820, 525; 820, finish(2); finish]);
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
rightLane = max(start(1), finish(1)) + 30;
leftLane = finish(1) - 30;
add_line(system, [rightLane, start(2); rightLane, laneY; ...
    leftLane, laneY; leftLane, finish(2); finish]);
end

function add_logger(modelName, blockName, variableName, position)
add_block('simulink/Sinks/To Workspace', [modelName, '/', blockName], ...
    'VariableName', variableName, 'SaveFormat', 'Timeseries', ...
    'Position', position);
end
