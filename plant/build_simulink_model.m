function modelFile = build_simulink_model()
%BUILD_SIMULINK_MODEL Generate the filtered-PID quarter-car Simulink model.

modelDirectory = fileparts(mfilename('fullpath'));
projectRoot = fileparts(modelDirectory);
addpath(projectRoot, modelDirectory, fullfile(projectRoot, 'controllers'), ...
    fullfile(projectRoot, 'roads'));
load_system('simulink');

modelName = 'quarter_car';
modelFile = fullfile(modelDirectory, [modelName, '.slx']);
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
if isfile(modelFile)
    delete(modelFile);
end
new_system(modelName, 'Model');

[p, ~, ~] = quarter_car_pid_init();
slPlant = quarter_car_displacement(p);
assignin('base', 'slPlant', slPlant);
initCallback = [ ...
    'modelDir = fileparts(get_param(bdroot, ''FileName'')); ' ...
    'addpath(modelDir, fullfile(modelDir, ''..''), ' ...
    'fullfile(modelDir, ''..'', ''controllers''), ' ...
    'fullfile(modelDir, ''..'', ''roads'')); quarter_car_pid_init;'];
set_param(modelName, 'InitFcn', initCallback, ...
    'StopTime', 'simStopTime', ...
    'SolverType', 'Variable-step', 'Solver', 'ode15s', ...
    'MaxStep', num2str(p.sim.dt), 'RelTol', '1e-7', 'AbsTol', '1e-9', ...
    'Description', ['Two-degree-of-freedom quarter-car with suspension-travel ', ...
    'filtered PID, actuator saturation and back-calculation anti-windup. ', ...
    'Plant and controller data are initialized from params.m.']);

add_block('simulink/Sources/From Workspace', [modelName, '/Road Profile'], ...
    'VariableName', 'roadInput', 'Interpolate', 'on', ...
    'Position', [45, 75, 155, 110]);
add_subsystem([modelName, '/Filtered PID'], [720, 215, 870, 330]);
add_subsystem([modelName, '/Quarter-Car Plant'], [400, 215, 570, 330]);
build_pid_subsystem([modelName, '/Filtered PID']);
build_plant_subsystem([modelName, '/Quarter-Car Plant']);

add_block('simulink/Signal Routing/Mux', [modelName, '/Plant Output Mux'], ...
    'Inputs', '3', 'Position', [650, 425, 655, 485]);
add_block('simulink/Sinks/Scope', [modelName, '/Plant Output Scope'], ...
    'Position', [710, 440, 750, 470]);

add_logger(modelName, 'Travel Log', 'sim_travel', [645, 60, 735, 90]);
add_logger(modelName, 'Acceleration Log', 'sim_acceleration', [645, 100, 735, 130]);
add_logger(modelName, 'Tyre Load Log', 'sim_tyre_load', [645, 140, 735, 170]);
add_logger(modelName, 'Requested Force Log', 'sim_force_requested', [925, 100, 1015, 130]);
add_logger(modelName, 'Applied Force Log', 'sim_force_applied', [925, 140, 1015, 170]);
add_logger(modelName, 'Road Log', 'sim_road', [200, 75, 290, 110]);

connect(modelName, 'Road Profile', 1, 'Quarter-Car Plant', 2);
connect(modelName, 'Road Profile', 1, 'Road Log', 1);
connectBack(modelName, 'Filtered PID', 2, 'Quarter-Car Plant', 1, 550);
connect(modelName, 'Quarter-Car Plant', 1, 'Filtered PID', 1);
connect(modelName, 'Quarter-Car Plant', 1, 'Travel Log', 1);
connect(modelName, 'Quarter-Car Plant', 2, 'Acceleration Log', 1);
connect(modelName, 'Quarter-Car Plant', 3, 'Tyre Load Log', 1);
connect(modelName, 'Quarter-Car Plant', 1, 'Plant Output Mux', 1);
connect(modelName, 'Quarter-Car Plant', 2, 'Plant Output Mux', 2);
connect(modelName, 'Quarter-Car Plant', 3, 'Plant Output Mux', 3);
connect(modelName, 'Plant Output Mux', 1, 'Plant Output Scope', 1);
connect(modelName, 'Filtered PID', 1, 'Requested Force Log', 1);
connect(modelName, 'Filtered PID', 2, 'Applied Force Log', 1);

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

function build_plant_subsystem(subsystem)
add_block('simulink/Sources/In1', [subsystem, '/Actuator Force'], ...
    'Port', '1', 'Position', [30, 85, 60, 105]);
add_block('simulink/Sources/In1', [subsystem, '/Road Displacement'], ...
    'Port', '2', 'Position', [30, 265, 60, 285]);
add_block('simulink/Signal Routing/Mux', [subsystem, '/Plant Input Mux'], ...
    'Inputs', '2', 'Position', [115, 130, 120, 225]);
add_block('simulink/Continuous/State-Space', [subsystem, '/State Dynamics'], ...
    'A', 'slPlant.A', 'B', '[slPlant.B, slPlant.E]', ...
    'C', 'eye(4)', 'D', 'zeros(4, 2)', 'InitialCondition', 'zeros(4, 1)', ...
    'Position', [175, 135, 315, 220]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Suspension Travel'], ...
    'Gain', 'slPlant.C(1, :)', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [390, 65, 500, 100]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Acceleration State'], ...
    'Gain', 'slPlant.A(2, :)', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [390, 145, 500, 180]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Acceleration Force'], ...
    'Gain', 'slPlant.B(2)', 'Position', [390, 195, 500, 225]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Body Acceleration'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [555, 145, 580, 185]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Tyre State'], ...
    'Gain', 'slPlant.C(3, :)', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [390, 265, 500, 300]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Tyre Road Feedthrough'], ...
    'Gain', 'slPlant.D(3, 2)', 'Position', [390, 315, 500, 345]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Dynamic Tyre Load'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [555, 265, 580, 305]);
add_block('simulink/Sinks/Out1', [subsystem, '/Travel'], ...
    'Port', '1', 'Position', [680, 70, 710, 90]);
add_block('simulink/Sinks/Out1', [subsystem, '/Acceleration'], ...
    'Port', '2', 'Position', [680, 150, 710, 170]);
add_block('simulink/Sinks/Out1', [subsystem, '/Tyre Load'], ...
    'Port', '3', 'Position', [680, 270, 710, 290]);

connect(subsystem, 'Actuator Force', 1, 'Plant Input Mux', 1);
connect(subsystem, 'Road Displacement', 1, 'Plant Input Mux', 2);
connect(subsystem, 'Plant Input Mux', 1, 'State Dynamics', 1);
connect(subsystem, 'State Dynamics', 1, 'Suspension Travel', 1);
connect(subsystem, 'State Dynamics', 1, 'Acceleration State', 1);
connect(subsystem, 'State Dynamics', 1, 'Tyre State', 1);
connect(subsystem, 'Actuator Force', 1, 'Acceleration Force', 1, 350);
connect(subsystem, 'Road Displacement', 1, 'Tyre Road Feedthrough', 1);
connect(subsystem, 'Acceleration State', 1, 'Body Acceleration', 1);
connect(subsystem, 'Acceleration Force', 1, 'Body Acceleration', 2);
connect(subsystem, 'Tyre State', 1, 'Dynamic Tyre Load', 1);
connect(subsystem, 'Tyre Road Feedthrough', 1, 'Dynamic Tyre Load', 2);
connect(subsystem, 'Suspension Travel', 1, 'Travel', 1);
connect(subsystem, 'Body Acceleration', 1, 'Acceleration', 1);
connect(subsystem, 'Dynamic Tyre Load', 1, 'Tyre Load', 1);
end

function build_pid_subsystem(subsystem)
add_block('simulink/Sources/In1', [subsystem, '/Measured Travel'], ...
    'Port', '1', 'Position', [25, 115, 55, 135]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Travel Error'], ...
    'Gain', '-1', 'Position', [90, 110, 145, 140]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Proportional'], ...
    'Gain', 'ctrl.Kp', 'Position', [205, 35, 285, 65]);
add_block('simulink/Continuous/Transfer Fcn', [subsystem, '/Filtered Derivative'], ...
    'Numerator', '[ctrl.Kd, 0]', 'Denominator', '[ctrl.Tf, 1]', ...
    'Position', [200, 100, 290, 140]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Integral Gain'], ...
    'Gain', 'ctrl.Ki', 'Position', [205, 210, 285, 240]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Force Request'], ...
    'Inputs', '+++', 'IconShape', 'rectangular', 'Position', [390, 85, 415, 145]);
add_block('simulink/Discontinuities/Saturation', [subsystem, '/Actuator Limit'], ...
    'UpperLimit', 'p.force_max', 'LowerLimit', '-p.force_max', ...
    'Position', [485, 100, 555, 140]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Integral Input'], ...
    'Inputs', '++', 'IconShape', 'rectangular', 'Position', [390, 205, 415, 245]);
add_block('simulink/Continuous/Integrator', [subsystem, '/Integral Force'], ...
    'InitialCondition', '0', 'Position', [465, 205, 495, 245]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Saturation Mismatch'], ...
    'Inputs', '+-', 'IconShape', 'rectangular', 'Position', [390, 310, 415, 350]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Back Calculation'], ...
    'Gain', '1 / ctrl.antiwindup.tracking_time', ...
    'Position', [275, 310, 340, 350]);
add_block('simulink/Sinks/Out1', [subsystem, '/Requested Force'], ...
    'Port', '1', 'Position', [640, 65, 670, 85]);
add_block('simulink/Sinks/Out1', [subsystem, '/Applied Force'], ...
    'Port', '2', 'Position', [640, 125, 670, 145]);

connect(subsystem, 'Measured Travel', 1, 'Travel Error', 1);
connect(subsystem, 'Travel Error', 1, 'Proportional', 1);
connect(subsystem, 'Travel Error', 1, 'Filtered Derivative', 1);
connect(subsystem, 'Travel Error', 1, 'Integral Gain', 1);
connect(subsystem, 'Proportional', 1, 'Force Request', 1);
connect(subsystem, 'Filtered Derivative', 1, 'Force Request', 2);
connectBack(subsystem, 'Integral Force', 1, 'Force Request', 3, 165);
connect(subsystem, 'Integral Gain', 1, 'Integral Input', 1);
connect(subsystem, 'Integral Input', 1, 'Integral Force', 1);
connect(subsystem, 'Force Request', 1, 'Actuator Limit', 1);
connectBack(subsystem, 'Force Request', 1, 'Saturation Mismatch', 2, 335);
connectBack(subsystem, 'Actuator Limit', 1, 'Saturation Mismatch', 1, 320);
connectBack(subsystem, 'Saturation Mismatch', 1, 'Back Calculation', 1, 390);
connect(subsystem, 'Back Calculation', 1, 'Integral Input', 2);
connect(subsystem, 'Force Request', 1, 'Requested Force', 1, 450);
connect(subsystem, 'Actuator Limit', 1, 'Applied Force', 1);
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

function connectBack(system, source, sourcePort, destination, destinationPort, laneY)
sourcePorts = get_param([system, '/', source], 'PortHandles');
destinationPorts = get_param([system, '/', destination], 'PortHandles');
start = get_param(sourcePorts.Outport(sourcePort), 'Position');
finish = get_param(destinationPorts.Inport(destinationPort), 'Position');
rightLane = max(start(1), finish(1)) + 40;
leftLane = finish(1) - 30;
add_line(system, [start; rightLane, start(2); rightLane, laneY; ...
    leftLane, laneY; leftLane, finish(2); finish]);
end

function add_logger(modelName, blockName, variableName, position)
add_block('simulink/Sinks/To Workspace', [modelName, '/', blockName], ...
    'VariableName', variableName, 'SaveFormat', 'Timeseries', ...
    'Position', position);
end
