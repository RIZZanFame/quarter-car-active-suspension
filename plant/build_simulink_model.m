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

p = params();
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
add_block('simulink/Signal Routing/Mux', [modelName, '/Force Mux'], ...
    'Inputs', '2', 'Position', [960, 355, 965, 400]);
add_block('simulink/Sinks/Scope', [modelName, '/Force Scope'], ...
    'Position', [1010, 365, 1050, 395]);

add_logger(modelName, 'Travel Log', 'sim_travel', [645, 60, 735, 90]);
add_logger(modelName, 'Acceleration Log', 'sim_acceleration', [645, 100, 735, 130]);
add_logger(modelName, 'Tyre Load Log', 'sim_tyre_load', [645, 140, 735, 170]);
add_logger(modelName, 'Requested Force Log', 'sim_force_requested', [925, 100, 1015, 130]);
add_logger(modelName, 'Applied Force Log', 'sim_force_applied', [925, 140, 1015, 170]);
add_logger(modelName, 'Road Log', 'sim_road', [200, 75, 290, 110]);

add_line(modelName, 'Road Profile/1', 'Quarter-Car Plant/2');
add_line(modelName, 'Road Profile/1', 'Road Log/1');
add_line(modelName, 'Filtered PID/2', 'Quarter-Car Plant/1');
add_line(modelName, 'Quarter-Car Plant/1', 'Filtered PID/1');
add_line(modelName, 'Quarter-Car Plant/1', 'Travel Log/1');
add_line(modelName, 'Quarter-Car Plant/2', 'Acceleration Log/1');
add_line(modelName, 'Quarter-Car Plant/3', 'Tyre Load Log/1');
add_line(modelName, 'Quarter-Car Plant/1', 'Plant Output Mux/1');
add_line(modelName, 'Quarter-Car Plant/2', 'Plant Output Mux/2');
add_line(modelName, 'Quarter-Car Plant/3', 'Plant Output Mux/3');
add_line(modelName, 'Plant Output Mux/1', 'Plant Output Scope/1');
add_line(modelName, 'Filtered PID/1', 'Requested Force Log/1');
add_line(modelName, 'Filtered PID/2', 'Applied Force Log/1');
add_line(modelName, 'Filtered PID/1', 'Force Mux/1');
add_line(modelName, 'Filtered PID/2', 'Force Mux/2');
add_line(modelName, 'Force Mux/1', 'Force Scope/1');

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
    'Inputs', '++', 'Position', [555, 145, 580, 185]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Tyre State'], ...
    'Gain', 'slPlant.C(3, :)', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [390, 265, 500, 300]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Tyre Road Feedthrough'], ...
    'Gain', 'slPlant.D(3, 2)', 'Position', [390, 315, 500, 345]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Dynamic Tyre Load'], ...
    'Inputs', '++', 'Position', [555, 265, 580, 305]);
add_block('simulink/Sinks/Out1', [subsystem, '/Travel'], ...
    'Port', '1', 'Position', [680, 70, 710, 90]);
add_block('simulink/Sinks/Out1', [subsystem, '/Acceleration'], ...
    'Port', '2', 'Position', [680, 150, 710, 170]);
add_block('simulink/Sinks/Out1', [subsystem, '/Tyre Load'], ...
    'Port', '3', 'Position', [680, 270, 710, 290]);

add_line(subsystem, 'Actuator Force/1', 'Plant Input Mux/1');
add_line(subsystem, 'Road Displacement/1', 'Plant Input Mux/2');
add_line(subsystem, 'Plant Input Mux/1', 'State Dynamics/1');
add_line(subsystem, 'State Dynamics/1', 'Suspension Travel/1');
add_line(subsystem, 'State Dynamics/1', 'Acceleration State/1');
add_line(subsystem, 'State Dynamics/1', 'Tyre State/1');
add_line(subsystem, 'Actuator Force/1', 'Acceleration Force/1');
add_line(subsystem, 'Road Displacement/1', 'Tyre Road Feedthrough/1');
add_line(subsystem, 'Acceleration State/1', 'Body Acceleration/1');
add_line(subsystem, 'Acceleration Force/1', 'Body Acceleration/2');
add_line(subsystem, 'Tyre State/1', 'Dynamic Tyre Load/1');
add_line(subsystem, 'Tyre Road Feedthrough/1', 'Dynamic Tyre Load/2');
add_line(subsystem, 'Suspension Travel/1', 'Travel/1');
add_line(subsystem, 'Body Acceleration/1', 'Acceleration/1');
add_line(subsystem, 'Dynamic Tyre Load/1', 'Tyre Load/1');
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
    'Inputs', '+++', 'Position', [390, 85, 415, 145]);
add_block('simulink/Discontinuities/Saturation', [subsystem, '/Actuator Limit'], ...
    'UpperLimit', 'p.force_max', 'LowerLimit', '-p.force_max', ...
    'Position', [485, 100, 555, 140]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Integral Input'], ...
    'Inputs', '++', 'Position', [390, 205, 415, 245]);
add_block('simulink/Continuous/Integrator', [subsystem, '/Integral Force'], ...
    'InitialCondition', '0', 'Position', [465, 205, 495, 245]);
add_block('simulink/Math Operations/Sum', [subsystem, '/Saturation Mismatch'], ...
    'Inputs', '+-', 'Position', [390, 310, 415, 350]);
add_block('simulink/Math Operations/Gain', [subsystem, '/Back Calculation'], ...
    'Gain', '1 / ctrl.antiwindup.tracking_time', ...
    'Position', [275, 310, 340, 350]);
add_block('simulink/Sinks/Out1', [subsystem, '/Requested Force'], ...
    'Port', '1', 'Position', [640, 65, 670, 85]);
add_block('simulink/Sinks/Out1', [subsystem, '/Applied Force'], ...
    'Port', '2', 'Position', [640, 125, 670, 145]);

add_line(subsystem, 'Measured Travel/1', 'Travel Error/1');
add_line(subsystem, 'Travel Error/1', 'Proportional/1');
add_line(subsystem, 'Travel Error/1', 'Filtered Derivative/1');
add_line(subsystem, 'Travel Error/1', 'Integral Gain/1');
add_line(subsystem, 'Proportional/1', 'Force Request/1');
add_line(subsystem, 'Filtered Derivative/1', 'Force Request/2');
add_line(subsystem, 'Integral Force/1', 'Force Request/3');
add_line(subsystem, 'Integral Gain/1', 'Integral Input/1');
add_line(subsystem, 'Integral Input/1', 'Integral Force/1');
add_line(subsystem, 'Force Request/1', 'Actuator Limit/1');
add_line(subsystem, 'Force Request/1', 'Saturation Mismatch/2');
add_line(subsystem, 'Actuator Limit/1', 'Saturation Mismatch/1');
add_line(subsystem, 'Saturation Mismatch/1', 'Back Calculation/1');
add_line(subsystem, 'Back Calculation/1', 'Integral Input/2');
add_line(subsystem, 'Force Request/1', 'Requested Force/1');
add_line(subsystem, 'Actuator Limit/1', 'Applied Force/1');
end

function add_logger(modelName, blockName, variableName, position)
add_block('simulink/Sinks/To Workspace', [modelName, '/', blockName], ...
    'VariableName', variableName, 'SaveFormat', 'Timeseries', ...
    'Position', position);
end
