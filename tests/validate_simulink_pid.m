function res = validate_simulink_pid()
%VALIDATE_SIMULINK_PID Compare the Simulink and MATLAB filtered-PID responses.

projectRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(projectRoot));
modelFile = fullfile(projectRoot, 'models', 'quarter_car.slx');
assert(isfile(modelFile), 'validate_simulink_pid:ModelMissing', ...
    'Expected the Simulink model at models/quarter_car.slx.');

[p, ctrl, road] = quarter_car_pid_init();
[~, modelName] = fileparts(modelFile);
load_system(modelFile);
cleanup = onCleanup(@() close_system(modelName, 0)); %#ok<NASGU>
set_param(modelName, 'SimulationCommand', 'update');
algebraicLoops = Simulink.BlockDiagram.getAlgebraicLoops(modelName);
assert(isempty(algebraicLoops), 'The Simulink model contains an algebraic loop.');
lineHandles = find_system(modelName, 'LookUnderMasks', 'all', ...
    'FindAll', 'on', 'Type', 'line');
for k = 1:numel(lineHandles)
    points = get_param(lineHandles(k), 'Points');
    differences = diff(points, 1, 1);
    assert(all(differences(:, 1) == 0 | differences(:, 2) == 0), ...
        'A Simulink signal segment is not horizontal or vertical.');
end
simOut = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
    'ReturnWorkspaceOutputs', 'on');

simTravel = simOut.get('sim_travel');
simAcceleration = simOut.get('sim_acceleration');
simTyreLoad = simOut.get('sim_tyre_load');
simRequested = simOut.get('sim_force_requested');
simApplied = simOut.get('sim_force_applied');

reference = ctrl.simulate_limited(road, true, 'MATLAB force-limited PID', p);
travel = sample(simTravel, road.t);
acceleration = sample(simAcceleration, road.t);
tyreLoad = sample(simTyreLoad, road.t);
requested = sample(simRequested, road.t);
applied = sample(simApplied, road.t);

errors = struct( ...
    'travel_m', max(abs(travel - reference.travel)), ...
    'acceleration_m_s2', max(abs(acceleration - reference.accel)), ...
    'tyre_load_N', max(abs(tyreLoad - reference.dFt)), ...
    'requested_force_N', max(abs(requested - reference.uRequested)), ...
    'applied_force_N', max(abs(applied - reference.u)));

assert(errors.travel_m < 1e-5, ...
    'Simulink/MATLAB travel mismatch: %.6g m.', errors.travel_m);
assert(errors.acceleration_m_s2 < 1e-3, ...
    'Simulink/MATLAB acceleration mismatch: %.6g m/s^2.', errors.acceleration_m_s2);
assert(errors.tyre_load_N < 1, ...
    'Simulink/MATLAB tyre-load mismatch: %.6g N.', errors.tyre_load_N);
assert(errors.requested_force_N < 0.1, ...
    'Simulink/MATLAB requested-force mismatch: %.6g N.', errors.requested_force_N);
assert(errors.applied_force_N < 0.1, ...
    'Simulink/MATLAB applied-force mismatch: %.6g N.', errors.applied_force_N);
assert(max(abs(applied)) <= p.force_max + 1e-9);
assert(all(isfinite([travel; acceleration; tyreLoad; requested; applied]), 'all'));

saturationLimit = 0.25 * max(abs(reference.u));
actuatorBlock = find_system(modelName, 'LookUnderMasks', 'all', ...
    'Name', 'Actuator Limit');
assert(numel(actuatorBlock) == 1, 'Expected one actuator saturation block.');
set_param(actuatorBlock{1}, ...
    'UpperLimit', num2str(saturationLimit), ...
    'LowerLimit', num2str(-saturationLimit));
saturatedOut = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
    'ReturnWorkspaceOutputs', 'on');
pSaturated = p;
pSaturated.force_max = saturationLimit;
saturatedReference = ctrl.simulate_limited(road, true, ...
    'MATLAB reduced-limit PID', pSaturated);
saturatedTravel = sample(saturatedOut.get('sim_travel'), road.t);
saturatedRequested = sample(saturatedOut.get('sim_force_requested'), road.t);
saturatedApplied = sample(saturatedOut.get('sim_force_applied'), road.t);
saturatedErrors = struct( ...
    'travel_m', max(abs(saturatedTravel - saturatedReference.travel)), ...
    'requested_force_N', max(abs(saturatedRequested - saturatedReference.uRequested)), ...
    'applied_force_N', max(abs(saturatedApplied - saturatedReference.u)));
assert(saturatedErrors.travel_m < 1e-5, ...
    'Reduced-limit Simulink/MATLAB travel mismatch: %.6g m.', saturatedErrors.travel_m);
assert(saturatedErrors.requested_force_N < 0.1, ...
    'Reduced-limit requested-force mismatch: %.6g N.', saturatedErrors.requested_force_N);
assert(saturatedErrors.applied_force_N < 0.1, ...
    'Reduced-limit applied-force mismatch: %.6g N.', saturatedErrors.applied_force_N);
assert(max(abs(saturatedApplied)) <= saturationLimit + 1e-9);
assert(any(abs(saturatedApplied) >= saturationLimit - 1e-3), ...
    'The reduced-limit test did not activate Simulink saturation.');

res = struct('pass', true, 'errors', errors, ...
    'saturated_errors', saturatedErrors, 'model', modelFile);
fprintf('\nSimulink PID validation: PASS.\n');
fprintf('Maximum travel error: %.6g m; acceleration error: %.6g m/s^2.\n', ...
    errors.travel_m, errors.acceleration_m_s2);
fprintf('Maximum tyre-load error: %.6g N; applied-force error: %.6g N.\n', ...
    errors.tyre_load_N, errors.applied_force_N);
end

function values = sample(signal, time)
values = interp1(signal.Time, signal.Data, time, 'linear');
assert(all(isfinite(values)), 'Logged Simulink signal does not cover the full test window.');
end
