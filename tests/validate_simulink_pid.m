function res = validate_simulink_pid()
%VALIDATE_SIMULINK_PID Check that quarter_car.slx reproduces the PID_Group cases.
%
%   The MATLAB reference behind the report figures is
%   matlab/controllers/PID_Group.m, which plots three closed-loop cases.
%   quarter_car.slx reproduces all three through the base-workspace variable
%   ctrlMode (see models/quarter_car_pid_init.m):
%
%       ctrlMode 0  passive        <-> ctrl.simulate_passive(road)
%       ctrlMode 1  PID unlimited  <-> ctrl.simulate_linear(road, ...)
%       ctrlMode 2  PID limited    <-> ctrl.simulate_limited(road, true, ..., p)
%
%   A fourth pair of runs shrinks the force limit so that the anti-windup is
%   actually exercised, and checks that the same limit is bypassed in
%   ctrlMode 1. Tolerances are the ode15s integration tolerances of the two
%   sides, not modelling allowances: a real plant or controller difference
%   would be orders of magnitude larger.
%
%   RETURNED STRUCT
%       res.pass       true when every assertion held
%       res.errors     table, worst |Simulink - MATLAB| per signal and mode
%       res.saturated  the reduced-limit anti-windup comparison
%       res.model      the model file that was checked
%
%   Owner: PID team. Run after every build_simulink_model change
%   (CONTRIBUTING.md section 2.1).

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

% --- the three cases PID_Group.m plots -----------------------------------
reference = { ...
    ctrl.simulate_passive(road), ...
    ctrl.simulate_linear(road, 'MATLAB PID unlimited'), ...
    ctrl.simulate_limited(road, true, 'MATLAB PID force-limited + AW', p)};
modeNames = {'passive (ctrlMode 0)', 'PID unlimited (ctrlMode 1)', ...
    'PID limited + AW (ctrlMode 2)'};
tolerance = struct('travel_m', 1e-5, 'acceleration_m_s2', 1e-3, ...
    'tyre_load_N', 1, 'requested_force_N', 0.1, 'applied_force_N', 0.1);

errors = table();
for mode = 0:2
    assignin('base', 'ctrlMode', mode);
    simOut = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
        'ReturnWorkspaceOutputs', 'on');
    referenceNow = reference{mode + 1};
    travel = sample(simOut.get('sim_travel'), road.t);
    acceleration = sample(simOut.get('sim_acceleration'), road.t);
    tyreLoad = sample(simOut.get('sim_tyre_load'), road.t);
    requested = sample(simOut.get('sim_force_requested'), road.t);
    applied = sample(simOut.get('sim_force_applied'), road.t);

    errors = [errors; table(string(modeNames{mode + 1}), ...
        max(abs(travel - referenceNow.travel)), ...
        max(abs(acceleration - referenceNow.accel)), ...
        max(abs(tyreLoad - referenceNow.dFt)), ...
        max(abs(requested - referenceNow.uRequested)), ...
        max(abs(applied - referenceNow.u)), ...
        'VariableNames', {'Case', 'Travel_m', 'Acceleration_m_s2', ...
        'TyreLoad_N', 'RequestedForce_N', 'AppliedForce_N'})]; %#ok<AGROW>

    row = errors(end, :);
    assert(row.Travel_m < tolerance.travel_m, ...
        '%s: travel mismatch %.6g m.', row.Case, row.Travel_m);
    assert(row.Acceleration_m_s2 < tolerance.acceleration_m_s2, ...
        '%s: acceleration mismatch %.6g m/s^2.', row.Case, row.Acceleration_m_s2);
    assert(row.TyreLoad_N < tolerance.tyre_load_N, ...
        '%s: tyre-load mismatch %.6g N.', row.Case, row.TyreLoad_N);
    assert(row.RequestedForce_N < tolerance.requested_force_N, ...
        '%s: requested-force mismatch %.6g N.', row.Case, row.RequestedForce_N);
    assert(row.AppliedForce_N < tolerance.applied_force_N, ...
        '%s: applied-force mismatch %.6g N.', row.Case, row.AppliedForce_N);
    assert(max(abs(applied)) <= p.force_max + 1e-9, ...
        '%s: Simulink applied more than p.force_max.', row.Case);
    assert(all(isfinite([travel; acceleration; tyreLoad; requested; applied]), 'all'), ...
        '%s: a logged Simulink signal is not finite.', row.Case);
    if mode == 0
        assert(max(abs([requested; applied])) == 0, ...
            'ctrlMode 0 must leave the actuator at zero force.');
    end
end

% --- force limit actually acts, and the anti-windup is really engaged -----
saturationLimit = 0.25 * max(abs(reference{2}.u));
actuatorBlock = find_system(modelName, 'LookUnderMasks', 'all', ...
    'Name', 'Actuator Limit');
assert(numel(actuatorBlock) == 1, 'Expected one actuator saturation block.');
originalLimits = {get_param(actuatorBlock{1}, 'UpperLimit'), ...
    get_param(actuatorBlock{1}, 'LowerLimit')};
restoreLimits = onCleanup(@() restore_actuator_limit(modelName, originalLimits)); %#ok<NASGU>
% Full precision: num2str would round the limit and let the block exceed it.
set_param(actuatorBlock{1}, 'UpperLimit', sprintf('%.17g', saturationLimit), ...
    'LowerLimit', sprintf('%.17g', -saturationLimit));

pSaturated = p;
pSaturated.force_max = saturationLimit;
saturatedReference = ctrl.simulate_limited(road, true, ...
    'MATLAB reduced-limit PID', pSaturated);
assignin('base', 'ctrlMode', 2);
saturatedOut = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
    'ReturnWorkspaceOutputs', 'on');
saturatedTravel = sample(saturatedOut.get('sim_travel'), road.t);
saturatedRequested = sample(saturatedOut.get('sim_force_requested'), road.t);
saturatedApplied = sample(saturatedOut.get('sim_force_applied'), road.t);
saturatedErrors = struct( ...
    'travel_m', max(abs(saturatedTravel - saturatedReference.travel)), ...
    'requested_force_N', max(abs(saturatedRequested - saturatedReference.uRequested)), ...
    'applied_force_N', max(abs(saturatedApplied - saturatedReference.u)));
assert(saturatedErrors.travel_m < tolerance.travel_m, ...
    'Reduced-limit Simulink/MATLAB travel mismatch: %.6g m.', saturatedErrors.travel_m);
assert(saturatedErrors.requested_force_N < tolerance.requested_force_N, ...
    'Reduced-limit requested-force mismatch: %.6g N.', saturatedErrors.requested_force_N);
assert(saturatedErrors.applied_force_N < tolerance.applied_force_N, ...
    'Reduced-limit applied-force mismatch: %.6g N.', saturatedErrors.applied_force_N);
assert(max(abs(saturatedApplied)) <= saturationLimit + 1e-9);
assert(any(abs(saturatedApplied) >= saturationLimit - 1e-3), ...
    'The reduced-limit test did not activate Simulink saturation.');

% The same reduced limit must be bypassed in ctrlMode 1, otherwise the
% "PID unlimited" curve of PID_Group.m cannot be reproduced.
assignin('base', 'ctrlMode', 1);
bypassOut = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
    'ReturnWorkspaceOutputs', 'on');
bypassApplied = sample(bypassOut.get('sim_force_applied'), road.t);
bypassReference = ctrl.simulate_linear(road, 'MATLAB unlimited under the reduced limit');
assert(max(abs(bypassApplied - bypassReference.u)) < tolerance.applied_force_N, ...
    'ctrlMode 1 must ignore the actuator limit (max |error| %.6g N).', ...
    max(abs(bypassApplied - bypassReference.u)));
assert(max(abs(bypassApplied)) > saturationLimit + 1e-3, ...
    'ctrlMode 1 did not bypass the reduced actuator limit.');

res = struct('pass', true, 'errors', errors, ...
    'saturated_errors', saturatedErrors, 'model', modelFile);
fprintf('\nSimulink PID validation: PASS (ctrlMode 0, 1 and 2).\n');
disp(errors);
fprintf('Reduced-limit anti-windup: travel %.3g m, requested %.3g N, applied %.3g N.\n', ...
    saturatedErrors.travel_m, saturatedErrors.requested_force_N, ...
    saturatedErrors.applied_force_N);
end

function values = sample(signal, time)
values = interp1(signal.Time, signal.Data, time, 'linear');
assert(all(isfinite(values)), 'Logged Simulink signal does not cover the full test window.');
end

function restore_actuator_limit(modelName, limits)
% Guarded so it is harmless whatever order the onCleanup objects run in.
if ~bdIsLoaded(modelName)
    return;
end
block = find_system(modelName, 'LookUnderMasks', 'all', 'Name', 'Actuator Limit');
if ~isempty(block)
    set_param(block{1}, 'UpperLimit', limits{1}, 'LowerLimit', limits{2});
end
end
