function res = validate_simulink_pid()
%VALIDATE_SIMULINK_PID Check that quarter_car.slx reproduces all PID cases.
%
%   Verifies that models/quarter_car.slx (built on the Rajamani state-space
%   plant build_plant(p) driven by road velocity zr_dot) agrees numerically
%   with the base-MATLAB reference simulations in matlab/controllers/pid_design.m
%   across all four control modes:
%
%       ctrlMode 0  passive             <-> ctrl.simulate_passive(road)
%       ctrlMode 1  PID unlimited       <-> ctrl.simulate_linear(road, ...)
%       ctrlMode 2  PID limited + AW    <-> ctrl.simulate_limited(road, true, ..., p)
%       ctrlMode 3  PID limited, no AW  <-> ctrl.simulate_limited(road, false, ..., p)
%
%   Additional checks verify:
%     - zero algebraic loops and strictly orthogonal (horizontal/vertical) lines;
%     - reduced-limit saturation (Fmax = 0.25 * max|u_lin|) in both ctrlMode 2
%       (with back-calculation anti-windup) and ctrlMode 3 (without anti-windup)
%       via workspace slOverrides without mutating block strings;
%     - actuator limit bypass in ctrlMode 1 under the same reduced limit;
%     - internal state logging (4 Rajamani states + integral force state).
%
%   Owner: PID team. Run after every build_simulink_model change.

projectRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(projectRoot, 'matlab')), ...
    fullfile(projectRoot, 'models'), fullfile(projectRoot, 'tests'));
modelFile = fullfile(projectRoot, 'models', 'quarter_car.slx');
assert(isfile(modelFile), 'validate_simulink_pid:ModelMissing', ...
    'Expected the Simulink model at models/quarter_car.slx.');

evalin('base', 'clear ctrlMode slOverrides');
cleanupWorkspace = onCleanup(@() evalin('base', 'clear ctrlMode slOverrides')); %#ok<NASGU>
[p, ctrl, road] = quarter_car_pid_init();

[~, modelName] = fileparts(modelFile);
load_system(modelFile);
cleanupModel = onCleanup(@() close_system(modelName, 0)); %#ok<NASGU>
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

% --- Nominal bump across all four modes (ctrlMode 0..3) ------------------
reference = { ...
    ctrl.simulate_passive(road), ...
    ctrl.simulate_linear(road, 'MATLAB PID unlimited'), ...
    ctrl.simulate_limited(road, true, 'MATLAB PID force-limited + AW', p), ...
    ctrl.simulate_limited(road, false, 'MATLAB PID force-limited, no AW', p)};
modeNames = { ...
    'passive (ctrlMode 0)', ...
    'PID unlimited (ctrlMode 1)', ...
    'PID limited + AW (ctrlMode 2)', ...
    'PID limited, no AW (ctrlMode 3)'};
tolerance = struct('travel_m', 1e-5, 'acceleration_m_s2', 1e-3, ...
    'tyre_load_N', 1, 'requested_force_N', 0.1, 'applied_force_N', 0.1);
% Force tolerance: 0.1 N or 0.01 % of the peak force, whichever is larger.
% With the 13 Dec design (Kd/Tf ~ 2.6e5 N/m) the derivative path is stiff and
% the solver difference reaches ~0.2 N on a ~1900 N peak.
forceTolerance = max(0.1, 1e-4 * max(abs(reference{2}.uRequested)));
tolerance.requested_force_N = forceTolerance;
tolerance.applied_force_N = forceTolerance;

errors = table();
for mode = 0:3
    assignin('base', 'ctrlMode', mode);
    simOut = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
        'ReturnWorkspaceOutputs', 'on');
    referenceNow = reference{mode + 1};
    travel = sample(simOut.get('sim_travel'), road.t);
    acceleration = sample(simOut.get('sim_acceleration'), road.t);
    tyreLoad = sample(simOut.get('sim_tyre_load'), road.t);
    requested = sample(simOut.get('sim_force_requested'), road.t);
    applied = sample(simOut.get('sim_force_applied'), road.t);
    states = sample_matrix(simOut.get('sim_states'), road.t);
    integralForce = sample(simOut.get('sim_integral_force'), road.t);

    assert(size(states, 2) == 4, 'Expected 4 logged Rajamani plant states.');
    assert(max(abs(states(:, 1) - travel)) < 1e-12, ...
        'State x1 does not match logged suspension travel.');
    assert(all(isfinite(integralForce)), 'Logged integral force is not finite.');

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
        assert(max(abs([requested; applied; integralForce])) == 0, ...
            'ctrlMode 0 must leave the controller and actuator identically at zero.');
    end
end

% --- Reduced-limit saturation check (AW on in mode 2 vs AW off in mode 3) -
saturationLimit = 0.25 * max(abs(reference{2}.u));
pSaturated = p;
pSaturated.force_max = saturationLimit;
assignin('base', 'slOverrides', struct('force_max', saturationLimit));

satRefWithAW = ctrl.simulate_limited(road, true, ...
    'MATLAB reduced-limit PID + AW', pSaturated);
satRefNoAW = ctrl.simulate_limited(road, false, ...
    'MATLAB reduced-limit PID, no AW', pSaturated);

assignin('base', 'ctrlMode', 2);
satOutAW = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
    'ReturnWorkspaceOutputs', 'on');
satTravelAW = sample(satOutAW.get('sim_travel'), road.t);
satReqAW = sample(satOutAW.get('sim_force_requested'), road.t);
satAppAW = sample(satOutAW.get('sim_force_applied'), road.t);
satIntAW = sample(satOutAW.get('sim_integral_force'), road.t);

assignin('base', 'ctrlMode', 3);
satOutNoAW = sim(modelName, 'StopTime', num2str(p.sim.bump.T), ...
    'ReturnWorkspaceOutputs', 'on');
satTravelNoAW = sample(satOutNoAW.get('sim_travel'), road.t);
satReqNoAW = sample(satOutNoAW.get('sim_force_requested'), road.t);
satAppNoAW = sample(satOutNoAW.get('sim_force_applied'), road.t);
satIntNoAW = sample(satOutNoAW.get('sim_integral_force'), road.t);

saturatedErrors = struct( ...
    'travel_m', max(abs(satTravelAW - satRefWithAW.travel)), ...
    'requested_force_N', max(abs(satReqAW - satRefWithAW.uRequested)), ...
    'applied_force_N', max(abs(satAppAW - satRefWithAW.u)), ...
    'no_aw_travel_m', max(abs(satTravelNoAW - satRefNoAW.travel)), ...
    'no_aw_requested_force_N', max(abs(satReqNoAW - satRefNoAW.uRequested)), ...
    'no_aw_applied_force_N', max(abs(satAppNoAW - satRefNoAW.u)));

assert(saturatedErrors.travel_m < tolerance.travel_m, ...
    'Reduced-limit (AW) travel mismatch: %.6g m.', saturatedErrors.travel_m);
assert(saturatedErrors.requested_force_N < tolerance.requested_force_N, ...
    'Reduced-limit (AW) requested-force mismatch: %.6g N.', saturatedErrors.requested_force_N);
assert(saturatedErrors.applied_force_N < tolerance.applied_force_N, ...
    'Reduced-limit (AW) applied-force mismatch: %.6g N.', saturatedErrors.applied_force_N);
assert(saturatedErrors.no_aw_travel_m < tolerance.travel_m, ...
    'Reduced-limit (no AW) travel mismatch: %.6g m.', saturatedErrors.no_aw_travel_m);
assert(saturatedErrors.no_aw_requested_force_N < tolerance.requested_force_N, ...
    'Reduced-limit (no AW) requested-force mismatch: %.6g N.', saturatedErrors.no_aw_requested_force_N);
assert(saturatedErrors.no_aw_applied_force_N < tolerance.applied_force_N, ...
    'Reduced-limit (no AW) applied-force mismatch: %.6g N.', saturatedErrors.no_aw_applied_force_N);
assert(max(abs(satAppAW)) <= saturationLimit + 1e-9 && ...
    max(abs(satAppNoAW)) <= saturationLimit + 1e-9);
assert(any(abs(satAppAW) >= saturationLimit - 1e-3), ...
    'The reduced-limit test did not activate Simulink saturation.');
assert(max(abs(satIntAW - satIntNoAW)) > 1e-4, ...
    'Back-calculation anti-windup did not alter the integral state under saturation.');
% The derivative causes the clipping here, so it must not load the integrator.
assert(max(abs(satIntAW)) < 1, ...
    'Derivative clipping left %.6g N in the Simulink integrator.', max(abs(satIntAW)));

% The same reduced limit must be bypassed in ctrlMode 1.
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
fprintf('\nSimulink PID validation: PASS (ctrlMode 0, 1, 2 and 3).\n');
disp(errors);
fprintf(['Reduced-limit AW residuals: travel %.3g m, requested %.3g N, applied %.3g N.\n', ...
    'Reduced-limit no-AW residuals: travel %.3g m, requested %.3g N, applied %.3g N.\n'], ...
    saturatedErrors.travel_m, saturatedErrors.requested_force_N, ...
    saturatedErrors.applied_force_N, saturatedErrors.no_aw_travel_m, ...
    saturatedErrors.no_aw_requested_force_N, saturatedErrors.no_aw_applied_force_N);
end

function values = sample(signal, time)
data = squeeze(signal.Data);
values = interp1(signal.Time, data(:), time, 'linear');
assert(all(isfinite(values)), 'Logged Simulink signal does not cover the full test window.');
end

function values = sample_matrix(signal, time)
raw = signal.Data;
if ndims(raw) == 3
    % Simulink vector signals in Timeseries can have shape [4 x 1 x N] or [1 x 4 x N].
    sz = size(raw);
    if sz(1) == 4 && sz(2) == 1
        raw = squeeze(raw)';
    elseif sz(1) == 1 && sz(2) == 4
        raw = squeeze(raw)';
    else
        raw = reshape(raw, [], sz(3))';
    end
end
values = interp1(signal.Time, raw, time, 'linear');
assert(all(isfinite(values), 'all'), 'Logged Simulink state matrix does not cover the full window.');
end
