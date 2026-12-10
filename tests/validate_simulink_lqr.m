function results = validate_simulink_lqr()
%VALIDATE_SIMULINK_LQR Compare the LQR block model with the MATLAB simulation.
%   results = validate_simulink_lqr() builds the model if needed and checks
%   travel, body acceleration and applied force on the nominal road bump.
%   The saved default is tested first, then Comfort=4 is tested without
%   changing the saved model. Returns one metrics row per case.
%   Owner: LQR team. Requires Simulink and the toolbox-free LQR design.

root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root, 'matlab')), fullfile(root, 'models'));
modelFile = build_lqr_model();
[~, mdl] = fileparts(modelFile);
load_system(modelFile);
assert(~bdIsDirty(mdl), 'Save or close unsaved edits to the LQR model before validating.');

p = params();
road = make_bump(p);
defaultCtrl = lqr_design(p);
controllers = {defaultCtrl, lqr_design(p, weights(p, 'Comfort', 4))};
caseNames = {'Default', 'Comfort 4'};

% Relative error per channel, measured against its reference peak.
% An identical solver and sample grid should agree within this tolerance.
tolerance = 1e-3;
metrics = zeros(numel(controllers), 6);
for k = 1:numel(controllers)
    ctrl = controllers{k};
    simIn = Simulink.SimulationInput(mdl);
    if k > 1
        simIn = setVariable(simIn, 'lqrK', ctrl.K, 'Workspace', mdl);
    end
    simOut = sim(simIn);
    output = simOut.get('lqrOut');
    y = output.signals.values;
    ref = sim_closed_loop(ctrl, road, p, 'lqr');
    expected = [ref.travel, ref.accel, ref.force_applied];
    assert(isequal(size(y), size(expected)), ...
        'Expected three signal columns for every MATLAB simulation step.');
    assert(numel(output.time) == numel(ref.t) && ...
        max(abs(output.time(:) - ref.t(:))) < p.sim.dt * 1e-6, ...
        'The Simulink log and the MATLAB reference have different time grids.');
    assert(all(isfinite(y(:))), 'Simulink returned a non-finite result.');

    peakError = max(abs(y - expected), [], 1);
    scaledError = peakError ./ max(max(abs(expected), [], 1), eps);
    metrics(k, :) = [sqrt(mean(y(:, 2).^2)), max(abs(y(:, 1))), ...
        max(abs(y(:, 3))), scaledError];
    fprintf('%s: RMS %.3f m/s^2, travel %.1f mm, force %.0f N\n', ...
        caseNames{k}, metrics(k, 1), 1000 * metrics(k, 2), metrics(k, 3));
    assert(all(scaledError <= tolerance), ...
        ['%s: Simulink vs MATLAB max relative errors. ', ...
         'Travel %.3g, acceleration %.3g, force %.3g (limit %.3g).'], ...
        caseNames{k}, scaledError(1), scaledError(2), scaledError(3), tolerance);
end

results = array2table(metrics, 'RowNames', caseNames, 'VariableNames', ...
    {'AccelRMS_m_s2', 'PeakTravel_m', 'PeakForce_N', ...
     'TravelRelError', 'AccelRelError', 'ForceRelError'});
disp('PASS: both Simulink runs match the MATLAB reference.');
end
