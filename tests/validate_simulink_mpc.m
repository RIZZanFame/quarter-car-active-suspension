function res = validate_simulink_mpc()
%VALIDATE_SIMULINK_MPC quarter_car_mpc.slx must match the MATLAB MPC loop.
%   Nominal bump and 10 cm bump (force limit active).

root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root, 'matlab')), fullfile(root, 'models'), fullfile(root, 'tests'));
mdl = 'quarter_car_mpc';
load_system(fullfile(root, 'models', [mdl '.slx']));
if evalin('base', 'exist(''mpcBumpHeight'', ''var'')')
    previous = evalin('base', 'mpcBumpHeight');
    cleanup = onCleanup(@() assignin('base', 'mpcBumpHeight', previous)); %#ok<NASGU>
else
    cleanup = onCleanup(@() evalin('base', 'clear mpcBumpHeight')); %#ok<NASGU>
end

p = params();
ctrl = mpc_design(p);
H = [p.bump.height p.test.big_bump_height];
res = struct('height', num2cell(H), 'travel_err', [], 'accel_err', [], 'force_err', []);
for i = 1:numel(H)
    assignin('base', 'mpcBumpHeight', H(i));
    out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
    y = out.get('mpcOut');
    ts = y.time;  sl = y.signals.values;

    ref = sim_closed_loop(ctrl, make_bump(p, struct('height', H(i))), p, 'mpc');
    assert(all(ref.exitflag > 0), 'MPC reference used a fallback control move.');
    assert(numel(ts) == numel(ref.t) && max(abs(ts(:)-ref.t)) < 1e-9, ...
        'Simulink and MATLAB MPC time grids differ.');
    assert(all(isfinite(sl(:))), 'Non-finite Simulink MPC result.');
    tr = interp1(ref.t, ref.travel, ts);
    ac = interp1(ref.t, ref.accel, ts);
    fo = interp1(ref.t, ref.force_applied, ts);
    res(i).travel_err = max(abs(sl(:,1) - tr))/max(abs(tr));
    res(i).accel_err  = max(abs(sl(:,2) - ac))/max(abs(ac));
    res(i).force_err  = max(abs(sl(:,3) - fo))/max(abs(fo));
    fprintf('bump %.2f m: rel. err travel %.1e  accel %.1e  force %.1e\n', H(i), ...
        res(i).travel_err, res(i).accel_err, res(i).force_err);
    assert(res(i).travel_err < 1e-3 && res(i).accel_err < 1e-3 && res(i).force_err < 1e-3, 'Simulink and MATLAB MPC differ');
end
disp('Simulink MPC matches the MATLAB implementation.')
end
