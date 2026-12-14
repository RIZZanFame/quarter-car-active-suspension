function [u, ws, info] = mpc_step(ctrl, x, ws)
%MPC_STEP Solve the MPC QP for the measured state x and return the first move.
%   [u, ws, info] = mpc_step(ctrl, x, ws), ws = [] on the first call
%   (warm start of the active set). Call it every ctrl.Ts and hold u.

qp = ctrl.qp;
f = [qp.F*x; qp.fEps];
b = qp.w0 + qp.W*x;
if nargin < 3 || isempty(ws), ws.iA = false(size(b)); end

timer = tic;
if strcmp(ctrl.solver, 'mpcActiveSetSolver')
    [z, flag, iA] = mpcActiveSetSolver(qp.H, f, qp.G, b, zeros(0, qp.nz), zeros(0,1), ws.iA, qp.opt);
    ws.iA = iA;
elseif strcmp(ctrl.solver, 'mpc_base_qp')
    [z, flag] = mpc_base_qp(qp, f, b);
else
    [z, ~, flag] = quadprog(qp.H, f, qp.G, b, [], [], [], [], [], qp.opt);
end
info.solve_time = toc(timer);
info.exitflag = flag;

if flag > 0 && numel(z) == qp.nz && all(isfinite(z)) && all(qp.G*z <= b + 1e-6)
    u = qp.uScale*z(1);
    info.eps = z(end-1:end);    % [travel slack; tyre slack]
else
    % QP failed (should not happen with the soft travel limit): saturated LQR
    umax = ctrl.constraints.force_max;
    u = min(max(-ctrl.K*x, -umax), umax);
    info.exitflag = min(flag, -1);
    info.eps = [NaN; NaN];
    ws.iA = false(size(b));
end
end
