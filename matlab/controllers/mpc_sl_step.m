function u = mpc_sl_step(x, c)
%MPC_SL_STEP MPC call used by the MATLAB Function block in quarter_car_mpc.slx.
%   mpc_sl_step('init', ctrl) resets it (done by the model InitFcn),
%   then u = mpc_sl_step(x) every Ts.

persistent ctrl ws
if ischar(x)
    ctrl = c;  ws = [];  u = 0;
    return
end
if isempty(ctrl), ctrl = mpc_design(params()); end
[u, ws] = mpc_step(ctrl, x(:), ws);
end
