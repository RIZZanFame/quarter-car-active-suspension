function ctrl = mpc_design(p, w)
%MPC_DESIGN Constrained MPC with the same cost as the LQR.
%
%   ctrl = mpc_design(p, w) designs the MPC from the discretised plant and
%   the shared cost w = weights(p), with explicit force and travel
%   constraints (docs/WORKPLAN.md 3.3).
%
%   RETURNS struct (contract):
%       ctrl.name        'MPC'
%       ctrl.type        'mpc'
%       ctrl.Ts          sampling time [s] (p.mpc.Ts, 5-10 ms)
%       ctrl.Np          prediction horizon [samples] (about 1 s)
%       ctrl.Nc          control horizon [samples]
%       ctrl.mpcobj      MPC Toolbox object if licensed, else []
%       ctrl.solver      'mpctoolbox' or 'quadprog' (hand-coded fallback)
%       ctrl.Q, .R, .N   cost actually used (from weights.m)
%       ctrl.constraints struct: force_max, travel_max
%       ctrl.linear      logical: unconstrained linear variant, used for the
%                        frequency-response test
%       ctrl.evidence    struct: LQR-equivalence check on a small bump,
%                        computation time per step, closed-loop stability
%
%   The plant is x_dot = A*x + B*u + L*zr_dot. Discretise (A,B) with p.mpc.Ts
%   and treat zr_dot as an unmeasured disturbance; the controlled outputs are
%   travel x1 (constraint p.travel_max) and body acceleration (cost).
%
%   Validation step: on a small bump where no constraint is active, MPC must
%   reproduce the LQR response. This proves the implementation is correct.
%
%   Owner: Person 3 (MPC lead), with P1 from week 2. Status: TODO - runs
%   unconstrained by 6 Dec, constrained + equivalence check by 13 Dec.
%   Reference: docs/WORKPLAN.md sections 3.3, 4.

error('mpc_design:TODO', ...
    'Not implemented yet. Owner: Person 3. See docs/WORKPLAN.md section 3.3.');
end
