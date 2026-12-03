function ctrl = lqr_design(p)
%LQR_DESIGN Full-state LQR for the quarter car.
%
%   ctrl = lqr_design(p) designs the LQR from the validated plant
%   (plant/build_plant.m) and the shared cost (controllers/weights.m):
%
%       u = -K*x
%
%   RETURNS struct (contract):
%       ctrl.name       'LQR'
%       ctrl.type       'lqr'
%       ctrl.K          1x4 feedback gain
%       ctrl.Q, .R      cost matrices actually used
%       ctrl.N          4x1 cross term (or zeros if the cost has none)
%       ctrl.poles      closed-loop eigenvalues
%       ctrl.evidence   struct: controllability check, closed-loop stability,
%                       normalisation summary, what sensors/estimator a real
%                       car would need
%
%   If body acceleration enters the cost, build the cross term as in
%   docs/WORKPLAN.md 3.2:
%       Q = q*Ca'*Ca + ...;  R = ...;  N = q*Ca'*Da
%   and call lqr(A,B,Q,R,N) (or lqry). Do not silently drop N.
%
%   Owner: Person 2 (LQR lead). Status: TODO - gains frozen 13 Dec.
%   Reference: docs/WORKPLAN.md sections 3.2, 3.

error('lqr_design:TODO', ...
    'Not implemented yet. Owner: Person 2. See docs/WORKPLAN.md section 3.2.');
end
