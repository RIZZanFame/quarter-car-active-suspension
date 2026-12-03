function w = weights(p)
%WEIGHTS Normalised LQR cost matrices, shared by LQR and MPC.
%
%   w = weights(p) returns the quadratic cost used by BOTH the LQR and the
%   MPC, so that the comparison is fair by construction
%   (docs/WORKPLAN.md 3.2-3.3).
%
%   State (Rajamani form): x = [zs-zu; zs_dot; zu-zr; zu_dot].
%   The cost penalises
%       x1 = suspension travel      (rattle space, envelope p.travel_max)
%       x3 = tyre deflection        (road holding; dynamic tyre load = p.kt*x3)
%       x2, x4 = velocities         (as needed for a well-posed problem)
%       u = actuator force          (effort, limit p.force_max)
%   and optionally the body acceleration, which is NOT a state:
%       accel = Ca*x + Da*u
%       Q += q*Ca'*Ca,  R += q*Da^2,  N = q*Ca'*Da
%
%   RETURNS struct (contract):
%       w.Q            4x4  state weight matrix
%       w.R            1x1  input weight
%       w.N            4x1  state-input cross term (non-zero when body
%                           acceleration is penalised)
%       w.normalisation struct: for each term, the maximum acceptable value
%                           used for Bryson normalisation (e.g. travel
%                           0.08 m, force 2000 N, body accel 1 m/s^2)
%       w.rationale    char: two or three sentences the report can quote
%
%   RULE: Q, R and N are frozen on 13 Dec. From then on, LQR and MPC use
%   exactly these numbers; any change is a new decision entry.
%
%   Owner: Person 2 (LQR lead). Status: TODO - v0 due 6 Dec, final 13 Dec.
%   Reference: docs/WORKPLAN.md sections 3.2, 4.

error('weights:TODO', ...
    'Not implemented yet. Owner: Person 2. v0 due 6 Dec, final cost frozen 13 Dec.');
end
