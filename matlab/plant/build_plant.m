function plant = build_plant(p)
%BUILD_PLANT Assemble the quarter-car plant in the brief's state representation.
%
%   plant = build_plant(p) returns the linear time-invariant plant used by
%   every controller and every test.
%
%   STATE (Rajamani form, prescribed by the official project brief):
%       x1 = zs - zu    suspension deflection (rattle space)       [m]
%       x2 = zs_dot     absolute velocity of the sprung mass       [m/s]
%       x3 = zu - zr    tyre deflection                            [m]
%       x4 = zu_dot     absolute velocity of the unsprung mass     [m/s]
%
%   MODEL:  x_dot = A*x + B*u + L*zr_dot
%       u       actuator force [N]    (controlled input)
%       zr_dot  road velocity  [m/s]  (disturbance - note the derivative!)
%
%   Because the disturbance is the road VELOCITY, the road displacement
%   zr(t) used for plots and for the tyre-deflection check must be integrated
%   once; the test bench does this (tests/run_test.m).
%
%   RETURNED STRUCT (contract - do not rename fields):
%       plant.A            4x4   state matrix
%       plant.B            4x1   control input matrix
%       plant.L            4x1   road-velocity disturbance matrix
%       plant.Ca           1x4   body acceleration: accel = Ca*x + Da*u
%       plant.Da           1x1
%       plant.C_travel     1x4   suspension travel = zs - zu = x1
%       plant.D_travel     1x1   (zero)
%       plant.C_tyre       1x4   dynamic tyre load = kt*x3
%       plant.D_tyre       1x1   (zero in this representation)
%       plant.static_load  scalar (p.ms+p.mu)*p.g
%       plant.x0           4x1   zero vector (deviations from equilibrium)
%       plant.state_names  1x4 cell (p.state_names)
%
%   Do NOT differentiate the state numerically to obtain body acceleration:
%   use Ca and Da. Two of the controlled outputs - travel (x1) and tyre
%   deflection (x3) - are states in this representation, which is one of its
%   advantages for the LQR/MPC design.
%
%   EQUIVALENCE: the MathWorks example and the earlier draft use
%   x_MW = [zs; zs_dot; zu; zu_dot] with zr as disturbance. The two models
%   have the same eigenvalues and transfer functions; docs/REQUIREMENTS.md
%   section 4 gives the transformation. Implement the Rajamani form here and
%   keep the displacement form only as a validation cross-check.
%
%   VALIDATION TARGETS (check them here or in a validation script):
%       body mode  ~1.12 Hz, zeta ~0.20   (uncoupled estimate 1.16 Hz)
%       wheel mode ~9.26 Hz, zeta ~0.15   (uncoupled estimate 9.33 Hz)
%       force-to-travel zeros at ~3.7 Hz
%   See matlab/plant/README.md.
%
%   Owner: Person 1. Status: implemented (Rajamani form, 8 Dec 2026).
%   Reference: docs/WORKPLAN.md sections 2.2-2.5; docs/REQUIREMENTS.md.

% --- parameters we depend on ----------------------------------------------
required = {'ms', 'mu', 'ks', 'bs', 'kt', 'g'};
for k = 1:numel(required)
    if ~isfield(p, required{k})
        error('build_plant:MissingParam', ...
            'params() must define p.%s (see params.m).', required{k});
    end
end

% --- state matrix: one row per state equation ----------------------------
%   x1_dot = x2 - x4
%   x2_dot = -(ks/ms) x1 - (bs/ms) x2                + (bs/ms) x4 + (1/ms) u
%   x3_dot = x4                                      - zr_dot
%   x4_dot =  (ks/mu) x1 + (bs/mu) x2 - (kt/mu) x3 - (bs/mu) x4 - (1/mu) u
A = zeros(4, 4);
A(1, :) = [          0,            1,            0,           -1];
A(2, :) = [-p.ks/p.ms, -p.bs/p.ms,            0,  p.bs/p.ms];
A(3, :) = [          0,            0,            0,            1];
A(4, :) = [ p.ks/p.mu,  p.bs/p.mu,  -p.kt/p.mu,  -p.bs/p.mu];

% --- inputs: control force (B) and road velocity (L) ----------------------
B = [0; 1/p.ms; 0; -1/p.mu];
L = [0; 0; -1; 0];

% --- outputs --------------------------------------------------------------
%   body acceleration: use Ca and Da, never a numerical derivative of x2.
Ca = A(2, :);       % = [-ks/ms, -bs/ms, 0, bs/ms]
Da = B(2);          % = 1/ms

% --- pack the contract ----------------------------------------------------
plant.A  = A;
plant.B  = B;
plant.L  = L;

plant.Ca = Ca;
plant.Da = Da;

plant.C_travel = [1, 0, 0, 0];      % travel = zs - zu = x1
plant.D_travel = 0;

plant.C_tyre = [0, 0, p.kt, 0];     % dynamic tyre load = kt * x3
plant.D_tyre = 0;

plant.static_load = (p.ms + p.mu) * p.g;
plant.x0 = zeros(4, 1);
if isfield(p, 'sim') && isfield(p.sim, 'x0')
    plant.x0 = p.sim.x0;
end
if isfield(p, 'state_names')
    plant.state_names = p.state_names;
else
    plant.state_names = {'zs-zu', 'zs_dot', 'zu-zr', 'zu_dot'};
end
end
