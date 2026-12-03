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
%   See plant/README.md.
%
%   Owner: Person 1. Status: TODO - week 1 deliverable, due at the 6 Dec gate.
%   Reference: docs/WORKPLAN.md sections 2.2-2.5; docs/REQUIREMENTS.md.

error('build_plant:TODO', ...
    ['Not implemented yet. Owner: Person 1. ', ...
     'Implement A, B, L and the output matrices from docs/WORKPLAN.md section 2.3.']);
end
