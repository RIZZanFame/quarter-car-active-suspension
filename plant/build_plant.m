function plant = build_plant(p)
%BUILD_PLANT Assemble the quarter-car state-space plant.
%
%   plant = build_plant(p) returns the linear time-invariant plant used by
%   every controller and every test.
%
%   STATE (order is frozen; controllers, logs and figures rely on it):
%       x1 = zs      sprung mass displacement from static equilibrium  [m]
%       x2 = zs_dot  sprung mass velocity                             [m/s]
%       x3 = zu      unsprung mass displacement from equilibrium      [m]
%       x4 = zu_dot  unsprung mass velocity                           [m/s]
%
%   CONTINUOUS MODEL:  x_dot = A*x + B*u + E*zr
%       u   actuator force  [N]   (controlled input)
%       zr  road displacement [m] (disturbance, never commanded)
%
%   RETURNED STRUCT (contract - do not rename fields):
%       plant.A         4x4   state matrix
%       plant.B         4x1   control input matrix
%       plant.E         4x1   road disturbance matrix
%       plant.Ca        1x4   body acceleration: accel = Ca*x + Da*u
%       plant.Da        1x1
%       plant.C_travel  1x4   suspension travel: y = C_travel*x
%       plant.D_travel  1x1   (zero)
%       plant.C_tyre    1x4   dynamic tyre load: dFt = C_tyre*x + D_tyre*zr
%       plant.D_tyre    1x1   (equal to p.kt)
%       plant.static_load  scalar (p.ms+p.mu)*p.g
%       plant.x0        4x1   zero vector (deviations from equilibrium)
%
%   Do NOT differentiate the state numerically to obtain body acceleration:
%   use Ca and Da. Body acceleration is also what the LQR cost penalises, and
%   there it creates the state-input cross term (docs/WORKPLAN.md 3.2).
%
%   VALIDATION TARGETS (check them here or in a validation script):
%       body mode  ~1.12 Hz, zeta ~0.20   (uncoupled estimate 1.16 Hz)
%       wheel mode ~9.26 Hz, zeta ~0.15   (uncoupled estimate 9.33 Hz)
%       force-to-travel zeros at ~3.7 Hz
%   See plant/README.md.
%
%   Owner: Person 1. Status: TODO - week 1 deliverable, due at the 6 Dec gate.
%   Reference: docs/WORKPLAN.md sections 2.2-2.5.

error('build_plant:TODO', ...
    ['Not implemented yet. Owner: Person 1. ', ...
     'Implement A, B, E and the output matrices from docs/WORKPLAN.md section 2.3.']);
end
