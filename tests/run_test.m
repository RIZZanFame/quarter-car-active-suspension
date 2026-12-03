function log = run_test(ctrl, road, p, opts)
%RUN_TEST One closed-loop simulation, identical interface for all controllers.
%
%   log = run_test(ctrl, road, p) simulates the plant under the controller
%   ctrl on the road profile road, with the settings in p.
%
%   log = run_test(ctrl, road, p, opts) allows overrides. opts may contain:
%       .saturation    logical, default true  - apply the p.force_max limit
%       .travel_limit  logical, default false - enforce the travel envelope
%                      in the loop (the envelope is a *measurement* for
%                      PID/LQR; the MPC receives it as a design constraint)
%       .tag           char, stored in log.meta.tag
%
%   SIMULATION: the plant is x_dot = A*x + B*u + L*zr_dot, so the disturbance
%   is the road VELOCITY road.zr_dot. Use fixed-step RK4 at p.sim.dt, zero
%   initial state, and interpolate the road signals onto the integration
%   grid. Every controller sees the same plant, road, initial conditions and
%   settings - that is what makes the comparison fair.
%
%   LOG struct (contract; the comparison and every table depend on it):
%       log.t                Nx1   time [s]
%       log.road             Nx1   road displacement zr [m]
%       log.road_velocity    Nx1   road velocity zr_dot [m/s] (plant input)
%       log.x                4xN   states [zs-zu; zs_dot; zu-zr; zu_dot]
%       log.accel            Nx1   body acceleration [m/s^2] (Ca*x + Da*u)
%       log.travel           Nx1   suspension travel zs - zu = x1 [m]
%       log.tyre_deflection  Nx1   zu - zr = x3 [m]
%       log.force_requested  Nx1   actuator force before the limit [N]
%       log.force_applied    Nx1   actuator force after the limit [N]
%       log.meta             struct: controller, test, seed, tag,
%                            params_hash, matlab_version
%
%   The absolute displacements are recovered from the states as
%   zs = x1 + x3 + zr and zu = x3 + zr (useful for plots only).
%
%   Owner: Person 5 (test-bench owner). Status: TODO - week 1 deliverable,
%   interface agreed at the 6 Dec gate. Announce any change to this struct:
%   everyone re-runs when it changes.
%
%   Reference: docs/WORKPLAN.md sections 2.3-2.4, 6, 7.

error('run_test:TODO', ...
    'Not implemented yet. Owner: Person 5. Log struct contract in the file header.');
end
