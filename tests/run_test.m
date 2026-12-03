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
%   SIMULATION: fixed-step RK4 at p.sim.dt, zero initial state, road
%   interpolated onto the integration grid. Every controller sees the same
%   plant, road, initial conditions and settings - that is what makes the
%   comparison fair.
%
%   LOG struct (contract; the comparison and every table depend on it):
%       log.t                Nx1   time [s]
%       log.road             Nx1   road displacement zr [m]
%       log.x                4xN   states [zs; zs_dot; zu; zu_dot]
%       log.accel            Nx1   body acceleration [m/s^2] (Ca*x + Da*u)
%       log.travel           Nx1   suspension travel zs - zu [m]
%       log.tyre_deflection  Nx1   zr - zu [m]
%       log.force_requested  Nx1   actuator force before the limit [N]
%       log.force_applied    Nx1   actuator force after the limit [N]
%       log.meta             struct: controller, test, seed, tag,
%                            params_hash, matlab_version
%
%   Owner: Person 5 (test-bench owner). Status: TODO - week 1 deliverable,
%   interface agreed at the 6 Dec gate. Announce any change to this struct:
%   everyone re-runs when it changes.
%
%   Reference: docs/WORKPLAN.md sections 2.4, 6, 7.

error('run_test:TODO', ...
    'Not implemented yet. Owner: Person 5. Log struct contract in the file header.');
end
