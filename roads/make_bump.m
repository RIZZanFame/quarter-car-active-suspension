function road = make_bump(p, opts)
%MAKE_BUMP Raised-cosine bump, per the comparison protocol.
%
%   road = make_bump(p) builds the standard single bump:
%       height  p.bump.height  (0.05 m)
%       length  p.bump.length  (0.25 s)
%       start   p.bump.start   (1 s)
%       window  p.sim.bump.T   (10 s), sampled at p.sim.dt
%
%   road = make_bump(p, opts) allows overrides. opts may contain:
%       .height  bump height [m]
%       .length  bump duration [s]
%       .start   bump start time [s]
%       .T       simulation window [s]
%
%   RETURNS struct:
%       road.t       Nx1 time vector [s]
%       road.zr      Nx1 road displacement [m]
%       road.zr_dot  Nx1 road velocity [m/s]  <-- this drives the plant
%       road.meta    struct: type, height, length, start, T
%
%   Shape: half-cosine, zr = h/2 * (1 - cos(2*pi*(t-t0)/L)) on [t0, t0+L],
%   zero elsewhere. The analytic velocity is
%       zr_dot = h/2 * (2*pi/L) * sin(2*pi*(t-t0)/L) on the same window.
%   Smooth start and end, so it excites the body mode without a step.
%
%   The plant input is the road VELOCITY (see plant/build_plant.m); returning
%   both signals keeps the test bench simple and lets it log the displacement.
%
%   Owner: Person 5. Status: TODO - week 1 deliverable (6 Dec gate).
%   Reference: docs/WORKPLAN.md section 6 (single bump).

error('make_bump:TODO', ...
    'Not implemented yet. Owner: Person 5. See docs/WORKPLAN.md section 6.');
end
