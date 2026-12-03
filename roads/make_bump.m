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
%       road.t      Nx1 time vector [s]
%       road.zr     Nx1 road displacement [m]
%       road.meta   struct: type, height, length, start, T
%
%   Shape: half-cosine, zr = h/2 * (1 - cos(2*pi*(t-t0)/L)) for t in
%   [t0, t0+L], zero elsewhere. Smooth start and end, so it excites the
%   body mode without a step discontinuity.
%
%   Owner: Person 5. Status: TODO - week 1 deliverable (6 Dec gate).
%   Reference: docs/WORKPLAN.md section 6 (single bump).

error('make_bump:TODO', ...
    'Not implemented yet. Owner: Person 5. See docs/WORKPLAN.md section 6.');
end
