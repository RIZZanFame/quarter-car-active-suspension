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
%   The plant input is the road VELOCITY (see matlab/plant/build_plant.m); returning
%   both signals keeps the test bench simple and lets it log the displacement.
%
%   Owner: Person 5. Status: implemented (8 Dec 2026).
%   Reference: docs/WORKPLAN.md section 6 (single bump).

if nargin < 2 || isempty(opts)
    opts = struct();
end

h  = opt_or(opts, 'height', p.bump.height);
L  = opt_or(opts, 'length', p.bump.length);
t0 = opt_or(opts, 'start',  p.bump.start);
T  = opt_or(opts, 'T',      p.sim.bump.T);
dt = p.sim.dt;

if L <= 0
    error('make_bump:BadLength', 'The bump duration must be positive (got %g).', L);
end

% --- time base: the same fixed step as every other simulation ------------
n = round(T / dt);
t = (0:n)' * dt;

% --- raised cosine on [t0, t0+L], zero elsewhere -------------------------
%   zr     = h/2 * (1 - cos(w*tau)),  tau = t - t0,  w = 2*pi/L
%   zr_dot = h/2 * w * sin(w*tau)          (analytic derivative)
%   Both are zero at tau = 0 and tau = L: the bump starts and ends smoothly,
%   so it excites the body mode without the step of a rectangular profile.
zr     = zeros(n + 1, 1);
zr_dot = zeros(n + 1, 1);

on  = t >= t0 & t <= t0 + L;
tau = t(on) - t0;
w   = 2 * pi / L;

zr(on)     = h / 2 * (1 - cos(w * tau));
zr_dot(on) = h / 2 * w * sin(w * tau);

% --- pack the contract ----------------------------------------------------
road.t      = t;
road.zr     = zr;
road.zr_dot = zr_dot;
road.meta   = struct( ...
    'type',   'bump_raised_cosine', ...
    'height', h, ...
    'length', L, ...
    'start',  t0, ...
    'T',      T, ...
    'dt',     dt);
end

% -------------------------------------------------------------------------
function v = opt_or(s, name, default)
%OPT_OR Field of the override struct, or the default when absent or empty.
if isfield(s, name) && ~isempty(s.(name))
    v = s.(name);
else
    v = default;
end
end
