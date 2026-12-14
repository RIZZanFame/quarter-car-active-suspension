function road = make_random_road(p, seed, opts)
%MAKE_RANDOM_ROAD Fixed-seed band-limited random road, optional random bumps.
%
%   road = make_random_road(p, seed) builds the irregular road used for the
%   comparison:
%       duration   p.sim.road.T     (30 s)
%       RMS        p.road.rms       (0.01 m)
%       bandwidth  p.road.bandwidth (0.5-20 Hz)
%       speed      p.road.speed     (20 m/s, used to scale the profile)
%       sampling   p.sim.dt
%
%   road = make_random_road(p, seed, opts) allows overrides. opts may
%   contain: .T, .rms, .bandwidth, .speed, and
%       .bumps        true to add random raised-cosine bumps (default false)
%       .bump_height  [min max] height [m]            (default p.test.road_bump_height)
%       .bump_length  [min max] physical length [m]   (default [3 7], i.e.
%                     0.15-0.35 s at 20 m/s)
%       .bump_gap     [min max] time between bumps [s] (default [3 6])
%
%   SEED POLICY (frozen, docs/DECISIONS.md D07):
%       design/tuning  ->  p.road.seed_tuning
%       evaluation     ->  p.road.seed_eval
%   Never tune a controller on the evaluation seed. The seed is stored in
%   road.meta and must be carried into every log (log.meta.seed).
%
%   RETURNS struct:
%       road.t       Nx1 time vector [s]
%       road.zr      Nx1 road displacement [m]
%       road.zr_dot  Nx1 road velocity [m/s]  <-- this drives the plant
%       road.meta    struct: type, seed, T, rms, bandwidth, speed, bumps
%
%   Generator (bit-reproducible: own RandStream, global rng untouched):
%     - random part: sum of cosines on the frequency grid k/T inside the band,
%       random phases, amplitude proportional to 1/f. This is the shape of
%       ISO 8608 road profiles (displacement PSD ~ n^-2, waviness w = 2): long
%       waves are large, short waves are small. A flat spectrum up to 20 Hz
%       would give road velocities of ~0.7 m/s RMS and lift the wheel even
%       with the passive suspension. Scaled to the target RMS; zr_dot is the
%       analytic derivative.
%     - a 1 s half-cosine fade-in avoids a jump of the road velocity at t = 0
%       (the plant starts at rest); the RMS is set on the part after it.
%     - bumps: raised cosines as in make_bump, from a second stream
%       (seed + 1), so the random part is the same with or without bumps.
%       The first bump starts after the fade-in, the last one ends 2 s
%       before the end of the window.
%   The speed only converts the bump length from metres to seconds; the
%   bandwidth is already given in Hz (time domain).
%
%   Owner: Person 5. Reference: docs/WORKPLAN.md section 6 (irregular road).

if nargin < 3 || isempty(opts), opts = struct(); end
if nargin < 2 || isempty(seed)
    error('make_random_road:seed', 'Give the seed explicitly (p.road.seed_tuning or p.road.seed_eval).');
end

T    = opt_or(opts, 'T',         p.sim.road.T);
rmsT = opt_or(opts, 'rms',       p.road.rms);
band = opt_or(opts, 'bandwidth', p.road.bandwidth);
v    = opt_or(opts, 'speed',     p.road.speed);
dt   = p.sim.dt;
tFade = 1.0;

validateattributes(T, {'numeric'}, {'scalar','finite','>',tFade});
validateattributes(rmsT, {'numeric'}, {'scalar','finite','nonnegative'});
validateattributes(v, {'numeric'}, {'scalar','finite','positive'});
validateattributes(band, {'numeric'}, {'vector','numel',2,'positive','nondecreasing','<',0.5/dt});
t = (0:dt:T)';
f = (1:floor(band(2)*T))'/T;            % grid k/T: whole periods in the window
f = f(f >= band(1) & f <= band(2));

assert(~isempty(f), 'No frequencies in the requested road band.');
rs  = RandStream('mt19937ar', 'Seed', seed);
phi = 2*pi*rand(rs, numel(f), 1);

% sum of cosines, in blocks to keep the memory small
a = 1./f;                               % ISO 8608 shape (waviness 2)
s = zeros(size(t));  sd = zeros(size(t));
blk = 50;
for i = 1:blk:numel(f)
    j  = i:min(i+blk-1, numel(f));
    ph = 2*pi*t*f(j)' + phi(j)';
    s  = s  + cos(ph)*a(j);
    sd = sd - sin(ph)*(2*pi*f(j).*a(j));
end

% fade-in w(t): 0 -> 1 in tFade, zr = w*s, zr_dot = w'*s + w*s'
w = ones(size(t));  wd = zeros(size(t));
in = t < tFade;
w(in)  = 0.5*(1 - cos(pi*t(in)/tFade));
wd(in) = 0.5*pi/tFade*sin(pi*t(in)/tFade);
zr  = w.*s;
zrd = wd.*s + w.*sd;

k = rmsT/rms(zr(~in));                  % RMS after the fade-in = target
zr = k*zr;  zrd = k*zrd;

% optional random bumps
bumps = struct('start', {}, 'height', {}, 'length', {});
if opt_or(opts, 'bumps', false)
    hR = opt_or(opts, 'bump_height', p.test.road_bump_height);
    lR = opt_or(opts, 'bump_length', [3 7]);
    gR = opt_or(opts, 'bump_gap', [3 6]);
    validateattributes(hR, {'numeric'}, {'vector','numel',2,'finite','nonnegative','nondecreasing'});
    validateattributes(lR, {'numeric'}, {'vector','numel',2,'finite','positive','nondecreasing'});
    validateattributes(gR, {'numeric'}, {'vector','numel',2,'finite','nonnegative','nondecreasing'});
    rb = RandStream('mt19937ar', 'Seed', seed + 1);
    t0 = tFade + gR(1)*rand(rb);
    while true
        L = (lR(1) + diff(lR)*rand(rb))/v;     % s
        if t0 + L > T - 2, break; end
        h = hR(1) + diff(hR)*rand(rb);
        on = t >= t0 & t <= t0 + L;
        zr(on)  = zr(on)  + h/2*(1 - cos(2*pi*(t(on) - t0)/L));
        zrd(on) = zrd(on) + h/2*(2*pi/L)*sin(2*pi*(t(on) - t0)/L);
        bumps(end+1) = struct('start', t0, 'height', h, 'length', L); %#ok<AGROW>
        t0 = t0 + L + gR(1) + diff(gR)*rand(rb);
    end
end

road.t = t;
road.zr = zr;
road.zr_dot = zrd;
type = 'random';
if ~isempty(bumps), type = 'random+bumps'; end
road.meta = struct('type', type, 'seed', seed, 'T', T, 'rms', rmsT, ...
    'bandwidth', band, 'speed', v, 'n_components', numel(f), ...
    'spectrum', 'ISO 8608 shape, amplitude ~ 1/f', 'fade_in', tFade, 'bumps', bumps);
end

function val = opt_or(opts, name, default)
if isfield(opts, name) && ~isempty(opts.(name))
    val = opts.(name);
else
    val = default;
end
end
