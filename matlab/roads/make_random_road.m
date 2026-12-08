function road = make_random_road(p, seed, opts)
%MAKE_RANDOM_ROAD Fixed-seed band-limited random road.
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
%   contain: .T, .rms, .bandwidth, .speed.
%
%   SEED POLICY (frozen, docs/DECISIONS.md D07):
%       design/tuning  ->  p.road.seed_tuning
%       evaluation     ->  p.road.seed_eval
%   Never tune a controller on the evaluation seed. The seed must be stored
%   in road.meta and carried into every log (log.meta.seed).
%
%   RETURNS struct:
%       road.t       Nx1 time vector [s]
%       road.zr      Nx1 road displacement [m]
%       road.zr_dot  Nx1 road velocity [m/s]  <-- this drives the plant
%       road.meta    struct: type, seed, T, rms, bandwidth, speed
%
%   Implementation note: generate the band-limited displacement profile with
%   a fixed seed, then obtain zr_dot analytically from the chosen spectrum
%   (preferred) or with a central difference on the sampled signal. Document
%   the generator so the road is bit-reproducible across machines and MATLAB
%   versions.
%
%   Owner: Person 5. Status: TODO - week 1 deliverable (6 Dec gate).
%   Reference: docs/WORKPLAN.md section 6 (irregular road).

error('make_random_road:TODO', ...
    'Not implemented yet. Owner: Person 5. See docs/WORKPLAN.md section 6.');
end
