function w = weights(p, varargin)
%WEIGHTS Normalised quarter-car cost shared by LQR and MPC.
%
%   w = weights(p) reproduces the provisional Bryson cost in mpc_design.m.
%   w = weights(p, 'Comfort', 2, 'Force', 4) changes the named multipliers.
%   Comfort, Travel and Tyre must be nonnegative; Force must be positive.
%   All multipliers default to 1. The physical limits come from params.m.
%
%   State order: x = [zs-zu; zs_dot; zu-zr; zu_dot].
%   Stage cost: x'*Q*x + 2*x'*N*u + u'*R*u, with u the actuator force.

parser = inputParser;
parser.FunctionName = mfilename;
parser.PartialMatching = false;
isNonnegative = @(v) isnumeric(v) && isreal(v) && isscalar(v) && ...
    isfinite(v) && v >= 0;
addParameter(parser, 'Comfort', 1, isNonnegative);
addParameter(parser, 'Travel', 1, isNonnegative);
addParameter(parser, 'Tyre', 1, isNonnegative);
addParameter(parser, 'Force', 1, @(v) isNonnegative(v) && v > 0);
parse(parser, varargin{:});
multipliers = parser.Results;

plant = build_plant(p);
scale.travel = p.travel_max;                         % m
scale.tyre_deflection = 0.30 * plant.static_load / p.kt; % m
scale.body_acceleration = 1;                         % m/s^2
scale.force = p.force_max;                           % N

% Travel (x1) and tyre deflection (x3) are states. Body acceleration is
% Ca*x + Da*u, so squaring it contributes to Q, R and the cross term N.
Qstate = diag([multipliers.Travel / scale.travel^2, 0, ...
    multipliers.Tyre / scale.tyre_deflection^2, 0]);
Rforce = multipliers.Force / scale.force^2;
qAccel = multipliers.Comfort / scale.body_acceleration^2;

w.Q = Qstate + qAccel * (plant.Ca' * plant.Ca);
w.R = Rforce + qAccel * plant.Da^2;
w.N = qAccel * plant.Ca' * plant.Da;
w.normalisation = scale;
w.multipliers = multipliers;
w.rationale = ['The Bryson scales are the travel envelope, 30% of static ', ...
    'tyre load converted to deflection, 1 m/s^2 body acceleration and the ', ...
    'actuator force limit. Relative priorities are set by the four ', ...
    'multipliers, and the same cost is used for LQR and MPC.'];
end
