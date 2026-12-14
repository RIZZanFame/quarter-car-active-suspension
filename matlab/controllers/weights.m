function w = weights(p, varargin)
%WEIGHTS Normalised quarter-car cost shared by LQR and MPC.
%
%   w = weights(p) uses the shared objective in params.m.
%   w = weights(p, 'Comfort', 2, 'Force', 4) changes the named multipliers.
%   Comfort, Travel and Tyre must be nonnegative; Force must be positive.
%   All multipliers default to 1. The physical limits come from params.m.
%
%   State order: x = [zs-zu; zs_dot; zu-zr; zu_dot].
%   Stage cost: x'*Q*x + 2*x'*N*u + u'*R*u, with u the actuator force.

if nargin < 1 || isempty(p), p = params(); end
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
scale.travel = p.cost.travel_scale;
scale.tyre_deflection = p.cost.tyre_scale_fraction * plant.static_load / p.kt;
scale.body_acceleration = p.cost.accel_scale;
scale.force = p.force_max;

% Body acceleration Ca*x + Da*u contributes to Q, R and the cross term N.
k = p.cost.weights(:)' .* [multipliers.Travel, multipliers.Comfort, ...
    multipliers.Tyre, multipliers.Force];
Qstate = diag([k(1)/scale.travel^2, 0, k(3)/scale.tyre_deflection^2, 0]);
Rforce = k(4)/scale.force^2;
qAccel = k(2)/scale.body_acceleration^2;

w.Q = Qstate + qAccel * (plant.Ca' * plant.Ca);
w.R = Rforce + qAccel * plant.Da^2;
w.N = qAccel * plant.Ca' * plant.Da;
w.normalisation = scale;
w.multipliers = multipliers;
w.rationale = ['The default quadratic cost uses the PID tuning weights and ', ...
    'scales in params.m. Multipliers adjust individual terms for sensitivity tests.'];
end
