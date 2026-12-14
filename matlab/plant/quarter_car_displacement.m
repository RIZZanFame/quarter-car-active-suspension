function out = quarter_car_displacement(p)
%QUARTER_CAR_DISPLACEMENT Quarter car in the absolute-displacement form (cross-check).
%
%   out = quarter_car_displacement(p) returns the two-degree-of-freedom
%   quarter car with the MathWorks / earlier-draft state vector
%
%       x_MW = [zs;  zs_dot;  zu;  zu_dot]        (absolute displacements)
%
%   driven by the actuator force Fa and by the road DISPLACEMENT zr:
%
%       x_dot = A*x + B*Fa + E*zr
%
%   This is NOT the primary model of the repository. The official brief
%   prescribes Rajamani's relative-state form with the road VELOCITY as the
%   disturbance, and that is what matlab/plant/build_plant.m returns (DECISIONS.md
%   D14). This function exists only as the validation cross-check required by
%   matlab/plant/README.md: the two formulations describe the same plant and must
%   agree on the poles and on the force-to-travel transfer function. Use
%   matlab/plant/validate_plant.m to run the comparison.
%
%   RETURNED STRUCT
%       out.A            4x4  state matrix
%       out.B            4x1  actuator-force input matrix
%       out.E            4x1  road-displacement input matrix
%       out.C            3x4  output matrix (travel, zs_ddot, dyn. tyre load)
%       out.D            3x2  feedthrough matrix
%       out.state_names  1x4 cell
%       out.sys          ss object (inputs {'Fa','zr'}, outputs
%                        {'travel','zs_ddot','dFt'}) when the Control System
%                        Toolbox is installed; [] otherwise. The matrices above
%                        are always returned, so the cross-check runs on a
%                        bare MATLAB installation too (see D20).
%
%   DIFFERENCE FROM THE EARLIER DRAFT (model1.m, 29 October 2026)
%   The draft built the dynamic tyre load as
%       C(3,:) = [0 0 -kt 0],  D(3,:) = [0 kt]
%   which evaluates to -kt*(zu - zr), the increment in tyre compression. That
%   sign was physically valid. The output here uses the opposite convention,
%       dFt = kt*(zu - zr) = kt*x3,
%   i.e. C(3,:) = [0 0 kt 0] and D(3,:) = [0 -kt], to match the Rajamani
%   tyre state x3. It is positive when the tyre extends and unloads, so the
%   total contact load is static_load - dFt. The state matrices of the
%   draft are otherwise unchanged, and they are identical to the matrices that
%   the report derives in the displacement notation (report section 3.1.3,
%   equations (18)-(21)).
%
%   Owner: Person 1. Reference: matlab/plant/README.md ("Equivalence with the
%   displacement formulation"); docs/DECISIONS.md D14.

% --- parameters -----------------------------------------------------------
required = {'ms', 'mu', 'ks', 'bs', 'kt'};
for k = 1:numel(required)
    if ~isfield(p, required{k})
        error('quarter_car_displacement:MissingParam', ...
            'params() must define p.%s (see params.m).', required{k});
    end
end
ms = p.ms;
mu = p.mu;
ks = p.ks;
bs = p.bs;
kt = p.kt;

% --- state matrix ---------------------------------------------------------
%   zs_ddot = (-ks(zs-zu) - bs(zs_dot-zu_dot) + Fa) / ms
%   zu_ddot = ( ks(zs-zu) + bs(zs_dot-zu_dot) - kt(zu-zr) - Fa) / mu
A = zeros(4, 4);
A(1, :) = [      0,       1,       0,       0];
A(2, :) = [-ks/ms, -bs/ms,  ks/ms,  bs/ms];
A(3, :) = [      0,       0,       0,       1];
A(4, :) = [ ks/mu,  bs/mu, -(ks+kt)/mu, -bs/mu];

% --- inputs: actuator force (B) and road DISPLACEMENT (E) -----------------
B = [0; 1/ms; 0; -1/mu];
E = [0; 0; 0; kt/mu];

% --- outputs --------------------------------------------------------------
%   travel       = zs - zu
%   body accel   = zs_ddot (Ca and Da, never a numerical derivative)
%   dynamic load = kt*(zu - zr), positive when the tyre unloads
C = [1, 0, -1, 0
     A(2, :)
     0, 0, kt, 0];
D = [0,   0
     1/ms, 0
     0,  -kt];

% --- pack ----------------------------------------------------------------
out.A = A;
out.B = B;
out.E = E;
out.C = C;
out.D = D;
out.state_names = {'zs', 'zs_dot', 'zu', 'zu_dot'};

% The ss object needs the Control System Toolbox; the matrices do not.
if exist('ss', 'file') == 2
    out.sys = ss(A, [B E], C, D);
    out.sys.InputName  = {'Fa', 'zr'};
    out.sys.OutputName = {'travel', 'zs_ddot', 'dFt'};
else
    out.sys = [];
end
end
