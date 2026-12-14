function res = validate_plant(p, tol)
%VALIDATE_PLANT Check the quarter-car plant against the targets in matlab/plant/README.md.
%
%   res = validate_plant()          uses params() and a 2 % tolerance
%   res = validate_plant(p)         different parameter struct
%   res = validate_plant(p, tol)    different relative tolerance (default 0.02)
%
%   The script implements the validation table of matlab/plant/README.md:
%
%       body mode (body bounce)   ~1.10 Hz, damping ratio ~0.32
%       wheel mode (wheel hop)    ~11.5 Hz, damping ratio ~0.28
%       force-to-travel zero      ~3.75 Hz
%       Rajamani form vs displacement form
%                                 same poles, same transfer functions
%
%   It prints one line per check and returns a struct res with the measured
%   values, the targets, the relative errors and the pass flags. res.pass is
%   true only if every check passes, so the script can be used as a gate:
%
%       res = validate_plant();
%       assert(res.pass, 'Plant validation failed - see the printed table.');
%
%   DEPENDENCIES: base MATLAB only. Poles come from eig, the frequency
%   responses from (jw*I - A)\B, and the transmission zeros from the
%   generalised eigenvalue problem of the system pencil, so no Control System
%   Toolbox is required (docs/DECISIONS.md D20). If the toolbox is installed,
%   eig/ss/tzero are of course still valid cross-checks.
%
%   Record the measured values in docs/MEETINGS.md at the 6 December gate and
%   quote them in report section 2.3.
%
%   Owner: Person 1. Reference: matlab/plant/README.md; docs/DECISIONS.md D14, D20.

if nargin < 1 || isempty(p)
    p = params();
end
if nargin < 2 || isempty(tol)
    tol = 0.02;
end

plant = build_plant(p);
dform = quarter_car_displacement(p);
n     = size(plant.A, 1);

% -------------------------------------------------------------------------
% 1-2. The two modes of the fourth-order plant
% -------------------------------------------------------------------------
poles = eig(plant.A);
poles = poles(imag(poles) > 0);         % one pole per conjugate pair
if numel(poles) ~= 2
    error('validate_plant:UnexpectedPoles', ...
        'Expected two complex-conjugate pairs, found %d poles with Im > 0.', numel(poles));
end
[~, order] = sort(abs(poles));          % body mode first, wheel mode second
poles = poles(order);

f_mode = abs(poles) / (2*pi);           % Hz
z_mode = -real(poles) ./ abs(poles);    % damping ratio

target_f    = [1.10; 11.50];            % Hz  (model1 values, 13 Dec)
target_zeta = [0.319; 0.281];

err_f    = abs(f_mode(:) - target_f) ./ target_f;
err_zeta = abs(z_mode(:) - target_zeta) ./ target_zeta;

% -------------------------------------------------------------------------
% 3. Zeros of the actuator-force-to-travel transfer function
% -------------------------------------------------------------------------
%   Transmission zeros of (A, B, C_travel, 0) are the finite generalised
%   eigenvalues of the pencil ([A B; C 0], diag(1,...,1,0)).
pencil = [plant.A, plant.B; plant.C_travel, plant.D_travel];
selector = diag([ones(1, n), 0]);
z_all = eig(pencil, selector);
z_travel = z_all(isfinite(z_all) & abs(z_all) > 0);
if isempty(z_travel)
    error('validate_plant:NoZeros', ...
        'No non-zero zeros found in the force-to-travel channel.');
end
f_zero = min(abs(z_travel)) / (2*pi);
target_zero = 3.75;
err_zero = abs(f_zero - target_zero) / target_zero;

% -------------------------------------------------------------------------
% 4. Rajamani form against the displacement form
% -------------------------------------------------------------------------
% 4a. Same poles (the two representations are related by a change of state).
rel_poles = sort(eig(plant.A));
abs_poles = sort(eig(dform.A));
err_poles = norm(rel_poles - abs_poles) / norm(rel_poles);

% 4b. Same actuator-force-to-travel transfer function.
w = logspace(-1, 3, 400)';                      % rad/s, 0.16 Hz to 159 Hz
H_rel = freq_response(plant.A, plant.B, plant.C_travel, plant.D_travel, w);
H_abs = freq_response(dform.A, dform.B, dform.C(1, :), dform.D(1, 1), w);
err_force_tf = max(abs(H_rel - H_abs)) / max(abs(H_rel));

% 4c. Same road-to-travel response. The displacement form is driven by zr,
%     the Rajamani form by zr_dot, so multiply by s = jw before comparing.
H_vel      = freq_response(plant.A, plant.L, plant.C_travel, plant.D_travel, w);
H_road_rel = H_vel .* (1j * w);
H_road_abs = freq_response(dform.A, dform.E, dform.C(1, :), dform.D(1, 2), w);
err_road_tf = max(abs(H_road_rel - H_road_abs)) / max(abs(H_road_abs));

% -------------------------------------------------------------------------
% Report
% -------------------------------------------------------------------------
pass_f    = err_f    <= tol;
pass_zeta = err_zeta <= tol;
pass_zero = err_zero <= tol;
% The equivalence checks are exact mathematics: use a tight tolerance.
eq_tol       = 1e-9;
pass_poles   = err_poles    <= eq_tol;
pass_force   = err_force_tf <= eq_tol;
pass_road    = err_road_tf  <= eq_tol;
pass_all     = all(pass_f) && all(pass_zeta) && all(pass_zero) ...
               && pass_poles && pass_force && pass_road;

fprintf('\nPlant validation (params.m version %s)\n', p.version);
fprintf('%s\n', repmat('-', 1, 96));
fprintf('%-34s %12s %12s %12s  %s\n', 'check', 'measured', 'target', 'error', 'result');
fprintf('%s\n', repmat('-', 1, 96));

name  = {'body mode frequency [Hz]', 'body mode damping ratio [-]', ...
         'wheel mode frequency [Hz]', 'wheel mode damping ratio [-]', ...
         'force-to-travel zero [Hz]'};
meas  = [f_mode(1), z_mode(1), f_mode(2), z_mode(2), f_zero];
targ  = [target_f(1), target_zeta(1), target_f(2), target_zeta(2), target_zero];
errs  = [err_f(1), err_zeta(1), err_f(2), err_zeta(2), err_zero];
oks   = [pass_f(1), pass_zeta(1), pass_f(2), pass_zeta(2), pass_zero];

for k = 1:numel(name)
    fprintf('%-34s %12.4f %12.4f %11.2f %%  %s\n', ...
        name{k}, meas(k), targ(k), 100*errs(k), tf2str(oks(k)));
end
fprintf('%s\n', repmat('-', 1, 96));
fprintf('%-34s %12.3e %12s %11.2f %%  %s\n', ...
    'poles: Rajamani vs displacement', err_poles, '-', 100*err_poles, tf2str(pass_poles));
fprintf('%-34s %12.3e %12s %11.2f %%  %s\n', ...
    'force-to-travel TF, max rel. err.', err_force_tf, '-', 100*err_force_tf, tf2str(pass_force));
fprintf('%-34s %12.3e %12s %11.2f %%  %s\n', ...
    'road-to-travel TF, max rel. err.', err_road_tf, '-', 100*err_road_tf, tf2str(pass_road));
fprintf('%s\n', repmat('-', 1, 96));
if pass_all
    fprintf('RESULT: PASS (%.1f %% tolerance on the modal targets)\n\n', 100*tol);
else
    fprintf('RESULT: FAIL - see the rows marked [FAIL] above\n\n');
end

% -------------------------------------------------------------------------
% Return
% -------------------------------------------------------------------------
res.f_mode       = f_mode;
res.z_mode       = z_mode;
res.f_zero       = f_zero;
res.target_f     = target_f;
res.target_zeta  = target_zeta;
res.target_zero  = target_zero;
res.err_f        = err_f;
res.err_zeta     = err_zeta;
res.err_zero     = err_zero;
res.err_poles    = err_poles;
res.err_force_tf = err_force_tf;
res.err_road_tf  = err_road_tf;
res.tol          = tol;
res.pass         = pass_all;
res.poles        = poles;
res.plant        = plant;
res.displacement = dform;
end

% -------------------------------------------------------------------------
function H = freq_response(A, B, C, D, w)
%FREQ_RESPONSE C*(jw*I - A)\B + D for every frequency in w (base MATLAB).
n = size(A, 1);
I = eye(n);
H = zeros(numel(w), 1);
for k = 1:numel(w)
    s = 1j * w(k);
    H(k) = C * ((s * I - A) \ B) + D;
end
end

% -------------------------------------------------------------------------
function s = tf2str(ok)
if ok
    s = 'pass';
else
    s = '[FAIL]';
end
end
