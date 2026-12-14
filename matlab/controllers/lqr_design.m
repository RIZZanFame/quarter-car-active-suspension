function ctrl = lqr_design(p, w)
%LQR_DESIGN Discrete full-state feedback for the active quarter car.
%
%   ctrl = lqr_design(p) uses the shared default cost from weights(p).
%   ctrl = lqr_design(p, w) uses a tuned cost returned by weights.
%   Pass the same w to mpc_design(p, w) when comparing the controllers.
%   This function runs in base MATLAB without Control System Toolbox.
%
%   The controller requests u = -K*x. The simulation applies the force
%   limit. Closed-loop poles describe the unsaturated linear system.

if nargin < 2 || isempty(w)
    w = weights(p);
end

plant = build_plant(p);
Ts = p.mpc.Ts;
numStates = size(plant.A, 1);
% Exact zero-order hold for the single actuator input.
discrete = expm(Ts * [plant.A, plant.B; zeros(1, numStates + 1)]);
Ad = discrete(1:numStates, 1:numStates);
Bd = discrete(1:numStates, end);

% Match the MPC discretisation and its rectangle-rule stage cost.
Qd = Ts * w.Q;
Rd = Ts * w.R;
Nd = Ts * w.N;
controllability = zeros(numStates);
controllability(:, 1) = Bd;
for j = 2:numStates
    controllability(:, j) = Ad * controllability(:, j-1);
end
controllabilityRank = rank(controllability);
[K, P] = solve_riccati(Ad, Bd, Qd, Rd, Nd);
poles = eig(Ad - Bd * K);
closedLoopStable = all(abs(poles) < 1);
if ~closedLoopStable
    error('lqr_design:UnstableSolution', ...
        'The Riccati solution did not yield stable closed-loop poles.');
end

ctrl.name = 'LQR';
ctrl.type = 'lqr';
ctrl.K = K;
ctrl.P = P;
ctrl.poles = poles;
ctrl.Q = w.Q;
ctrl.R = w.R;
ctrl.N = w.N;
ctrl.Qd = Qd;
ctrl.Rd = Rd;
ctrl.Nd = Nd;
ctrl.Ts = Ts;
ctrl.Ad = Ad;
ctrl.Bd = Bd;
ctrl.constraints = struct('force_max', p.force_max, 'travel_max', p.travel_max);
ctrl.plant = plant;
ctrl.parameters = p;
ctrl.evidence.controllability_rank = controllabilityRank;
ctrl.evidence.controllable = controllabilityRank == numStates;
ctrl.evidence.closed_loop_stable = closedLoopStable;
if isfield(w, 'normalisation')
    ctrl.evidence.normalisation = w.normalisation;
end
ctrl.evidence.sensors = ['The simulation supplies all four states. ', ...
    'A real vehicle would need a travel sensor and state estimates ', ...
    'from available measurements such as body and wheel acceleration.'];
end

function [K, P] = solve_riccati(A, B, Q, R, N)
% Extend the finite-horizon solution until its cost matrix converges.
% Keep the state/input cross term N when computing the feedback gain.
P = zeros(size(A));
for iteration = 1:10000
    cross = B' * P * A + N';
    K = (R + B' * P * B) \ cross;
    nextP = Q + A' * P * A - cross' * K;
    nextP = (nextP + nextP') / 2;
    if norm(nextP - P, 'fro') <= 1e-12 * max(norm(nextP, 'fro'), realmin)
        P = nextP;
        K = (R + B' * P * B) \ (B' * P * A + N');
        return
    end
    P = nextP;
end
error('lqr_design:RiccatiDidNotConverge', ...
    'The discrete Riccati iteration did not converge for these weights.');
end
