function ctrl = mpc_design(p, w)
%MPC_DESIGN Constrained MPC with the same cost as the LQR.
%
%   ctrl = mpc_design(p)     shared group cost from weights(p) (params.m, p.cost)
%   ctrl = mpc_design(p, w)  use the cost w (Q, R, N)
%
%   Dual-mode MPC: Nc free moves, then the LQR law u = -Kx up to Np, terminal
%   cost P from the discrete Riccati equation. Without active constraints this gives exactly u = -Kx.
%   The force limit is hard on the Nc free moves, which include the applied
%   one. The predicted LQR tail (k = Nc..Np-1) respects it only up to the
%   travel slack. Travel limit is soft (the road is not known to the MPC, so
%   a hard travel limit can make the QP infeasible). Tyre contact is
%   soft too: total tyre load >= p.mpc.tyre_min_fraction of the static load
%   in the prediction (p.mpc.tyre_min_fraction, NaN = off). Road velocity is
%   an unmeasured disturbance, full state measured. QP solved online with
%   mpcActiveSetSolver, quadprog or the base MATLAB fallback in mpc_step.m.

if nargin < 1 || isempty(p), p = params(); end
pl = build_plant(p);

src = 'weights.m';
if nargin < 2 || isempty(w)
    w = weights(p);
else
    src = 'user cost';
end
Q = w.Q;  R = w.R;
N = zeros(4, 1);
if isfield(w, 'N') && ~isempty(w.N), N = w.N; end

Ts = p.mpc.Ts;  Np = p.mpc.Np;  Nc = p.mpc.Nc;
umax = p.force_max;  tmax = p.travel_max;
% Honour explicit MPC-only limit overrides from earlier scripts.
if isfield(p.mpc, 'force_max'), umax = p.mpc.force_max; end
if isfield(p.mpc, 'travel_max'), tmax = p.mpc.travel_max; end
validateattributes(umax, {'numeric'}, {'scalar','finite','positive'});
validateattributes(tmax, {'numeric'}, {'scalar','finite','positive'});
validateattributes(Np, {'numeric'}, {'scalar','positive','integer'});
validateattributes(Nc, {'numeric'}, {'scalar','positive','integer','<=',Np});

% discrete plant + discrete LQR (same cost, rectangle rule)
w.N = N;
terminal = lqr_design(p, w);
Ad = terminal.Ad;  Bd = terminal.Bd;
Qd = terminal.Qd;  Rd = terminal.Rd;  Nd = terminal.Nd;
K = terminal.K;  P = terminal.P;
Acl = Ad - Bd*K;

% prediction x_k = Mx(:,:,k+1)*x0 + Mu(:,:,k+1)*U
Mx = zeros(4, 4, Np+1);  Mu = zeros(4, Nc, Np+1);
Mx(:,:,1) = eye(4);
for k = 1:Np
    if k <= Nc
        Mx(:,:,k+1) = Ad*Mx(:,:,k);
        Mu(:,:,k+1) = Ad*Mu(:,:,k);
        Mu(:,k,k+1) = Mu(:,k,k+1) + Bd;
    else
        Mx(:,:,k+1) = Acl*Mx(:,:,k);
        Mu(:,:,k+1) = Acl*Mu(:,:,k);
    end
end

% cost J = U'*Hq*U + 2*x0'*Fq'*U + const
Hq = zeros(Nc);  Fq = zeros(Nc, 4);
for k = 0:Nc-1
    Ak = Mx(:,:,k+1);  Bk = Mu(:,:,k+1);
    E = zeros(1, Nc);  E(k+1) = 1;
    Hq = Hq + Bk'*Qd*Bk + E'*Rd*E + Bk'*Nd*E + E'*Nd'*Bk;
    Fq = Fq + Bk'*Qd*Ak + E'*Nd'*Ak;
end
Hq = Hq + Mu(:,:,Nc+1)'*P*Mu(:,:,Nc+1);
Fq = Fq + Mu(:,:,Nc+1)'*P*Mx(:,:,Nc+1);
Hq = (Hq + Hq')/2;

Kfree = Hq\Fq;
Kunc = Kfree(1,:);          % should be = K

% tyre contact: total load = static - kt*x3 (from the plant equations: the
% tyre pushes the wheel with -kt*x3). Keep it above a fraction of the static
% load in the prediction. The margin covers the road, which the MPC does not
% see (constraint tightening). NaN switches the constraint off.
tyreFrac = p.mpc.tyre_min_fraction;         % params.m (0.60)
useTyre = ~isempty(tyreFrac) && ~isnan(tyreFrac);
if useTyre
    validateattributes(tyreFrac, {'numeric'}, {'scalar','nonnegative','<',1});
end
dynMax = (1 - tyreFrac)*pl.static_load;     % allowed kt*x3 [N]

% QP in z = [U/umax; eps_travel; eps_tyre],  G*z <= w0 + W*x
F = 2*umax*Fq;
rho = 1e3*P(1,1)*tmax^2;    % slack penalty, big compared to the travel cost
H = blkdiag(2*umax^2*Hq, 2*rho, 2*rho);
nz = Nc + 2;

G = [eye(Nc) zeros(Nc,2); -eye(Nc) zeros(Nc,2); zeros(2,Nc) -eye(2)];
w0 = [ones(2*Nc,1); 0; 0];
W = zeros(2*Nc+2, 4);
for k = 1:Np                                   % |x1| <= tmax*(1+eps_travel)
    a = pl.C_travel*Mx(:,:,k+1)/tmax;
    b = umax*pl.C_travel*Mu(:,:,k+1)/tmax;
    G = [G; b -1 0; -b -1 0];  w0 = [w0; 1; 1];  W = [W; -a; a];
    if useTyre                                 % kt*x3 <= dynMax*(1+eps_tyre)
        a = pl.C_tyre*Mx(:,:,k+1)/dynMax;
        b = umax*pl.C_tyre*Mu(:,:,k+1)/dynMax;
        G = [G; b 0 -1];  w0 = [w0; 1];  W = [W; -a];
    end
end
for k = Nc:Np-1                                % LQR tail: soft force limit, shares the travel slack
    a = -K*Mx(:,:,k+1)/umax;
    b = -K*Mu(:,:,k+1);
    G = [G; b -1 0; -b -1 0];  w0 = [w0; 1; 1];  W = [W; -a; a];
end

if exist('mpcActiveSetSolver', 'file')
    solver = 'mpcActiveSetSolver';
    opt = mpcActiveSetOptions;  opt.MaxIterations = 200;
elseif exist('quadprog', 'file')
    solver = 'quadprog';
    opt = optimoptions('quadprog', 'Display', 'off');
else
    solver = 'mpc_base_qp';
    opt = [];
end

ctrl.name = 'MPC';
ctrl.type = 'mpc';
ctrl.Ts = Ts;  ctrl.Np = Np;  ctrl.Nc = Nc;
ctrl.mpcobj = [];
ctrl.solver = solver;
ctrl.Q = Q;  ctrl.R = R;  ctrl.N = N;
ctrl.Qd = Qd;  ctrl.Rd = Rd;  ctrl.Nd = Nd;
ctrl.Ad = Ad;  ctrl.Bd = Bd;  ctrl.K = K;  ctrl.P = P;
ctrl.constraints = struct('force_max', umax, 'travel_max', tmax, 'travel_soft', true, ...
    'tyre_min_fraction', tyreFrac, 'tyre_soft', useTyre);
ctrl.linear = struct('K', Kunc);
ctrl.qp = struct('H', H, 'F', F, 'fEps', [rho; rho], 'G', G, 'w0', w0, 'W', W, ...
    'opt', opt, 'nz', nz, 'uScale', umax);
ctrl.plant = pl;
ctrl.parameters = p;

ctrl.evidence.weights_source = src;
ctrl.evidence.lqr_equivalence_gain_error = norm(Kunc - K)/norm(K);
ctrl.evidence.closed_loop_poles_discrete = eig(Acl);
ctrl.evidence.closed_loop_stable = all(abs(eig(Acl)) < 1);
ctrl.evidence.n_constraints = size(G, 1);
end
