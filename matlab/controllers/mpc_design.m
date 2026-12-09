function ctrl = mpc_design(p, w)
%MPC_DESIGN Constrained MPC with the same cost as the LQR.
%
%   ctrl = mpc_design(p)     cost from weights(p), provisional Bryson weights
%                            if weights.m is not ready yet
%   ctrl = mpc_design(p, w)  use the cost w (Q, R, N)
%
%   Dual-mode MPC: Nc free moves, then the LQR law u = -Kx up to Np, terminal
%   cost P from dlqr. Without active constraints this gives exactly u = -Kx.
%   Force limit is hard, travel limit is soft (the road is not known to the
%   MPC, so a hard travel limit can make the QP infeasible). Road velocity is
%   an unmeasured disturbance, full state measured. QP solved online with
%   mpcActiveSetSolver in mpc_step.m.

if nargin < 1 || isempty(p), p = params(); end
pl = build_plant(p);

src = 'weights.m';
if nargin < 2 || isempty(w)
    try
        w = weights(p);
    catch
        w = bryson_weights(p, pl);
        src = 'provisional Bryson weights';
    end
end
Q = w.Q;  R = w.R;
N = zeros(4, 1);
if isfield(w, 'N') && ~isempty(w.N), N = w.N; end

Ts = p.mpc.Ts;  Np = p.mpc.Np;  Nc = p.mpc.Nc;
umax = p.mpc.force_max;  tmax = p.mpc.travel_max;

% discrete plant + discrete LQR (same cost, rectangle rule)
sysd = c2d(ss(pl.A, pl.B, eye(4), 0), Ts, 'zoh');
Ad = sysd.A;  Bd = sysd.B;
Qd = Q*Ts;  Rd = R*Ts;  Nd = N*Ts;
[K, P] = dlqr(Ad, Bd, Qd, Rd, Nd);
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

% QP in z = [U/umax; eps],  G*z <= w0 + W*x
H = blkdiag(2*umax^2*Hq, 0);
F = 2*umax*Fq;
rho = 1e3*P(1,1)*tmax^2;    % slack penalty, big compared to the travel cost
H(end,end) = 2*rho;

G = [eye(Nc) zeros(Nc,1); -eye(Nc) zeros(Nc,1); zeros(1,Nc) -1];
w0 = [ones(2*Nc,1); 0];
W = zeros(2*Nc+1, 4);
for k = 1:Np                                   % |x1| <= tmax*(1+eps)
    a = pl.C_travel*Mx(:,:,k+1)/tmax;
    b = umax*pl.C_travel*Mu(:,:,k+1)/tmax;
    G = [G; b -1; -b -1];  w0 = [w0; 1; 1];  W = [W; -a; a];
end
for k = Nc:Np-1                                % LQR tail inside the force limit
    a = -K*Mx(:,:,k+1)/umax;
    b = -K*Mu(:,:,k+1);
    G = [G; b -1; -b -1];  w0 = [w0; 1; 1];  W = [W; -a; a];
end

if exist('mpcActiveSetSolver', 'file')
    solver = 'mpcActiveSetSolver';
    opt = mpcActiveSetOptions;  opt.MaxIterations = 200;
else
    solver = 'quadprog';
    opt = optimoptions('quadprog', 'Display', 'off');
end

ctrl.name = 'MPC';
ctrl.type = 'mpc';
ctrl.Ts = Ts;  ctrl.Np = Np;  ctrl.Nc = Nc;
ctrl.mpcobj = [];
ctrl.solver = solver;
ctrl.Q = Q;  ctrl.R = R;  ctrl.N = N;
ctrl.Qd = Qd;  ctrl.Rd = Rd;  ctrl.Nd = Nd;
ctrl.Ad = Ad;  ctrl.Bd = Bd;  ctrl.K = K;  ctrl.P = P;
ctrl.constraints = struct('force_max', umax, 'travel_max', tmax, 'travel_soft', true);
ctrl.linear = struct('K', Kunc);
ctrl.qp = struct('H', H, 'F', F, 'fEps', rho, 'G', G, 'w0', w0, 'W', W, ...
    'opt', opt, 'nz', Nc+1, 'uScale', umax);
ctrl.plant = pl;
ctrl.parameters = p;

ctrl.evidence.weights_source = src;
ctrl.evidence.lqr_equivalence_gain_error = norm(Kunc - K)/norm(K);
ctrl.evidence.closed_loop_poles_discrete = eig(Acl);
ctrl.evidence.closed_loop_stable = all(abs(eig(Acl)) < 1);
ctrl.evidence.n_constraints = size(G, 1);
end

function w = bryson_weights(p, pl)
% travel 8 cm, tyre load +-30% of static, body accel 1 m/s^2, force 2 kN
tyreMax = 0.3*pl.static_load/p.kt;
qa = 1;
w.Q = diag([1/p.travel_max^2, 0, 1/tyreMax^2, 0]) + qa*(pl.Ca'*pl.Ca);
w.R = 1/p.force_max^2 + qa*pl.Da^2;
w.N = qa*pl.Ca'*pl.Da;
end
