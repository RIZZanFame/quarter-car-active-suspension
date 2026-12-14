function [z, flag] = mpc_base_qp(qp, f, b)
%MPC_BASE_QP Primal active-set fallback for this project's condensed MPC.
%   Minimise 0.5*z'*H*z + f'*z subject to G*z <= b. The last two
%   variables are nonnegative slacks with identical linear penalties.
%   Zero free moves plus sufficient slack is always a feasible start.
G = qp.G;
n = qp.nz;
tol = 1e-9;
flag = -1;
z = zeros(n, 1);
active = zeros(1, 2);
for j = 1:2
    % The first row with coefficient -1 is the slack's own lower bound.
    rows = find(G(:,n-2+j) == -1);
    [z(n-2+j), idx] = max(-b(rows));
    active(j) = rows(idx);
end

% Move towards the equality-constrained minimum until a new row blocks
% the step. At a stationary point drop any row with a negative multiplier.
for iter = 1:200
    A = G(active,:);
    m = numel(active);
    sol = [qp.H A'; A zeros(m)] \ [-f; b(active)];
    if any(~isfinite(sol)), return; end
    d = sol(1:n) - z;
    if norm(d, Inf) < tol
        [lambda, j] = min(sol(n+1:end));
        if isempty(lambda) || lambda >= -tol
            z = sol(1:n);
            if all(G*z <= b + tol), flag = iter; end
            return
        end
        active(j) = [];
    else
        slope = G*d;
        slope(active) = 0;
        candidates = find(slope > tol);
        [alpha, j] = min((b(candidates) - G(candidates,:)*z) ./ slope(candidates));
        if isempty(alpha) || alpha >= 1
            z = sol(1:n);
        else
            z = z + max(0, alpha)*d;
            active(end+1) = candidates(j);
        end
    end
end
end
