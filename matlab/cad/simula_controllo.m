function s = simula_controllo(ctrl, strada, p)
%SIMULA_CONTROLLO Quarto di veicolo di build_plant.m in anello chiuso (RK4).
m = build_plant(p);
dt = p.sim.dt;
n = numel(strada.t);
ogni = round(ctrl.Ts/dt);
X = zeros(4, n);  U = zeros(1, n);
X(:,1) = m.x0;  u = 0;
passo_controllo('init', ctrl);
f = @(x, u, v) m.A*x + m.B*u + m.L*v;
for k = 1:n
    if mod(k-1, ogni) == 0, u = passo_controllo(X(:,k)); end
    U(k) = u;
    if k == n, break; end
    v1 = strada.zr_dot(k);  v3 = strada.zr_dot(k+1);  v2 = (v1 + v3)/2;
    x = X(:,k);
    k1 = f(x, u, v1);
    k2 = f(x + dt/2*k1, u, v2);
    k3 = f(x + dt/2*k2, u, v2);
    k4 = f(x + dt*k3, u, v3);
    X(:,k+1) = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end
s.t = strada.t(:);  s.zr = strada.zr(:);  s.x = X';  s.forza = U';
s.escursione = X(1,:)';                       % zs - zu [m]
s.accelerazione = (m.Ca*X + m.Da*U)';         % cassa [m/s^2]
s.carico_gomma = m.static_load - p.kt*X(3,:)';
end
