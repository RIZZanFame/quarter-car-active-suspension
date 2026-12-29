function log = sim_closed_loop(ctrl, road, p, law)
%SIM_CLOSED_LOOP RK4 at p.sim.dt, controller every ctrl.Ts with zero-order hold.
%   law = 'passive', 'lqr' (u = -K*x, clipped) or 'mpc'. Log fields as in run_test.
pl = ctrl.plant;
dt = p.sim.dt;
nHold = round(ctrl.Ts/dt);
assert(nHold >= 1 && abs(nHold*dt - ctrl.Ts) < dt*1e-9, ...
    'Controller sample time must be an integer multiple of p.sim.dt.');
t = road.t;  n = numel(t);
assert(all(abs(diff(t)-dt) < dt*1e-9), 'Road grid must match p.sim.dt.');
d = road.zr_dot;
dm = interp1(t, d, t(1:end-1) + dt/2);
umax = ctrl.constraints.force_max;
f = @(x, u, v) pl.A*x + pl.B*u + pl.L*v;

x = pl.x0;  X = zeros(4, n);  ur = zeros(n,1);  ua = zeros(n,1);
st = [];  ef = [];  ws = [];  u = 0;
guarded = isfield(ctrl,'comfort');
prev = x(3);
for i = 1:n
    X(:,i) = x;
    if mod(i-1, nHold) == 0
        switch law
            case 'passive', u = 0;
            case 'lqr'
                if guarded
                    [u,prev] = comfort_request(ctrl,x,prev);
                else
                    u = -ctrl.K*x;
                end
            case 'mpc'
                [u, ws, info] = mpc_step(ctrl, x, ws);
                st(end+1,1) = info.solve_time; %#ok<AGROW>
                ef(end+1,1) = info.exitflag;   %#ok<AGROW>
            otherwise
                error('sim_closed_loop:Law', 'Unknown controller law: %s', law);
        end
    end
    uapp = min(max(u, -umax), umax);
    ur(i) = u;  ua(i) = uapp;
    if i < n
        k1 = f(x, uapp, d(i));
        k2 = f(x + dt/2*k1, uapp, dm(i));
        k3 = f(x + dt/2*k2, uapp, dm(i));
        k4 = f(x + dt*k3, uapp, d(i+1));
        x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    end
end

log.t = t;  log.road = road.zr;  log.road_velocity = d;
log.x = X;
log.accel = (pl.Ca*X)' + pl.Da*ua;
log.travel = X(1,:)';
log.tyre_deflection = X(3,:)';
log.force_requested = ur;
log.force_applied = ua;
log.solve_time = st;
log.exitflag = ef;
log.meta = struct('controller', law, 'Ts', ctrl.Ts);
if isfield(road, 'meta')
    log.meta.road = road.meta;
    if isfield(road.meta, 'seed'), log.meta.seed = road.meta.seed; end
end
end
