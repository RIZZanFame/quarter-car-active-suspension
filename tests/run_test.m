function log = run_test(ctrl, road, p, opts)
%RUN_TEST Shared Rajamani simulation. Pass [] for passive or a design struct.
% opts.saturation toggles physical clipping, opts.antiwindup controls PID
% back-calculation. MPC always retains its own prediction constraints.
% opts.travel_limit requests a check, never artificial state clipping.
if nargin < 4, opts = struct(); end
if isempty(ctrl) || isequal(ctrl,'passive'), ctrl = struct('type','passive'); end
if ~isfield(opts,'saturation'), opts.saturation = true; end
if ~isfield(opts,'antiwindup'), opts.antiwindup = true; end
if ~isfield(opts,'tag'), opts.tag = ''; end
if ~isfield(opts,'travel_limit'), opts.travel_limit = false; end
dt = p.sim.dt;
t = (road.t(1):dt:road.t(end))';
assert(numel(t)>1 && all(diff(road.t)>0) && abs(t(end)-road.t(end))<dt*1e-6, ...
    'Road duration must span whole integration steps.');
t(end) = road.t(end);
z = interp1(road.t, [road.zr(:) road.zr_dot(:)], t);
assert(all(isfinite(z),'all'), 'Invalid road input.');
road.t = t; road.zr = z(:,1); road.zr_dot = z(:,2);
pl = build_plant(p);
limit = p.force_max;
if ~opts.saturation, limit = Inf; end
if strcmp(ctrl.type,'pid')
    log = pid_loop(ctrl,road,pl,limit,opts.antiwindup,dt);
else
    % Replace only the simulated plant. Never redesign K or the prediction
    % model for a perturbed mass.
    ctrl.plant = pl;
    if strcmp(ctrl.type,'passive'), ctrl.Ts = dt; end
    ctrl.constraints.force_max = limit;
    log = sim_closed_loop(ctrl,road,p,ctrl.type);
    assert(all(log.exitflag>0),'run_test:solver','Failed QP in %s.',opts.tag);
end
assert(all(isfinite([log.x(:); log.force_requested; log.accel])), 'Non-finite simulation.');
seed = NaN;
if isfield(road.meta,'seed'), seed = road.meta.seed; end
% Small portable checksum for run provenance, independent of Java.
h = 0;
for byte = double(unicode2native(jsonencode(p),'UTF-8'))
    h = mod(h*257 + byte, 4294967291);
end
log.meta = struct('controller',ctrl.type,'test',road.meta.type,'seed',seed, ...
    'tag',opts.tag,'params_hash',dec2hex(h,8),'matlab_version',version, ...
    'road',road.meta,'saturation',opts.saturation,'antiwindup',opts.antiwindup);
if opts.travel_limit && max(abs(log.travel))>p.travel_max
    warning('run_test:travel','Travel envelope exceeded in %s.',opts.tag);
end
end

function out = pid_loop(c,r,pl,limit,aw,dt)
% Integrate the filter and integral force at all four RK stages.
n = numel(r.t);
x = [pl.x0;0;0]; X = zeros(4,n);
ur = zeros(n,1); ua = ur; d = r.zr_dot;
for i = 1:n
    X(:,i) = x(1:4);
    [a,ur(i),ua(i)] = rhs(x,d(i),c,pl,limit,aw);
    if i<n
        mid = (d(i)+d(i+1))/2;
        b = rhs(x+dt*a/2,mid,c,pl,limit,aw);
        g = rhs(x+dt*b/2,mid,c,pl,limit,aw);
        e = rhs(x+dt*g,d(i+1),c,pl,limit,aw);
        x = x + dt*(a+2*b+2*g+e)/6;
    end
end
out.t = r.t; out.road = r.zr; out.road_velocity = d; out.x = X;
out.accel = (pl.Ca*X)' + pl.Da*ua;
out.travel = X(1,:)'; out.tyre_deflection = X(3,:)';
out.force_requested = ur; out.force_applied = ua;
out.solve_time = []; out.exitflag = [];
end

function [dx,request,u] = rhs(x,d,c,pl,limit,aw)
err = -x(1);
f = (err-x(6))/c.Tf;
pd = c.Kp*err + c.Kd*f;
request = pd + x(5);
u = min(max(request,-limit),limit);
dI = c.Ki*err;
if aw, dI = dI + pid_antiwindup(pd,x(5),limit,c.antiwindup.tracking_time); end
dx = [pl.A*x(1:4)+pl.B*u+pl.L*d; dI; f];
end
