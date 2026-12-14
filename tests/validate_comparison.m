function validate_comparison()
%VALIDATE_COMPARISON Contract checks and independent numerical references.
p=params(); r=make_bump(p); pid=pid_design(p); lqr=lqr_design(p); mpc=mpc_design(p);
% Compare against the numerical snapshot before regenerating any exports.
tab = fullfile(fileparts(fileparts(mfilename('fullpath'))),'report','tables');
design = readmatrix(fullfile(tab,'baseline_design.csv'));
current = [pid.Kp pid.Ki pid.Kd pid.Tf pid.antiwindup.tracking_time lqr.Ts lqr.K];
assert(all(abs(current-design([1:5 7:end])) <= 1e-6*max(1,abs(current))), ...
    'Controller gains differ from the working baseline.');
cost = readmatrix(fullfile(tab,'baseline_cost.csv'));
assert(norm([lqr.Q lqr.N;lqr.N' lqr.R]-cost,'fro')<1e-9);
ctrl={[],pid,lqr,mpc};
for j=1:4
    a=run_test(ctrl{j},r,p);
    if j==1, fields=fieldnames(a); end
    assert(isequal(fields,fieldnames(a)) && isequal(size(a.x),[4 numel(r.t)]));
    assert(max(abs(a.force_applied))<=p.force_max);
    assert(all(a.x(:,1)==0) && isequal(a.travel,a.x(1,:)'));
    if j==2
        ref=pid.simulate_limited(r,true,'validation',p);
        assert(max(abs(a.travel-ref.travel))<1e-5 && max(abs(a.force_applied-ref.u))<.3);
    end
end
% The stress bump clips the derivative. Nothing may remain once it has passed.
a=run_test(pid,make_bump(p,struct('height',p.test.big_bump_height)),p);
assert(max(abs(a.force_requested))>p.force_max);
assert(abs(a.force_applied(end))<1 && abs(a.travel(end))<1e-4, ...
    'PID keeps a residual force after the stress bump.');
a=run_test([],r,p); a.accel(:)=0; a.accel(end)=1;
m=compute_metrics(a,p); assert(isinf(m.recovery_time));
a.tyre_deflection(:)=p.static_load/p.kt+.001; a.travel(:)=p.travel_max+.01;
m=compute_metrics(a,p); assert(m.contact_flag && ~m.ok && abs(m.travel_exceedance-r.t(end))<1e-9);
r=make_course(p,p.road.seed_eval,20); v=make_course(p,p.road.seed_eval,30);
assert(max(abs(r.zr(1:3:end)-v.zr(1:2:end)))<1e-10);
assert(max(abs(r.zr_dot(1:3:end)/20-v.zr_dot(1:2:end)/30))<1e-9);
assert(isequal(r,make_course(p,p.road.seed_eval,20)));
assert(~isequal(r.zr,make_course(p,p.road.seed_tuning,20).zr));
a=run_test(lqr,r,p); assert(a.meta.seed==p.road.seed_eval);
b=make_bump(p,struct('height',p.test.mild_height));
a=run_test(lqr,b,p); c=run_test(mpc,b,p);
assert(max(abs(a.force_applied-c.force_applied))<1e-3);
disp('PASS: shared test bench, metrics, roads and small-bump equivalence.');
end
