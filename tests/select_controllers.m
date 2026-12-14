function [selected, sweep] = select_controllers(p, nominal)
%SELECT_CONTROLLERS Compare candidates on the tuning seed only.
% All candidates use the SAME physical objective regardless of design weights.
course = make_course(p,p.road.seed_tuning,p.road.speed);
bump = make_bump(p);
selected = nominal;
rows = {};
for j = 2:4
    scores = [];
    candidates = {};
    for k = 1:size(p.test.multipliers,1)
        mult = p.test.multipliers(k,:);
        gains = [NaN NaN NaN];
        if j==2
            % Keep only the fields used by the RK4 law, never stale callback gains.
            c = rmfield(nominal{2},{'simulate_passive','simulate_linear','simulate_limited', ...
                'poles','margins','evidence','frequency','closed_loop'});
            if k>1
                g = p.test.pid_grid(k-1,:);
                c.Kp = g(1); c.Ki = g(2); c.Kd = g(3);
            end
            gains = [c.Kp c.Ki c.Kd];
            mult(:) = NaN;
        else
            w = weights(p,'Travel',mult(1),'Comfort',mult(2),'Tyre',mult(3),'Force',mult(4));
            if j==3, c = lqr_design(p,w); else, c = mpc_design(p,w); end
        end
        candidates{k} = c;
        a = run_test(c,bump,p); b = run_test(c,course,p);
        ma = compute_metrics(a,p); mb = compute_metrics(b,p);
        scores(k) = (score(a,ma,p)+score(b,mb,p))/2;
        rows(end+1,:) = {c.type,k,gains(1),gains(2),gains(3),mult(1),mult(2),mult(3),mult(4), ...
            ma.rms_accel,mb.rms_accel,1000*mb.max_travel,mb.rms_force,mb.min_total_load,scores(k),false};
    end
    [~,best] = min(scores);
    rows{end-numel(scores)+best,end} = true;
    selected{j} = candidates{best};
end
sweep = cell2table(rows,'VariableNames',{'Controller','Candidate','Kp','Ki','Kd', ...
    'TravelMultiplier','ComfortMultiplier','TyreMultiplier','ForceMultiplier','BumpRMS_m_s2', ...
    'CourseRMS_m_s2','Travel_mm','ForceRMS_N','MinLoad_N','Score','Selected'});
end

function v = score(r,m,p)
q = [r.travel/p.cost.travel_scale, r.accel/p.cost.accel_scale, ...
    p.kt*r.tyre_deflection/(p.cost.tyre_scale_fraction*p.static_load),r.force_applied/p.force_max];
v = trapz(r.t,(q.^2)*p.cost.weights(:))/(r.t(end)-r.t(1)) + 100*double(~m.ok);
end
