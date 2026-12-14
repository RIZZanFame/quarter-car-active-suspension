function F = frequency_study(p,c,tab)
%FREQUENCY_STUDY Sinusoidal road displacement, sampled at controller ticks.
% Continuous PID and passive response. Exact hold on sampled feedback with
% continuous sinusoidal forcing. Limits inactive (linear small signal).
pl = build_plant(p); pid = c{2}; lqr = c{3}; mpc = c{4};
f = unique([logspace(log10(.2),log10(20),501)'; abs(eig(pl.A))/(2*pi); sqrt(p.kt/(p.ms+p.mu))/(2*pi)]);
s = 2i*pi*f;
den = [p.ms*p.mu (p.ms+p.mu)*p.bs (p.ms+p.mu)*p.ks+p.ms*p.kt p.bs*p.kt p.ks*p.kt];
num = [p.ms+p.mu 0 p.kt];
G = polyval(num,s)./polyval(den,s);
H = zeros(numel(f),8);
for i=1:numel(s)
    D = s(i)*eye(4)-pl.A;
    b = D\pl.B; x = D\(pl.L*s(i));
    assert(abs(b(1)-G(i))<1e-14,'Analytic force transfer mismatch.');
    C = pid.Kp + pid.Ki/s(i) + pid.Kd*s(i)/(1+pid.Tf*s(i));
    u = -C*x(1)/(1+C*b(1));
    H(i,1:4) = [x(1),pl.Ca*x,x(1)+b(1)*u,pl.Ca*(x+b*u)+pl.Da*u];
    % x(t+Ts) under harmonic road = Ad*x(t) + (exp(s*Ts)*I-Ad)*x_passive
    E = exp(s(i)*lqr.Ts)*eye(4)-lqr.Ad;
    K = [lqr.K;mpc.linear.K];
    for j=1:2
        z = (E+lqr.Bd*K(j,:))\(E*x);
        H(i,2*j+(3:4)) = [z(1),(pl.Ca-pl.Da*K(j,:))*z];
    end
end
F = array2table([f abs(H) abs(G) angle(G)*180/pi],'VariableNames', ...
    {'Hz','PassiveTravel','PassiveAccel','PIDTravel','PIDAccel','LQRTravel','LQRAccel', ...
     'MPCTravel','MPCAccel','ForceTravel_m_N','ForcePhase_deg'});
writetable(F,fullfile(tab,'frequency.csv'));
% First -3 dB crossing of the reference-to-travel complementary sensitivity.
% The slow integrator makes this different from either mechanical resonance.
loop = @(w) polyval(num,1i*w)./polyval(den,1i*w).* ...
    (pid.Kp+pid.Ki./(1i*w)+pid.Kd*1i*w./(1+1i*w*pid.Tf));
bw = fzero(@(w) abs(loop(w)/(1+loop(w)))-1/sqrt(2), [1e-8 .01]);
design = [pid.Kp pid.Ki pid.Kd pid.Tf pid.antiwindup.tracking_time bw lqr.Ts lqr.K];
writetable(array2table(design,'VariableNames',{'Kp','Ki','Kd','Tf','Taw','Bandwidth_rad_s','Ts','K1','K2','K3','K4'}), ...
    fullfile(tab,'baseline_design.csv'));
writematrix([lqr.Q lqr.N;lqr.N' lqr.R], fullfile(tab,'baseline_cost.csv'));
rows = {};
for factor=p.test.mass_factors
    pk=p; pk.ms=p.ms*factor; q=build_plant(pk);
    R = [-pid.Kp-pid.Kd/pid.Tf 0 0 0 1 -pid.Kd/pid.Tf];
    A = [q.A zeros(4,2); -pid.Ki 0 0 0 0 0; -1/pid.Tf 0 0 0 0 -1/pid.Tf] + [q.B;0;0]*R;
    d = expm(lqr.Ts*[q.A q.B;zeros(1,5)]);
    poles = {eig(q.A),eig(A),eig(d(1:4,1:4)-d(1:4,5)*lqr.K),eig(d(1:4,1:4)-d(1:4,5)*mpc.linear.K)};
    for j=1:4
        z = poles{j}; names = {'passive','pid','lqr','mpc'};
        if j<=2, stable = all(real(z)<0); else, stable = all(abs(z)<1); end
        assert(stable,'Unstable linearization.');
        for k=1:numel(z)
            rows(end+1,:) = {pk.ms,names{j},j>2,real(z(k)),imag(z(k)),stable};
        end
    end
end
writetable(cell2table(rows,'VariableNames',{'Mass_kg','Controller','Discrete','Real','Imag','Stable'}), ...
    fullfile(tab,'linear_poles.csv'));
end
