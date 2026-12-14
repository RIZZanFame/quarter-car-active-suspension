function r = make_course(p,seed,speed)
%MAKE_COURSE Repeat one spatial profile at different speeds.
% Map the same reference realisation onto distance, with a 10 m cosine
% taper on each end of the two roughness sections. Differentiate by chain rule.
c = p.course;
t = (0:p.sim.dt:c.edges(end)/speed)';
s = t*speed;
z = zeros(size(t)); dz = z;
for k = 1:size(c.events,1)
    e = c.events(k,:);
    ix = s>=e(1) & s<=e(1)+e(2);
    phase = 2*pi*(s(ix)-e(1))/e(2);
    z(ix) = e(3)/2*(1-cos(phase));
    dz(ix) = e(3)*pi/e(2)*sin(phase);
end
base = make_random_road(p,seed,struct('T',c.edges(end)/p.road.speed));
for j = 1:2
    a = c.edges(3+j); b = c.edges(4+j);
    ix = s>=a & s<=b;
    d = min(s(ix)-a,b-s(ix));
    w = 0.5*(1-cos(pi*min(d/10,1)));
    dw = pi/20*sin(pi*min(d/10,1)).*sign((a+b)/2-s(ix));
    v = interp1(base.t,[base.zr base.zr_dot],s(ix)/p.road.speed,'linear','extrap');
    scale = c.rms(j)/p.road.rms;
    z(ix) = scale*w.*v(:,1);
    dz(ix) = scale*(dw.*v(:,1)+w.*v(:,2)/p.road.speed);
end
r = struct('t',t,'zr',z,'zr_dot',speed*dz);
r.meta = struct('type','mixed','seed',seed,'speed',speed,'events',c.events, ...
    'sections',{c.sections},'windows',[c.edges(1:end-1)' c.edges(2:end)']/speed);
end
