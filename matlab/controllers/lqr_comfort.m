function c = lqr_comfort(p)
%LQR_COMFORT Design at nominal mass. Reuse this struct for all payloads.
% P2 review draft. Validate with validate_lqr_comfort and validate_simulink_lqr(true).
g = p.lqrComfort;
v = g.mult;
w = weights(p, 'Travel',v(1), 'Comfort',v(2), 'Tyre',v(3), 'Force',v(4));
c = lqr_design(p,w);
c.name = 'LQR Comfort with nonlinear corrections';
c.comfort = g;
end
