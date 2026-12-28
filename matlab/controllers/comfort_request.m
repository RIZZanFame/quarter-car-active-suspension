function [request,prev] = comfort_request(c,x,prev)
%COMFORT_REQUEST Caller holds for Ts and clips the resultant force.
% P2 review draft. Validate with validate_lqr_comfort and validate_simulink_lqr(true).
% prev is tyre deflection at the last controller sample, reset per run.
g = c.comfort;
% Empirical force correction using measured state and tyre deflection trend.
z = g.state*x + g.change*(x(3)-prev);
prev = x(3);
tyre = max(0,z-g.threshold) - g.reverse*max(0,-z-g.threshold);
% Linear extrapolation of travel at the current relative velocity.
b = x(1) + g.lookahead*(x(2)-x(4));
stop = g.stiffness * sign(b)*max(0,abs(b)-g.knee);
request = -c.K*x + tyre - stop;
end
