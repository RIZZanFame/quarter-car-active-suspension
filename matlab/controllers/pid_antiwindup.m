function correction = pid_antiwindup(pd, integral, limit, Taw)
%PID_ANTIWINDUP Back-calculation on the integral's share of the force excess.
%   correction = pid_antiwindup(pd, integral, limit, Taw) returns the term
%   added to the derivative of the integral force [N/s]. pd is the
%   proportional plus filtered-derivative force, integral the integral force.
%
%   The plain rule (u - request)/Taw charges the whole excess to the integral.
%   Our PID is almost a filtered damper, so the derivative alone can exceed
%   the limit. The plain rule then loads the integral with an offset that
%   decays only through the slow integral pole (about 5 h). We subtract the
%   excess that pd would cause on its own. The result never drives the
%   integral past zero, equals the plain rule when pd is within the limit,
%   and is exactly zero without saturation.
request = pd + integral;
excess = min(max(request, -limit), limit) - request;
excessPd = min(max(pd, -limit), limit) - pd;
correction = (excess - excessPd) / Taw;
end
