function ctrl = pid_design(p)
%PID_DESIGN PID on suspension travel, with derivative filter and anti-windup.
%
%   ctrl = pid_design(p) designs the PID from the force-to-travel transfer
%   function G_y(s) = (zs - zu) / u = x1 / u. The controlled output is the
%   first state, y = zs - zu, the reference is zero and the error is e = -y.
%
%   RETURNS struct (contract):
%       ctrl.name        'PID'
%       ctrl.type        'pid'
%       ctrl.Kp, .Ki, .Kd   scalar gains
%       ctrl.Tf          derivative-filter time constant [s], chosen from the
%                        wheel-mode frequency
%       ctrl.antiwindup  struct: .method ('clamping' or 'backcalculation')
%                        and .Kb where applicable, for the +/-2 kN limit
%       ctrl.poles       closed-loop poles
%       ctrl.margins     struct: gm_dB, pm_deg, wgm, wpm (loop margins)
%       ctrl.evidence    struct/char: tuning path (root locus or loop
%                        shaping), gain sets compared, why this one
%
%   Required evidence for the report: controller diagram, numerical gains and
%   filter, tuning explanation, closed-loop poles, loop margins.
%   Typical pitfall: lower travel does not mean lower body acceleration.
%
%   Owner: Persons 4-5 (PID team). Status: TODO - gains frozen 13 Dec.
%   Reference: docs/WORKPLAN.md sections 3.1, 3.

error('pid_design:TODO', ...
    'Not implemented yet. Owner: Persons 4-5. See docs/WORKPLAN.md section 3.1.');
end
