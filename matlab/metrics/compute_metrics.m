function m = compute_metrics(log, p)
%COMPUTE_METRICS Metrics required by the comparison protocol.
%
%   m = compute_metrics(log, p) turns one run_test log into the numbers that
%   go into the report tables (numerical tables, not only plots).
%
%   RETURNS struct m:
%       m.rms_accel           RMS body acceleration [m/s^2]
%       m.peak_accel          peak |body acceleration| [m/s^2]
%       m.max_travel          max |x1| [m]
%       m.travel_exceedance   time outside p.travel_max [s]
%       m.rms_tyre_load       RMS dynamic tyre load [N]  (kt * x3)
%       m.peak_tyre_load      peak |dynamic tyre load| [N]
%       m.min_total_load      minimum total tyre load [N]
%       m.contact_flag        true if total load <= 0 anywhere (linear model
%                             no longer valid - report it, do not hide it)
%       m.rms_force           RMS applied force [N]
%       m.peak_force          peak |applied force| [N]
%       m.saturation_fraction fraction of time at the force limit [0..1]
%       m.recovery_time       time to recover after the bump [s], NaN if the
%                             test has no bump
%       m.ok                  logical: true if no limit violation and no
%                             contact loss
%
%   In the Rajamani representation the travel and the tyre deflection are
%   states: travel = log.x(1,:) and dynamic tyre load = p.kt * log.x(3,:).
%   Windows: bump metrics on the full test window; the recovery time uses
%   p.metrics.settle_threshold on |accel| after the bump ends.
%
%   Owner: Person 5 (test-bench owner). Status: TODO - week 1 deliverable.
%   Reference: docs/WORKPLAN.md section 6 (metrics to report).

error('compute_metrics:TODO', ...
    'Not implemented yet. Owner: Person 5. See docs/WORKPLAN.md section 6.');
end
