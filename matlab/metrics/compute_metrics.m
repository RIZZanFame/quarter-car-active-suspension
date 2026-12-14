function m = compute_metrics(log, p, window)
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
%   Optional [start end] in seconds selects a window without resetting state.
if nargin<3, window = [log.t(1),log.t(end)]; end
idx = log.t>=window(1) & log.t<=window(2);
t = log.t(idx);
assert(numel(t)>1 && all(diff(t)>0),'Invalid metric window.');
a = log.accel(idx); travel = abs(log.travel(idx));
loadChange = p.kt*log.tyre_deflection(idx);
force = abs(log.force_applied(idx));
average = @(y) trapz(t,double(y))/(t(end)-t(1));
m.rms_accel = sqrt(average(a.^2));
m.peak_accel = max(abs(a));
m.max_travel = max(travel);
m.travel_exceedance = average(travel>p.travel_max)*(t(end)-t(1));
m.rms_tyre_load = sqrt(average(loadChange.^2));
m.peak_tyre_load = max(abs(loadChange));
m.min_total_load = (p.ms+p.mu)*p.g - max(loadChange);
m.contact_flag = m.min_total_load<=0;
m.rms_force = sqrt(average(force.^2));
m.peak_force = max(force);
m.saturation_fraction = average(force>=p.force_max*(1-1e-6));
m.recovery_time = NaN;
if isfield(log.meta,'road') && strcmp(log.meta.test,'bump_raised_cosine')
    finish = log.meta.road.start + log.meta.road.length;
    if t(1)<=finish && finish<t(end)
        last = find(t>=finish & abs(a)>p.metrics.settle_threshold,1,'last');
        if isempty(last)
            m.recovery_time = 0;
        elseif last<numel(t)
            m.recovery_time = t(last+1)-finish;
        else
            m.recovery_time = Inf; % not recovered by end of observation
        end
    end
end
m.ok = ~m.contact_flag && m.max_travel<=p.travel_max && m.peak_force<=p.force_max+1e-6;
end
