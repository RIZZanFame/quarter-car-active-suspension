function run_all()
%RUN_ALL Reproduce every result, table and figure of the project.
%
%   run_all() is the single entry point. It runs the whole comparison
%   protocol with the agreed limits:
%
%       passive baseline
%       PID, LQR, MPC   x   bump / irregular road / frequency response /
%                           mass uncertainty (x0.8, x1.3) / force saturation
%       (optional, after 20 Dec)  LQR weight sweep for the Pareto front
%
%   It writes:
%       results/*.mat          raw logs            (git-ignored, regenerated)
%       report/tables/*.csv    metrics tables      (committed)
%       report/figures/*.pdf   figures             (committed, vector PDF)
%
%   Requirements: build_plant, make_bump, make_random_road, the three
%   controllers, compute_metrics and make_figures implemented. The run must
%   be reproducible: same seeds, same numbers, every time.
%
%   Owner: Person 5. Status: TODO - dry run in week 2, full run in week 3.
%
%   Reference: docs/WORKPLAN.md sections 6, 7; CONTRIBUTING.md section 2.3.

error('run_all:TODO', ...
    'Not implemented yet. Owner: Person 5. Wire the comparison protocol of docs/WORKPLAN.md section 6.');
end
