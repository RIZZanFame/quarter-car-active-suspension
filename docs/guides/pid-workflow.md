# Quarter-car filtered PID

## Run from the repository root

    addpath(genpath(pwd));
    p = params();
    ctrl = pid_design(p);
    checks = validate_pid(ctrl);
    results = PID_Group(ctrl);

Alternatively, run PID_Group() without an input to perform the design first.
The implementation requires base MATLAB only; it does not call pidtune, ss,
feedback, allmargin, or Optimization Toolbox functions.

## Shared model and road

- Physical parameters, limits, simulation settings, and PID settings come
  from params.m. The adopted masses/stiffnesses are the official 300/60 kg,
  16/190 kN/m set, not the superseded values in the early draft.
- matlab/plant/quarter_car_displacement.m supplies the displacement-form matrices
  used by this base-MATLAB simulation. matlab/plant/build_plant.m remains the
  primary Rajamani-form model; validate_plant checks their equivalence.
- matlab/roads/make_bump.m supplies the 5 cm raised-cosine bump: duration 0.25 s,
  start 1 s, window 10 s, sampling interval 0.001 s.
- matlab/plant/model1.m and matlab/roads/bump_road.m are compatibility wrappers only.
- Suspension travel is zs-zu, reference zero, and error e=-(zs-zu).
  Dynamic tyre load is +kt*(zu-zr); total load is static load plus this
  variation. Body acceleration includes the actuator feedthrough Fa/ms.

## Controller and tuning

Controller: Kp + Ki/s + Kd*s/(Tf*s+1). Saturation is applied to the requested
force. Back-calculation anti-windup adds (u_applied-u_requested)/Taw to the
integral-force derivative. Tf, Taw, gain bounds, objective weights, and
normalization scales are defined in params.m.

fminsearch performs a local log-gain search. The normalized cost weights are
travel 0.20, acceleration 0.60, dynamic tyre load 0.10, and actuator effort
0.10. Travel, force, and tyre-contact violations incur penalties. This is
not a global optimum or the CTMS tuning rule. On this plant the local optimum
is derivative-dominant, with P and I near their lower bounds; this is reported
as a result, not concealed by imposing nonzero gains. A non-positive optimizer exit
flag means that the evaluation/iteration budget was reached; inspect the
saved tuning history before treating the gains as final.

The nominal bump is used for both tuning and the reported nominal response.
These are in-sample results, not independent-road validation or robustness
proof. Lower travel does not guarantee lower body acceleration.

## Outputs

results/PID_group_<timestamp>/ contains:
- PID_gains.csv, PID_stability.csv and PID_poles.csv;
- PID_shared_road_metrics.csv and PID_limited_signals.csv;
- PID_tuning_history.csv and PID_AW_diagnostic.csv;
- PID_group_results.mat and PNG figures.

The report-ready CSV files are copied to report/tables/, and the nominal
comparison and road-to-travel frequency response are exported as vector PDFs
to report/figures/. Raw results remain git-ignored.

## Model limits and verification

The force actuator is ideal. Travel/contact violations are flagged, but
bump-stop impacts and tyre lift-off are not physically simulated. Poles and
loop margins describe the unsaturated linear closed loop, not a global
stability guarantee with force clipping.

tests/validate_pid.m checks stability, positive margins, model/road wrapper
equivalence, dimensions, zero initial conditions, finite saturated responses,
force limits, repeatability, and the reduced-limit anti-windup diagnostic.
Run plant validation with validate_plant() as well. The common run_test and
run_all comparison harness, LQR, and MPC remain separate work items.

## Simulink workflow

The generated models/quarter_car.slx model implements the same controller on
the primary Rajamani state-space plant (`build_plant.m`, driven by analytic road
velocity `zr_dot`) with standard Simulink blocks. From the repository root:

    addpath(genpath(pwd));
    open_system('models/quarter_car.slx');
    simulinkCheck = validate_simulink_pid();
    simulinkStudy = run_simulink_pid();

Use build_simulink_model() only when the model needs to be regenerated. The
model initializes itself from params.m and pid_design via quarter_car_pid_init,
supports four operating modes through `ctrlMode` (0 = passive, 1 = unlimited PID,
2 = force-limited PID with back-calculation anti-windup, 3 = force-limited PID
without anti-windup) plus workspace `slOverrides` for saturation and parametric
sweeps, and includes a four-channel response scope and logged internal plant and
integrator states. Every signal segment is explicitly horizontal or vertical.
The regression checks routing and zero algebraic loops, and compares all four
modes plus reduced-limit saturation (with and without anti-windup) against the
MATLAB simulation.
