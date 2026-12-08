QUARTER-CAR PID: SHARED GROUP FILES

HOW TO RUN
1. Extract the ZIP into one folder.
2. Open PID_Group.m in MATLAB R2020a or newer.
3. Press Run for the ENTIRE file. It runs model1.m and bump_road.m for you.
4. Wait for numerical tuning and the force-limited simulations to finish.
5. Read the gains/metrics in the Command Window and the exported results folder.

The two supplied files are included byte-for-byte unchanged. Keep all three
.m files in the same folder. Neither shared file needs editing for this PID.

WHAT IS SHARED
- All mechanical parameters, A/B/E/C/D matrices and physical limits come
  from model1.m. Nothing is hard-coded as an alternative mechanical model.
- States are [zs; zs_dot; zu; zu_dot], exactly as in the group file.
- Road DISPLACEMENT zr enters through E. No road derivative is required.
- The exact t and zr arrays are loaded from bump_road.m: currently a 5 cm
  raised-cosine bump lasting 0.25 s, starting at 0.5 s; total simulation 5 s,
  sampling interval 0.001 s. The script follows the file if these change.
- Group actuator force limit is +/-Fmax; travel envelope is +/-tmax.
- Model outputs use C*x + D*[Fa;zr], including both feedthrough terms.
  Travel = zs-zu; body acceleration includes Fa/ms;
  dynamic tyre load = kt*(zr-zu).

WHY THESE STATES DIFFER FROM THE PREVIOUS PID SCRIPT
The earlier script used [zs-zu; zs_dot; zu-zr; zu_dot]. The shared model
uses absolute displacements about static equilibrium instead. These describe
the same mechanics when tyre damping is neglected. This PID implementation
uses the group's states and road-input convention throughout. The measured
feedback output remains suspension travel, zs-zu, with reference R=0.

TOOLBOX COMPATIBILITY
The PID code uses base MATLAB functions: fminsearch, expm, ode15s and deval.
model1.m itself calls ss after creating its numeric matrices. If ss is
missing, PID_Group.m handles that failure and uses the numeric matrices.
If Control System Toolbox is installed, model1.m runs normally. There is no
pidtune call and no Optimization Toolbox requirement. Run the PID entry
script rather than running model1.m separately when ss is unavailable.

TUNING AND INTERPRETATION
- Filtered PID: Kp + Ki/s + Kd*s/(Tf*s+1). Tf is fixed at 0.01 s initially.
- Positive gains are tuned locally with fminsearch, using log gains and
  explicit bounds/stability/feasibility checks. This is numerical tuning,
  not CTMS's tuning procedure and not a global optimum.
- The default normalized cost weights are travel 0.65, acceleration 0.20,
  dynamic tyre load 0.05 and actuator effort 0.10. Physical limit violations
  incur penalties. Scales and weights are explicit in section 2.
- The same shared bump is used for tuning and evaluation. These are
  in-sample results. Independent-road tests would be a separate next step.
- The search may favor very small P or I gains. Report the actual gains
  and trade-offs. A PID architecture does not ensure all three actions
  are equally useful for this disturbance/metric choice.
- A non-positive optimizer exit flag means the search reached its budget
  before convergence. The best evaluated stable candidate is still used;
  inspect the history and, if needed, increase the iteration/evaluation
  budgets or revise weights and normalization scales.
- Reducing travel does not guarantee reducing body acceleration. Report
  both, plus tyre load and force, in the comparison with LQR/MPC.

MAIN COMPARISON AND ANTI-WINDUP
The main comparison includes a passive reference, unlimited linear PID,
and force-limited PID with back-calculation anti-windup. Use the limited
PID result for a comparison against other controllers with the same force
limit. The passive model is only a reference.

The optional anti-windup diagnostic deliberately lowers the force limit
to trigger clipping while keeping the SAME road. This separate diagnostic
must not be used as the nominal PID/LQR/MPC comparison. Anti-windup does
not guarantee improvement of every performance metric.

OUTPUTS
A PID_group_results_<timestamp> folder is created beside the scripts:
- PID_gains.csv: chosen Kp, Ki, Kd and Tf.
- PID_shared_road_metrics.csv: comparable whole-window RMS/peak metrics.
- PID_limited_signals.csv: time, road, the four group states, all three
  model outputs, requested force and applied force.
- PID_tuning_history.csv: evaluated in-bound gain candidates and scores.
- PID_AW_diagnostic.csv: optional reduced-limit diagnostic.
- PID_group_results.mat: reproducible parameters, signals and results.
- PNG figures and copies of the exact two shared source files used.

MODEL LIMITS AND AUTHORING CHECKS
The force actuator is ideal. Travel/contact violations are flagged, but
bump-stop impacts and actual tyre lift-off are not physically simulated.
Eigenvalues check unsaturated linear stability, not a global nonlinear
stability guarantee with force clipping.

MATLAB syntax and independent SciPy checks were used during authoring:
shared-model transfer functions; first-order-hold propagation versus lsim;
output feedthrough; augmented PID versus ODE simulation; force clipping
with/without anti-windup. MATLAB itself was unavailable, so execution of
the MATLAB loader fallback, plotting and export remains to be verified.
