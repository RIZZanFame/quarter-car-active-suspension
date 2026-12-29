# Individual LQR Comfort | review draft

**Review only.** The controller violates the operating envelope in 182 of 1500 extra tests. MATLAB and Simulink execution is pending. The default comparison, shared LQR, PID, MPC and report stay unchanged.

## Why test another design?

At a bump, the wheel can rise while the body stays relatively still. This uses more travel but transmits less acceleration to the passengers. The original 5 mm cost scale strongly penalises that motion, even though the travel limit is 80 mm. At 400 kg on the 50 mm bump the shared controller reduces travel from 37.4 to 31.5 mm but increases RMS acceleration from 0.497 to 0.995 m/s². The previous individual LQR gives 0.776 m/s². The proposed design gives 0.404 m/s² with 40.8 mm of travel.

The four cost multipliers set the priorities. The sprung mass determines the dynamics. The road and speed supply the disturbance. The controller sees travel, body velocity, tyre deflection and wheel velocity. The unchanged design routine includes the state–force cross term because body acceleration depends directly on force. MPC can anticipate constraints in its prediction. A guarded LQR is a different law, so the shared small-bump LQR–MPC equivalence test applies only to the common baseline.

At 400 kg and 20 m/s on the reference course, the historical LQR gives 1.11050 m/s² and the proposal 0.822 m/s². At 30 m/s, the proposal retains contact but its acceleration of 1.315 m/s² exceeds passive at 1.146 m/s². The report describes the original design. Keep both sets of results separate until review.

## Selection

The first five candidates retain their original cost multipliers. Candidate 6 uses [0.039, 1, 3.13, 1.756] in travel, acceleration, tyre, force order. At 400 kg the resulting linear gain is approximately [3355.47, 2160.88, 9793.82, 378.82]. The effective travel scale is 25.3 mm instead of 5 mm. Physical limits stay unchanged.

With the review flag enabled, the returned sweep retains the common score for comparison. Individual LQR rejects candidates with any invalid run over three masses times seven tuning cases (three bumps, random road and three speeds). It then minimises mean RMS body acceleration over those 21 runs. Only candidate 6 qualified in the independent calculation. Random road with added bumps is a separate stress test. Including that stress family in selection would disqualify all six on the tuning seed. The selected design should not be claimed to minimise the common score.

## Control law

The nominal gain stays fixed across vehicle loads. At 100 Hz the controller adds an asymmetric dead-band correction based on the four states and the last change in tyre deflection. A second correction opposes large travel projected from the current relative velocity. This projection uses no future road samples. Both corrections vanish near rest. Parameters are empirical and specific to the 10 ms controller. They were searched numerically with acceleration and limit penalties on tuning profiles and development seeds, including 10001–10050 and 20001–20100. The reference road was inspected during development. Fresh seeds 30001–30100 are the separate robustness check.

The 2 kN actuator saturation is applied after both corrections. Only applied force enters the dynamics and acceleration. Neither travel nor load is clipped. This is a nonlinear extension of LQR. The poles describe local stability only. The load correction is sensitive to measurement noise, which is absent here. The model does not guarantee contact, does not simulate recontact and does not model actuator slew.

## Validation in MATLAB

From the repository root on a clean working copy, run

```matlab
addpath(genpath('matlab'),'tests','models')
T = validate_lqr_comfort();
validate_comparison()
validate_controllers(true)
validate_simulink_lqr(true)
p = params();
nominal = {[],pid_design(p),lqr_design(p),mpc_design(p)};
[trial,sweep] = select_controllers(p,nominal,true);
assert(isfield(trial{3},'comfort'))
% Longer stress campaign, retaining every invalid row
R = validate_lqr_comfort(30001:30100);
disp(R(~R.ok,:))
% Keep stress failures visible. Applied force remains a hard constraint.
extra = R(R.Seed~=p.road.seed_eval,:);
assert(height(extra)==1500 && all(extra.peak_force<=p.force_max))
disp(groupsummary(extra,{'Road','Mass_kg'},'sum','ok'))
% Optional dense mass check on the reference roads
M = validate_lqr_comfort([],320:520);
assert(height(M)==1608 && all(M.ok))
```

OldRMS is left empty (NaN) for invalid historical runs and extra seeds. The existing default model is reused. The guarded model is generated separately by build_lqr_model(true). Use a fresh model when testing structural changes. The optional Simulink comparison retains both existing checks and adds the guarded 100 mm bump. Extra-seed failures remain visible without suppressing the table.

## Interpreting the comparison

The project logs an invalid operating point when travel exceeds 80 mm or contact load reaches zero. Keep these rows in the stress results. A command above 2 kN is a saturation event. Applied force above 2 kN would be an implementation failure.

The [shared comparison](../../report/tables/comparison.csv) has 19 full reference runs per suspension. The passive, PID, shared LQR and MPC designs lose contact in 2, 5, 5 and 3 runs respectively. None exceeds 80 mm. Restricting the proposed design to those same 19 inputs gives 19 valid runs in the independent calculation. The proposed design has different priorities and extra feedback, so this comparison cannot isolate the effect of the LQR algorithm.

## Independent numerical checks before MATLAB review

The Python/C replica matched RMS acceleration, peak travel and minimum load in 28 stored full-run LQR rows to within 1e-8 in SI units. On seed 20261220 the previous design passed 16 of 24 operating points, the new linear core 18 and guarded Comfort 24. The 400 kg 50 mm bump gives 0.40447 m/s² RMS, 40.758 mm peak travel and 509.12 N peak force. The 320 kg 100 mm bump leaves only 126 N contact load. On the 320 kg 30 m/s course the raw command peaks at 7265 N and clips for 1.125% of the run.

Fresh seeds passed 300/300 at 15 m/s, 300/300 at 20 m/s, 293/300 at 30 m/s and 300/300 on the irregular road. Added random bumps passed only 125/300. In particular, 18/100 passed at 320 kg on those combined profiles. All seven failed 30 m/s runs lost contact. In the combined tests, 133 lost contact and 83 exceeded travel, with 41 overlapping. These are simulated failures, not evidence that every possible controller would fail. Results after predicted contact loss are diagnostic only. MATLAB and Simulink execution remains pending.

### Extra profiles by sprung mass

Each cell counts valid cases out of 100. These profiles are separate from the 19 shared cases. There are no PID or MPC results for this additional campaign.

| Profile | 320 kg | 400 kg | 520 kg |
|---|---:|---:|---:|
| Course, 15 m/s | 100 | 100 | 100 |
| Course, 20 m/s | 100 | 100 | 100 |
| Course, 30 m/s | 94 | 99 | 100 |
| Random road | 100 | 100 | 100 |
| Random road with bumps | 18 | 46 | 61 |

The separate mass sweep used 201 integer masses from 320 through 520 kg and the same eight reference profiles. All 1608 runs stayed within the envelope, including the original 24. This checks mass sensitivity on fixed inputs. The minimum residual load of 126 N leaves little margin.
