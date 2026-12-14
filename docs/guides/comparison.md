# Shared four-controller comparison

[Run instructions](../../README.md#reproduce-the-comparison) · [All rows](../../report/tables/comparison.csv) · [Candidate scores](../../report/tables/tuning_sweep.csv)

## Inputs and windows

The 1 ms RK4 loop uses the same road velocity and starts at rest. The passive and filtered PID paths act continuously. LQR and MPC sample every 10 ms with zero-order hold. The solver sees the current state with no preview. The actuator clips at 2 kN. Exceeding 80 mm or reaching zero contact load invalidates the operating point. These checks do not model impact or wheel separation.

The three 10 s bump tests start at 1 s and last 250 ms. Heights are 10, 50 and 100 mm. The 30 s irregular road uses 0.5–20 Hz components with amplitude proportional to inverse frequency, a 1 s fade-in and 10 mm RMS after the fade. The speed column on this time-defined road is the nominal reference speed.

The mixed course uses the following distances. Windows last from the first to the last distance divided by speed, with state carried across boundaries.

| Section | Window (m) | Excitation |
|---|---:|---|
| Broad hump | 0–80 | 50 mm high over 12 m, starts at 25 m |
| Paired bumps | 80–160 | 35 mm high over 4 m, start at 105 and 111 m |
| Pothole | 160–240 | 40 mm deep over 5 m, starts at 185 m |
| Smoother road | 240–360 | 0.3 times reference roughness |
| Rougher road | 360–480 | Reference roughness |

The first four events are raised cosines. Reference roughness comes from a 24 s realization at 20 m/s, with 10 m tapers at each section boundary. Actual section RMS can differ from the reference. The spatial profile is fixed at 15, 20 and 30 m/s, with time derivatives scaled by speed. Each speed is crossed with 320, 400 and 520 kg. No gain or prediction matrix is redesigned with mass.

## Controller selection

The baseline uses the D23/D24 working values. The separate search scores five candidates per controller using the same normalised mean-square cost on the 50 mm bump and the 20 m/s design course, with equal case weights and 100 added per failed case before averaging. Only seed 20261203 enters selection. The winning indices are locked before generating the evaluation roads with seed 20261220. Deterministic bumps repeat across seeds. They test design performance, not independent generalisation.

The PID winner retains the original gains. Doubling the acceleration term wins the separate LQR and MPC searches. The common baseline remains unchanged. The course rows use both sets of designs. Only the baseline is used for the frequency, single-bump and 30 s random-road cases. The small gain grid cannot establish a global optimum.

## Outputs

- `run_test([],road,p)` gives the passive log. Pass a design struct for PID, LQR or MPC. The common fields are t, road, road_velocity, x (4 by N), accel, travel, tyre_deflection, force_requested, force_applied, solve_time, exitflag and meta. The last two solver arrays are empty outside MPC. The checksum covers the plant/settings struct. Design, controller and seed identify the run.
- `comparison.csv` has 473 rows including one no-anti-windup diagnostic. SI units apply. RMS and fractions are integrated over time. A saturation fraction of 0.01 means 1% at the limit. Recovery uses the sample after the last post-bump acceleration above 0.1 m/s². NaN means no single bump, Inf means no observed recovery. The minimum load is static load minus the largest signed tyre term.
- `baseline_cost.csv` stores the 5-by-5 block matrix [Q N; N' R]. The discrete stage multiplies this matrix by the sampling period. `baseline_design.csv` records the gains and first complementary-sensitivity bandwidth. `linear_poles.csv` covers three masses and unconstrained linearizations only.
- `frequency.csv` gives travel gain in m/m and acceleration gain in (m/s²)/m for a sinusoidal road. The sampled response uses the exact held input at each update. LQR and free MPC overlap. The plant locus uses positive proportional travel feedback gains with negative feedback.
- `results/comparison.mat` holds both course profiles, raw nominal histories, the metric rows, sweep and frequency data. All other histories can be reconstructed with the recorded settings and windows.

## Export map

| Generator | Evidence |
|---|---|
| `make_figures` | All shared bump, force, road, saturation, mass, frequency, course, LQR sweep and plant locus PDFs |
| `PID_Group` | Nominal PID bump and frequency PDFs, gains, poles, metrics and stability tables |
| `run_simulink_pid` | Simulink overview, Nyquist, saturation and robustness figures, four Simulink CSVs |
| `MPC_Group` | MPC bump, equivalence, road, mixed-bump road and saturation PDFs, design, poles, metrics and measured timings |
| `mpc_cost_sensitivity` | Shared and Bryson cost comparison table and PDF |
| `write_comparison_table` | Generated LaTeX rows from the common comparison |

The emblem and the two original mechanical illustrations are source assets. Numerical checks use absolute or relative tolerance 1e-8, with 1e-3 for the original Simulink PID tables, exact flags and a separate timing sanity check. A regenerated solver timing is a measurement of the current host.
