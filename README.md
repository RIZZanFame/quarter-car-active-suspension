# Quarter-car active suspension



https://github.com/user-attachments/assets/ab078e6a-3f9b-44d8-9755-97ccbb58f602


*Passive, LQR and MPC on the irregular road with six random bumps (evaluation seed), drawn with the Mono_ZF damper CAD. Only the LQR loses tyre contact (minimum load −1504 N); MPC keeps 64 N.*


On a 50 mm bump, we can save almost 6 mm of suspension travel with a linear quadratic regulator (LQR). The problem is what happens to the person sitting in the car. The RMS acceleration of the body doubles, and the minimum load on the tyre drops from 2,550 N to 245 N.

Would we make that exchange? With 80 mm of travel available and the passive suspension using only 37.4 mm, we would keep the passive setup for this test. If space were the limiting factor, the answer could change.

We compared four configurations on the same quarter car for our Fundamentals of Control Engineering project at Tongji University. These are the results for the 50 mm bump over a 10 s window.

| Suspension | Peak travel (mm) | RMS body acceleration (m/s²) | Minimum tyre load (N) |
|---|---:|---:|---:|
| Passive | 37.4 | 0.497 | 2,550 |
| Filtered PID | 34.0 | 0.894 | 516 |
| Discrete LQR | 31.5 | 0.995 | 245 |
| Model predictive control (MPC) | 34.9 | 0.967 | 1,184 |

MPC uses the same measurements and weights as LQR. It can account for the tyre load before choosing the force. On this bump it uses an extra 3.46 mm of travel compared with LQR and keeps another 939 N on the tyre at the minimum. On a 10 mm bump the constraints stay inactive and the two controllers give the same response.

The choice of weights matters just as much. In a [separate test](report/tables/mpc_cost_sensitivity.csv) we gave LQR more freedom to use the available travel. On the same 50 mm bump it used 46.1 mm and brought RMS acceleration down to 0.227 m/s². That result is worth checking on other roads before choosing a controller.

[Full results](report/tables/comparison.csv) · [Test conditions](docs/guides/comparison.md) · [Report PDF](report/main.pdf) · [Report build notes](report/README.md) · [Report revision](docs/REPORT_REVISION.md) · [Slides](slides/main.pdf) · [Review record](docs/REVIEW.md)

## Reproduce the comparison

Use a fresh clone. The full run replaces the simulation figures and tables in `report/`. We tested it in MATLAB R2026b with Simulink. Start MATLAB in the repository root and run

```matlab
addpath(genpath('matlab'), 'models', 'tests')
validate_comparison()
validate_controllers(true)
T = run_all();
```

With base MATLAB alone, use `validate_controllers()` and `T = run_all(false);` after the same path setup. This gives you the common comparison across all four configurations. The full run also generates the individual controller studies and Simulink checks.

To find the four rows above in the 473 results, filter the table by design, road and mass.

```matlab
rows = strcmp(T.Design,'shared') & strcmp(T.Road,'bump') & T.Mass_kg == 400;
T(rows, {'Controller','max_travel','rms_accel','min_total_load'})
```

MATLAB reports travel in metres. Multiply by 1,000 to compare it with the table. To see whether the ranking holds, change `'bump'` to `'random'` for the irregular road or `'course20'` for the 480 m course at 20 m/s. The course includes one row per section and a `full` row for the complete run.

We use a 400 kg sprung mass and a 50 kg unsprung mass. The team still needs to confirm [D23 and D24](docs/DECISIONS.md), which cover the model and the common cost in [params.m](matlab/params.m). If you have results from the earlier 300/60 kg model, rerun them before comparing gains or accelerations.

## Verify the checkout

After the full run, execute `python3 tests/check_exports.py` in a terminal at the repository root. It compares all 24 CSV files and the generated LaTeX rows with the committed results. Solver times depend on the computer. Two PDF files can also contain the same curves and differ at the byte level.

The MATLAB checks above compare the two plant formulations, repeat the roads and test the controllers against their limits. One useful check is the mild bump. If LQR and MPC disagree while all constraints are inactive, check the shared cost, sampling time and terminal cost before interpreting a performance difference. The Simulink checks also compare the three block models with the MATLAB calculations.

## Reproduce the state-feedback studies

After setting the MATLAB path, run

```matlab
p = params();
lqrCtrl = lqr_design(p);
mpcCtrl = mpc_design(p);
study = MPC_Group(mpcCtrl);
sensitivity = mpc_cost_sensitivity();
```

Both controllers update the force every 10 ms. The force acts directly on the body, so both costs include the acceleration cross term. MPC tries `mpcActiveSetSolver`, then `quadprog`, then the project's base MATLAB solver. The separate `LQR_Group.m` example assumes continuous feedback and unlimited force. It requires Control System Toolbox.

Open `models/quarter_car_mpc.slx` for MPC. For LQR, run `open_system(build_lqr_model())`. The builder reuses the saved model. If you change the parameters, close the generated model and move its file before rebuilding.

## Run the PID model

With Simulink installed and the path set, run `open_system('models/quarter_car.slx')`. Press **Run** and open **Suspension Response Scope** on the right. The four plots show travel, body acceleration, dynamic tyre load and applied force.

Follow the upper feedback line back to **Filtered PID**. The controller measures only the relative movement between the wheel and the body. To see when the actuator reaches its limit, compare the force the controller requests with the force the plant receives.

![Simulink diagram showing the travel feedback loop, road input and plant measurements](docs/guides/quarter-car-overview.png)

Run `plot_pid_nyquist()` to inspect the unsaturated loop. The left panel of the [Nyquist diagram](report/figures/fig_pid_simulink_nyquist.pdf) shows the minimum distance to the critical point. The arrows on the right follow increasing frequency.

## Animate the suspension CAD

The [CAD package](matlab/cad/README.md) draws the Mono_ZF damper from its STL meshes and moves it with the quarter-car travel. From the repository root in MATLAB, run

```matlab
addpath(genpath('matlab'), 'models', 'tests')
cd('matlab/cad')
avvia_collegamento
```

Set `controllo` in [avvia_collegamento.m](matlab/cad/avvia_collegamento.m) to `'passivo'`, `'PID'`, `'LQR'` or `'MPC'`. The default LQR run shows the 31.5 mm bump response. The saved [sospensione_cad.slx](matlab/cad/sospensione_cad.slx) animates the same motion in Simulink; [crea_modello_simulink.m](matlab/cad/crea_modello_simulink.m) rebuilds it after the saved file is removed. The optional Simscape Multibody variant is untested because that add-on is not installed. The damper stroke, mid-stroke equilibrium and lever ratio are assumptions; see the [CAD notes](matlab/cad/README.md).

## Reproduce the PID checks

```matlab
plantCheck = validate_plant();
ctrl = pid_design(params());
pidCheck = validate_pid(ctrl);
simulinkCheck = validate_simulink_pid();
```

Only the last line needs Simulink. It checks the four `ctrlMode` settings at nominal and reduced force limits. Run `PID_Group(ctrl)` and `run_simulink_pid()` to regenerate the PID tables and figures. We used the nominal bump to tune the gains, so use the independent road to judge how well they carry over. See the [PID workflow](docs/guides/pid-workflow.md).

## Project map

| If you want to check… | Start here |
|---|---|
| Which parameters and signs we used | [Parameters](matlab/params.m) and [plant equations](matlab/plant/) |
| What each controller knows about the road | [Controllers](matlab/controllers/) and [road inputs](matlab/roads/) |
| How the comparison runs | [Tests](tests/), [metrics](matlab/metrics/) and [plots](matlab/plots/) |
| Where the time histories go | [Local results](results/) |
| How to change a Simulink diagram | [Models](models/) and the [PID model builder](models/build_simulink_model.m) |
| How the damper CAD is animated | [CAD package](matlab/cad/README.md) and [saved Simulink model](matlab/cad/sospensione_cad.slx) |
| How to build the documents | [Report instructions](report/README.md) and [slide instructions](slides/README.md) |

After editing the PID layout in the builder, run `build_simulink_model()` to regenerate the saved model.

## Project records

The [requirements](docs/REQUIREMENTS.md) link the work to the [course brief](docs/reference/). The [work plan](docs/WORKPLAN.md), [team roles](docs/TEAM.md), [decisions](docs/DECISIONS.md) and [contributing guide](CONTRIBUTING.md) explain how the five of us divided the project and how to contribute.

This repository contains coursework for December 2026. All rights are reserved. Permission is required for reuse, redistribution or submission elsewhere.
