# Quarter-car active suspension

This Tongji University control engineering project studies how actuator feedback affects ride comfort, suspension travel and tyre loading in a two-degree-of-freedom quarter car. The working example compares a passive suspension with a filtered PID controller on a raised-cosine bump. The LQR, MPC and independent-road comparisons are planned work.

## Run the model

From the repository root in MATLAB with Simulink installed, run the following commands. The model loads its plant, road and controller parameters when simulation starts.

```matlab
addpath(genpath(pwd))
open_system('models/quarter_car.slx')
```

Press **Run**, then double-click **Suspension Response Scope** on the right of the main diagram. Its four plots show suspension travel (m), body acceleration (m/s²), dynamic tyre load (N) and applied actuator force (N) over the simulation.

Follow the applied force from **Filtered PID** into **Quarter-Car Plant**. Suspension travel returns along the upper feedback line. The controller records both requested and applied force so you can see when the actuator saturates.

![Simulink diagram showing the travel feedback loop, road input and plant measurements](docs/guides/quarter-car-overview.png)

Run `plot_pid_nyquist()` after the path setup above to open the nominal unsaturated PID Nyquist diagram. The left panel marks the minimum distance to the critical point. The right panel follows the mechanical response, with arrows pointing toward increasing positive frequency. [View the diagram](report/figures/fig_pid_simulink_nyquist.pdf)

## Reproduce the PID checks

```matlab
plantCheck = validate_plant();
ctrl = pid_design(params());
pidCheck = validate_pid(ctrl);
simulinkCheck = validate_simulink_pid();
```

The first two checks require base MATLAB. The Simulink check compares the Rajamani-form block diagram (`ctrlMode` 0–3) with the MATLAB implementation at nominal and reduced actuator limits. To regenerate the PID figures and CSV tables used by the report, run `PID_Group(ctrl)` and `run_simulink_pid()`. The nominal bump is also the tuning input. [PID workflow](docs/guides/pid-workflow.md)

## Project map

| Location | What to open |
|---|---|
| [models/](models/) | The Simulink diagram, its initialization function and the MATLAB builder that regenerates the diagram |
| [matlab/params.m](matlab/params.m) | Shared masses, stiffnesses, damping, force limit, road settings and controller tuning settings |
| [matlab/plant/](matlab/plant/) | State equations, sign conventions and validation of the two plant formulations |
| [matlab/controllers/](matlab/controllers/) and [matlab/roads/](matlab/roads/) | Controller design, PID simulation and road inputs |
| [tests/](tests/) | Executable PID regressions and the planned common comparison harness |
| [matlab/metrics/](matlab/metrics/) and [matlab/plots/](matlab/plots/) | Interfaces reserved for the common comparison |
| [results/](results/) | Local simulation outputs, grouped by run |
| [report/](report/) | Technical report, build instructions, figures and tables |
| [docs/](docs/) and [slides/](slides/) | Course requirements, work plan, decisions and presentation outline |

Edit the diagram layout in [build_simulink_model.m](models/build_simulink_model.m) and run `build_simulink_model()` to regenerate the saved model. The [technical report](report/main.tex) builds with `latexmk -pdf main.tex` from the report directory.

## Project records

The [requirements](docs/REQUIREMENTS.md) trace the project to the [course brief](docs/reference/). The [work plan](docs/WORKPLAN.md), [team roles](docs/TEAM.md), [decisions](docs/DECISIONS.md) and [contributing guide](CONTRIBUTING.md) document the team's scope and workflow.

This repository contains coursework produced by a five-person team for Fundamentals of Control Engineering, December 2026. All rights are reserved. Permission is required for reuse, redistribution or submission elsewhere.
