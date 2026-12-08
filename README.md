# Quarter-Car Active Suspension — PID vs LQR vs MPC

[![last commit](https://img.shields.io/github/last-commit/RIZZanFame/quarter-car-active-suspension?logo=github)](https://github.com/RIZZanFame/quarter-car-active-suspension/commits/main)
[![issues](https://img.shields.io/github/issues/RIZZanFame/quarter-car-active-suspension)](https://github.com/RIZZanFame/quarter-car-active-suspension/issues)
[![Course](https://img.shields.io/badge/course-Fundamentals%20of%20Control%20Engineering-1f6feb)](docs/WORKPLAN.md)
[![Phase](https://img.shields.io/badge/phase-week%201%20%C2%B7%20model%20%26%20setup-orange)](docs/MEETINGS.md)
[![MATLAB](https://img.shields.io/badge/MATLAB%20%2B%20Simulink-required-e16737)](CONTRIBUTING.md#matlab-setup)

Design and comparison of **PID**, **LQR** and **MPC** controllers on one shared quarter-car active
suspension plant, against the passive baseline. Identical tests, metrics and limits for all three,
with reproducible MATLAB/Simulink files.

Project for Fundamentals of Control Engineering · School of Mechanical Engineering, Tongji
University · five-person team · December 2026 · simulation only.

> **Official project title:** *Design and Performance Evaluation of a Two-Degree-of-Freedom
> Quarter-Car Active Vehicle Suspension System — Comparative Analysis of PID, LQR and MPC Strategies
> for Ride Comfort, Road Holding and Dynamic Performance.* The requirements of the official brief
> (29 October 2026) and their traceability to the repository are in
> [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md).

---

## The question this project answers

The lecturer asks for three control systems on the same plant. The interesting part is not
"which controller is best" in the abstract, but **what each controller needs and knows**, and how
each one trades the four conflicting objectives:

| Objective | Signal | Want |
|---|---|---|
| Ride comfort | body acceleration `ẍs` | small |
| Rattle space | suspension travel `zs − zu` | inside ±0.08 m |
| Road holding | dynamic tyre load `kt(zr − zu)` | small, tyre always in contact |
| Actuator effort | force `u` | inside ±2 kN |

The three controllers form a progression in the information they use — this is the thread of the
report and of the presentation:

| Controller | Knows about the plant | Knows about the limits |
|---|---|---|
| **PID** | suspension travel only | nothing — anti-windup only limits the damage |
| **LQR** | the full state | nothing — its force is clipped after it is computed |
| **MPC** | the full state **plus** a prediction of the future | everything — limits are part of the design |

**Working hypothesis to verify:** without saturation, LQR and MPC behave almost identically; when the
force or travel limits are reached, MPC degrades least. A justified trade-off or a documented failure
is also a valid result.

---

## Quick start

```bash
git clone https://github.com/RIZZanFame/quarter-car-active-suspension.git
cd quarter-car-active-suspension
```

In MATLAB, from the repository root (`matlab -sd "$PWD"`):

```matlab
addpath(genpath(pwd));   % put every project folder on the MATLAB path
p = params();            % every physical and tuning value is defined here
plantCheck = validate_plant();
ctrl = pid_design(p);    % filtered PID, saturation and anti-windup
pidCheck = validate_pid(ctrl);
results = PID_Group(ctrl); % regenerate the nominal PID results and report artifacts
open_system('plant/quarter_car.slx');
simulinkCheck = validate_simulink_pid(); % nominal and reduced-limit Simulink regression
```

> **Current state (8 December 2026).** The shared plant, displacement-form cross-check, raised-cosine
> road, base-MATLAB PID and generated Simulink PID workflows are implemented and cross-validated.
> `run_test.m`, `run_all.m`, LQR and MPC remain deliberate `TODO` stubs, so a complete three-controller
> comparison cannot yet be reproduced. The nominal PID bump is used for both tuning and evaluation
> and is therefore in-sample evidence.

* Base MATLAB is sufficient for the plant checks and script-based PID workflow. Simulink is required
  only for `quarter_car.slx` and its regression test. MATLAB + Simulink + Control System Toolbox remain
  the target environment for the complete comparison.
* Model Predictive Control Toolbox is expected; if it is not licensed, the MPC is implemented
  by hand (`quadprog`) — see the fallback in [docs/WORKPLAN.md](docs/WORKPLAN.md#risks-and-fallbacks).
* The exact MATLAB version and toolbox availability are recorded in
  [docs/DECISIONS.md](docs/DECISIONS.md#open-points-to-confirm-on-3-december).

---

## Repository map

The layout follows the project's working rules: **one plant, one parameter file, controllers as
separate plug-ins, one test bench, generated results.**

| Path | Contents | Owner |
|---|---|---|
| [`params.m`](params.m) | The **only** place where numbers are defined | Person 1 |
| [`plant/`](plant/) | `build_plant.m` (brief's state representation), `quarter_car_displacement.m` (cross-check), `validate_plant.m`, `model1.m` (wrapper), `quarter_car.slx`, `build_simulink_model.m`, `quarter_car_pid_init.m` | Person 1 |
| [`roads/`](roads/) | `make_bump.m`, `make_random_road.m` (fixed seeds), `bump_road.m` (compatibility wrapper) | Person 5 |
| [`controllers/`](controllers/) | `pid_design.m`, `PID_Group.m` (nominal PID simulation/export), `lqr_design.m`, `mpc_design.m`, shared `weights.m` | Persons 4–5, 2, 3 |
| [`tests/`](tests/) | `validate_pid.m`, `validate_simulink_pid.m`; `run_test.m` and `run_all.m` remain common-harness stubs | Person 5 |
| [`metrics/`](metrics/) | `compute_metrics.m` — RMS/peak metrics and limits checks | Person 5 |
| [`plots/`](plots/) | `make_figures.m` — every figure in the report, generated from saved results | Person 5 |
| [`results/`](results/) | Generated `.mat`/`.csv` from `run_all` — **never edited by hand**, not committed | — |
| [`report/`](report/) | Report sources (`main.tex` + `sections/`), committed figures (`report/figures/`) and tables (`report/tables/`) | Person 1 + all |
| [`slides/`](slides/) | Presentation source | P2–P4 + all |
| [`docs/`](docs/) | Official requirements and traceability, work plan, team and ownership, decision log, meeting notes, reference material, set-up report | Person 1 |

---

## Team and ownership

| Person | Team | Role | Main ownership |
|---|---|---|---|
| **Person 1** | State-space | Model owner, MPC support, report editor | State-space model, parameter file, passive baseline; MPC support from week 2; assembles the report |
| **Person 2** | State-space | LQR lead | Cost and normalisation, gains, weight sweep, LQR tests; **freezes Q and R** for LQR *and* MPC |
| **Person 3** | State-space | MPC lead | MPC design, constraints, horizons, LQR-equivalence check, MPC tests (key: saturation) |
| **Person 4** | PID | PID design lead | Force→travel transfer function, tuning, poles and margins; frequency-response test for all controllers |
| **Person 5** | PID | PID implementation, test-bench owner | PID with derivative filter and anti-windup; shared roads, metrics, logging, comparison tables and figures |

Roles, dependencies and the map from "Person *n*" to GitHub accounts live in
[docs/TEAM.md](docs/TEAM.md).

---

## Roadmap and gates

Weeks run Monday to Sunday; the plan was agreed on 3 December 2026.

| Week | Dates | Goal | Gate |
|---|---|---|---|
| **1** | Thu 3 – Sun 6 Dec | Set-up and model | **6 Dec** — one shared passive model validated; test-bench interface agreed |
| **2** | Mon 7 – Sun 13 Dec | Controller design | **10 Dec** — all three controllers running and stable; **13 Dec** — gains frozen, interfaces verified |
| **3** | Mon 14 – Sun 20 Dec | Final tests and robustness | **17 Dec** — nominal comparison complete; **20 Dec** — all technical results complete, no new simulations after this |
| **4** | Mon 21 – Sun 27 Dec | Writing | **23 Dec** — full report and slides drafted; 24–26 Dec is contingency only |
| **5** | Mon 28 – Thu 31 Dec | Review and submission | **29 Dec** — submission-ready package approved by all five |

Full task breakdown per person and per week: [docs/WORKPLAN.md](docs/WORKPLAN.md#5-weekly-roadmap).
Meeting calendar and minutes: [docs/MEETINGS.md](docs/MEETINGS.md).

---

## How we work

Short version — the long version is in [CONTRIBUTING.md](CONTRIBUTING.md):

* **Every number lives in [`params.m`](params.m).** No magic numbers in controllers or tests.
* **`results/` is generated, never edited by hand.** Figures and tables in the report are produced
  by `plots/make_figures.m` from saved results, with fixed random seeds.
* **Branch, then pull request.** `<person>/<topic>` branches → `main`, one reviewer from the *other*
  team, linked issue. No direct pushes to `main` once the team has joined.
* **Every controller obeys the same interface** (`run_test` → identical log struct), so comparisons
  are fair by construction.
* **Public repository:** no personal data, no student IDs, no private lecturer correspondence.

Working on the project? Start with [CONTRIBUTING.md](CONTRIBUTING.md).

---

## Deliverables

| Item | Content | Owner |
|---|---|---|
| Report (12–16 pages + appendix) | §1 Introduction (§1), §2 Modelling, §3 PID, §4 LQR, §5 MPC, §6 Nominal comparison, §7 Robustness, §8 Discussion | Person 1 assembles; section owners in [docs/WORKPLAN.md](docs/WORKPLAN.md#8-report-and-slides) |
| Slides (10–12) | One figure per claim | P2–P4, all review |
| Code + Simulink model | `run_all.m` reproduces every figure | Person 5 + all |
| Parameter file + README | This file, frozen and reproducible | Person 5 |
| Submission package | Report + slides + scripts + Simulink model + `params.m` + README, due **29 Dec 2026** | All five |

---

## Reference

* The official project brief (Tongji University, 29 October 2026) is the authoritative requirements
  document; a redacted copy is in [docs/reference/](docs/reference/), with traceability in
  [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md).
* Parameters and plant structure follow the MathWorks *Active Suspension Control Design* example
  named in the brief (see [docs/reference/README.md](docs/reference/README.md)); the force limit and
  travel envelope are agreed simulation limits, not hardware limits.
* The original work plan (PDF, shared in the group chat) is transcribed, with all tables and dates,
  into [docs/WORKPLAN.md](docs/WORKPLAN.md). Add the PDF to `docs/reference/` when convenient.
* The project set-up and collaboration report (LaTeX source and compiled PDF):
  [docs/project-setup/](docs/project-setup/) — scope, repository architecture, interfaces,
  verification evidence and open points.
* The technical report itself is LaTeX in [report/](report/): `latexmk -pdf main.tex` from that
  folder. The title page reads the student list from `report/metadata.tex`, which is git-ignored —
  copy [report/metadata.example.tex](report/metadata.example.tex) first. Names, student IDs and
  e-mail addresses must never enter the repository
  ([docs/DECISIONS.md](docs/DECISIONS.md) D09, D17).

---

## Academic use

This repository contains coursework produced by a five-person student team for the *Fundamentals of
Control Engineering* project (December 2026). It is public for collaboration and reproducibility
within the team. All rights are reserved: no license is granted for reuse, redistribution or
submission elsewhere. If you are not a team member, please do not copy this work.
