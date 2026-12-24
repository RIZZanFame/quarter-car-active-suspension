# Work plan — Quarter-car active suspension

> **Scope source.** The *official project brief* (`final_project_control_suspension.pdf`, School of
> Mechanical Engineering, Tongji University, 29 October 2026) is the authoritative requirements
> document. A redacted copy is in [`docs/reference/`](reference/README.md); the requirements
> traceability is in [`docs/REQUIREMENTS.md`](REQUIREMENTS.md). This work plan is the team's
> execution plan and implements that brief.
>
> **Schedule source.** Transcribed from the agreed work plan PDF (`Active Suspension Control Project
> – Work Plan`, 3 December 2026, shared in the group chat): dates, gates, roles and tasks.
>
> **Status — 24 December 2026.** The shared model, controllers, comparison and report are
> complete. The repository carries the supplied 46-page report version
> ([revision record](REPORT_REVISION.md)), and the suspension CAD animation was added
> under [`matlab/cad/`](../matlab/cad/README.md). The plan below is retained as the
> execution record; where its page target or section numbers differ from the report,
> the report and its [README](../report/README.md) are current.

| | |
|---|---|
| **Official title** | Design and Performance Evaluation of a Two-Degree-of-Freedom Quarter-Car Active Vehicle Suspension System — Comparative Analysis of PID, LQR and MPC Strategies for Ride Comfort, Road Holding and Dynamic Performance |
| **Course** | Project for Fundamentals of Control Engineering — School of Mechanical Engineering, Tongji University |
| **Team** | 5 students — PID team (Persons 4–5), state-space team for LQR and MPC (Persons 1–3) |
| **Period** | 3–31 December 2026 · submission-ready target **29 December** |
| **Effort** | ≈ 25–30 h per person |
| **Tools** | MATLAB/Simulink, Control System Toolbox, Model Predictive Control Toolbox |

---

## 1. Objective and scope

The official brief requires a study organised in five parts: (1) mechanical system modelling and
dynamic analysis, (2) design and development of the three control strategies, (3) numerical
implementation and simulation, (4) comparative performance and robustness analysis, and
(5) conclusions and engineering implications. The mapping to report chapters and work packages is in
[`docs/REQUIREMENTS.md`](REQUIREMENTS.md), and the report structure in §8 follows it.

The lecturer requires three control systems. The project compares **PID, LQR and MPC on one shared
quarter-car plant**, against a passive baseline. The engineering question is how each controller
trades **ride comfort (body acceleration)** against **suspension travel**, **tyre loading (road
holding)** and **actuator effort**, and what each controller needs in terms of measured information
and knowledge of physical limits.

### Mandatory scope

- One two-degree-of-freedom, fourth-order linear plant, shared by all controllers.
- **Passive baseline:** the same plant with actuator force set to zero. It is the reference for every
  metric and does not count as one of the three controllers.
- **Controller 1 – PID** on suspension travel, with derivative filter and anti-windup.
- **Controller 2 – LQR** with full-state feedback.
- **Controller 3 – MPC** with explicit force and travel constraints.
- Identical tests, metrics and limits for all three; a report, slides and reproducible MATLAB/Simulink
  files.

### Modelling assumptions (state them in the report)

- **Ideal force actuator:** the requested force is applied instantly (before saturation).
- **Linear** spring, damper and tyre; the tyre always stays in contact with the road. If the total
  tyre load becomes non-positive, flag that the linear contact model is no longer valid.
- **Simulation-only work.** No hardware is built.

### The storyline of the comparison

The three controllers form a progression in the information they use. This is the thread of the
report and of the presentation:

| Controller | What it knows about the system | What it knows about the limits |
|---|---|---|
| **PID** | suspension travel only | nothing (anti-windup only limits the damage) |
| **LQR** | the full state | nothing: its force is clipped after it is computed |
| **MPC** | the full state plus a prediction of the future | everything: limits are part of the design |

**Expected conclusion, to be verified:** without saturation MPC and LQR behave almost identically;
when the force or travel limits are reached, MPC degrades least. A justified trade-off or a
documented failure is also a valid result.

---

## 2. System structure

The quarter-car model represents one corner of the vehicle: the sprung body mass, the unsprung wheel
mass, the suspension spring and damper, the tyre stiffness, and an actuator between the two masses.
The actuator applies equal and opposite forces to body and wheel. The road profile is the
disturbance.

### 2.1 Parameters (one shared parameter file)

| Symbol | Meaning | Value |
|---|---|---|
| $m_s$ | Sprung mass (a quarter of the body) | 400 kg |
| $m_u$ | Unsprung mass (wheel, hub, brake) | 50 kg |
| $k_s$ | Suspension spring stiffness | 20 000 N/m |
| $b_s$ | Suspension damping | 2 000 N·s/m |
| $k_t$ | Tyre vertical stiffness | 250 000 N/m |
| $u$ | Actuator force (control input) | limit ±2 000 N |
| $z_s - z_u$ | Suspension travel | envelope ±0.08 m |
| $z_r$ | Road displacement (disturbance) | – |

Parameters of the group model file `model1.m` (`mb` = 400 kg, `mw` = 50 kg, `bs` = 2 000 N·s/m,
`ks` = 20 000 N/m, `kt` = 250 000 N/m), proposed on 13 Dec (DECISIONS.md D23) in place of the
MathWorks example set (300 kg / 60 kg / 1 000 N·s/m / 16 000 N/m / 190 000 N/m, D02, superseded); the
official brief uses the notation $m_s$, $m_u$, $b_s$. **The force and travel limits are illustrative simulation limits, to be
agreed on 3 December.**

> In the repository these numbers exist **only** in [`params.m`](../matlab/params.m).

### 2.2 Equations of motion

Displacements are deviations from static equilibrium, positive upwards, in SI units. Measuring from
equilibrium cancels gravity from the equations.

$$
\begin{aligned}
m_s\,\ddot z_s &= -k_s(z_s-z_u) - b_s(\dot z_s-\dot z_u) + u \\
m_u\,\ddot z_u &= \phantom{-}k_s(z_s-z_u) + b_s(\dot z_s-\dot z_u) - k_t(z_u-z_r) - u
\end{aligned}
$$

Spring, damper and actuator forces appear with opposite signs in the two equations (action and
reaction). The road enters only the wheel equation, through the tyre.

### 2.3 State-space form

The official brief prescribes Rajamani's state representation. With

$$
x_1 = z_s - z_u \ (\text{suspension deflection}),\qquad
x_2 = \dot z_s,\qquad
x_3 = z_u - z_r \ (\text{tyre deflection}),\qquad
x_4 = \dot z_u,
$$

the state vector is $x = [x_1, x_2, x_3, x_4]^T$, the control input is $u \equiv F_a$, and the
disturbance is the **road velocity** $\dot z_r$:

$$
\dot x = A x + B u + L \dot z_r
$$

$$
A = \begin{bmatrix}
0 & 1 & 0 & -1\\
-\tfrac{k_s}{m_s} & -\tfrac{b_s}{m_s} & 0 & \tfrac{b_s}{m_s}\\
0 & 0 & 0 & 1\\
\tfrac{k_s}{m_u} & \tfrac{b_s}{m_u} & -\tfrac{k_t}{m_u} & -\tfrac{b_s}{m_u}
\end{bmatrix},\qquad
B = \begin{bmatrix} 0\\ \tfrac{1}{m_s}\\ 0\\ -\tfrac{1}{m_u} \end{bmatrix},\qquad
L = \begin{bmatrix} 0\\ 0\\ -1\\ 0 \end{bmatrix}
$$

The road enters the model **through its velocity** $\dot z_r$: a displacement profile $z_r(t)$ is
integrated once before it can drive the plant, and the tyre deflection $x_3$ is a state. Keep
**B and L separate** — the controller can command only $u$, never the road.

> **Why this form and not the displacement form?** The earlier draft used
> $x = [z_s, \dot z_s, z_u, \dot z_u]^T$ with $z_r$ as the disturbance, as in the MathWorks
> robust-control example. Both describe the same plant with the same eigenvalues and transfer
> functions, but the official brief specifies the form above, so the repository adopts it as primary
> and documents the equivalence ([`docs/REQUIREMENTS.md`](REQUIREMENTS.md) §4). The two models must
> agree numerically at the 6 December gate.

### 2.4 Outputs and logged signals

| Output | Expression | Meaning |
|---|---|---|
| Body acceleration | $\ddot z_s = C_a x + D_a u$ | Ride comfort. Compute from the equations, **not** by numerical differentiation. |
| Suspension travel | $x_1 = z_s - z_u$ | Rattle space, envelope ±0.08 m |
| Dynamic tyre load | $\Delta F_t = k_t x_3 = k_t(z_u-z_r)$ | Road holding |
| Total tyre load | $F_t = (m_s+m_u)g + \Delta F_t$ | Must stay positive (contact) |
| Actuator force | $u$ requested and $u$ applied | Effort and saturation |

with

$$
C_a = \begin{bmatrix} -\tfrac{k_s}{m_s} & -\tfrac{b_s}{m_s} & 0 & \tfrac{b_s}{m_s}\end{bmatrix},
\qquad D_a = \tfrac{1}{m_s}
$$

Because $x_3$ is a state, the dynamic tyre load is simply $k_t x_3$; the road displacement needed for
plots is obtained by integrating the road velocity $\dot z_r$ once.

Every simulation logs: **time, road displacement and road velocity, the four states, body
acceleration, suspension travel, tyre deflection, requested and applied force.**

### 2.5 Reference checks for model validation

| Check | Expected value |
|---|---|
| Body mode (body bounce) | ≈ **1.10 Hz**, damping ratio ≈ 0.32 (uncoupled estimate $\sqrt{k_s/m_s}$ ≈ 1.13 Hz) |
| Wheel mode (wheel hop) | ≈ **11.5 Hz**, damping ratio ≈ 0.28 (uncoupled estimate $\sqrt{(k_s+k_t)/m_u}$ ≈ 11.7 Hz) |
| Force-to-travel transfer function | $G_y(s) = \frac{(m_s+m_u)s^2 + k_t}{\Delta(s)}$: undamped zeros at ≈ **3.75 Hz** |
| Road-to-body transfer function (passive) | $Z_s/Z_r = \frac{k_t(b_s s + k_s)}{\Delta(s)}$: two peaks at the two modes |

$$
\Delta(s) = m_s m_u s^4 + (m_s+m_u)b_s s^3 + \big[(m_s+m_u)k_s + m_s k_t\big]s^2 + b_s k_t s + k_s k_t
$$

is the common denominator. At the zeros of $G_y$ the actuator cannot change the suspension travel:
body and wheel move together on the tyre. **Discuss this in the PID section.**

In the state-space model the road enters as velocity $\dot z_r$; the road-to-body displacement
response above is recovered by integrating the input once, and the validation compares both
formulations. These targets are checked in [`matlab/plant/README.md`](../matlab/plant/README.md).

---

## 3. The three controllers

| | PID | LQR | MPC |
|---|---|---|---|
| **Measured signals** | Suspension travel | Full state (4 states) | Full state (4 states) |
| **Design basis** | Transfer function force → travel | State space, quadratic cost | Discrete state space, same cost as LQR, constraints |
| **Main design work** | Reference 0, error $e=-y$. Root locus / Bode, documented tuning, derivative filter, anti-windup on ±2 kN | Controllability check. Normalised Q and R (Bryson's rule). $u=-Kx$. Small weight sweep to choose a compromise | Discretise ($T_s$ = 5–10 ms). Horizon ≈ 1 s. Force constraint ±2 kN and travel constraint ±0.08 m. Same Q, R as LQR |
| **Required evidence** | Controller diagram, numerical gains and filter, tuning explanation, closed-loop poles, loop margins | Numerical K, Q, R (and N if used), weight rationale, closed-loop poles | $T_s$, horizons, weights, constraints; check of equivalence with LQR when no constraint is active; computation time per step |
| **Typical pitfall** | Lower travel does not mean lower body acceleration | Acceleration in the cost creates a state–input cross term N: use `lqr(A,B,Q,R,N)` or `lqry` | Sampling too slow for the 11.5 Hz wheel mode; horizon shorter than the body-mode period (≈ 0.9 s) |

### 3.1 PID

- Controlled output $y = z_s-z_u$, reference zero. Derive $G_y(s)$ and use it for the design.
- Use a documented tuning approach (root locus or loop shaping), then evaluate the comfort/travel
  trade-off over a few gain sets.
- Derivative filter (first-order, time constant chosen from the wheel-mode frequency); anti-windup
  (clamping or back-calculation) for the ±2 kN limit.

### 3.2 LQR

- Check controllability (or stabilisability) of $(A,B)$.
- Start with a state-weighted cost: travel, tyre deflection and velocities in Q, force in R.
  Normalise each term by its maximum acceptable value squared (e.g. $1/0.08^2$ for travel,
  $1/2000^2$ for force).
- Evaluate body acceleration afterwards. If it is added to the cost,
  $\ddot z_s = C_a x + D_a u$ produces a cross term:
  $Q \mathrel{+}= q\,C_a^T C_a$, $R \mathrel{+}= q\,D_a^2$, $N = q\,C_a^T D_a$.
- State clearly that LQR receives more information than the travel-feedback PID, and discuss what
  sensors or estimator a real car would need.

### 3.3 MPC

- Discretise the plant with $T_s$ = 5–10 ms (at least about 10 samples per wheel-mode period).
- Prediction horizon about 1 s (longer than the body-mode period), control horizon 10–20 steps.
- Use the **same normalised Q and R as the final LQR**, so that the comparison is fair.
- Constraints: $|u| \le 2\,000$ N (manipulated variable) and $|z_s-z_u| \le 0.08$ m (output). Treat
  the road as an unmeasured disturbance in the baseline version.
- **Validation step:** on a small bump, where no constraint is active, MPC must reproduce the LQR
  response. This proves the implementation is correct.
- For the frequency-response test, use the unconstrained (linear) MPC controller.

MATLAB starting point (MPC):

```matlab
plant = setmpcsignals(ss(A,[B E],C,0),'MV',1,'UD',2);
mpcobj = mpc(plant, 0.01, 100, 10);   % Ts, prediction and control horizons
mpcobj.MV.Min = -2000; mpcobj.MV.Max = 2000;
% travel output: mpcobj.OV(i).Min = -0.08; mpcobj.OV(i).Max = 0.08;
```

---

## 4. Division of work

The team is split into a **PID team (Persons 4–5)** and a **state-space team (Persons 1–3)** that
owns both LQR and MPC. The two state-space controllers share the same model and the same cost, so
keeping them in one team keeps them consistent. Inside the state-space team the work runs in
parallel: **MPC does not wait for a finished LQR.** It needs only the plant (6 Dec) and the final Q
and R (13 Dec); before that it is built and debugged with provisional weights.

| Person | Team | Role | Main ownership |
|---|---|---|---|
| **Person 1** | State-space | Model owner, MPC support, report editor | State-space model, parameter file, passive baseline; from week 2 helps with MPC (discretisation, constraints, QP formulation if hand-coded); assembles the report |
| **Person 2** | State-space | LQR lead | Cost and normalisation, gains, weight sweep, LQR tests; freezes Q and R for both LQR and MPC |
| **Person 3** | State-space | MPC lead | MPC design, constraints, horizons, LQR-equivalence check, MPC tests (key: saturation) |
| **Person 4** | PID | PID design lead | Force-to-travel transfer function, tuning, poles and margins; frequency-response test for all controllers |
| **Person 5** | PID | PID implementation, test-bench owner | PID with filter and anti-windup; shared roads, metrics, logging, comparison tables and figures |

### Dependencies between people

| Item | From | To | Deadline |
|---|---|---|---|
| Validated plant model and parameter file | Person 1 | Everyone | **6 Dec** |
| Test-bench interface (`run_test`, log structure, metrics) | Person 5 | Persons 2, 3, 4 | **6 Dec** |
| Final Q and R (shared `weights.m`) | Person 2 | Person 3 | **13 Dec** |
| Frozen gains of all controllers | Persons 2, 3, 4 | Person 5 | **13 Dec** |
| Metric tables and comparison figures | Person 5 | Everyone | **17 / 20 Dec** |

If the MPC Toolbox is not available, the MPC must be written by hand (prediction matrices and a
quadratic program at each step). This adds about 10–15 hours, which is why Person 1 moves to MPC
support once the model is validated.

---

## 5. Weekly roadmap

Weeks run Monday to Sunday; week 1 is short. Expected load is about 6–8 hours per person per week,
less in the holiday week. Meetings of 20–30 minutes on **3, 6, 10, 13, 17, 20, 23 and 28 December**:
each person shows their latest runnable version, the next deliverable and any blocker.

### Week 1 — Set-up and model (Thu 3 – Sun 6 Dec)

| Person | Tasks | Deliverable by end of week |
|---|---|---|
| P1 | Ask the lecturer the open points (3 Dec). Write `params.m` and `build_plant.m`. Modal analysis, controllability, passive bump and road runs. | Validated passive model (modes ≈ 1.10 / 11.5 Hz) |
| P2 | Formulate the LQR cost; Bryson normalisation; first `weights.m`; read `lqr` / `lqry` documentation. | Draft cost and `weights.m` v0 |
| P3 | Check / install MPC Toolbox (or Optimization Toolbox). Study examples. Discretise the draft model; first unconstrained MPC. | Unconstrained MPC running on the draft plant |
| P4 | Derive $G_y(s)$ = travel / force; cross-check plant with P1; root locus and Bode of the plant; note the 3.75 Hz zeros. | Transfer function, cross-checked |
| P5 | Build the test bench: bump and random roads (fixed seeds), `run_test` interface, log structure, `compute_metrics`; passive metrics. | Test bench and passive baseline metrics |

**Gate: 6 Dec** — one shared passive model validated; test-bench interface agreed.

### Week 2 — Controller design (Mon 7 – Sun 13 Dec)

| Person | Tasks | Deliverable by end of week |
|---|---|---|
| P1 | Support MPC: travel constraint as output, discretisation choices (QP formulation if hand-coded). Check closed-loop stability of LQR and MPC. Draft report sections 1–2. | MPC constraints working; draft of modelling section |
| P2 | Compute K, closed-loop poles; small weight sweep; choose the compromise. Freeze Q and R on 13 Dec. | Final LQR gains; final `weights.m` |
| P3 | Constraints (±2 kN, ±0.08 m), $T_s$, horizons with provisional weights; connect to test bench. On 13 Dec take final Q, R and run the LQR-equivalence check. | Constrained MPC; equivalence check passed |
| P4 | Tune the PID (root locus / loop shaping); poles and margins; compare a few gain sets on the design road. Freeze gains on 13 Dec. | Final PID gains with stability evidence |
| P5 | Implement PID with derivative filter and anti-windup; connect all three controllers to the test bench; dry run of all tests. | All controllers run through one interface |

**Gate: 10 Dec** — all three controllers running and stable; **13 Dec** — gains frozen, interfaces verified.

### Week 3 — Final tests and robustness (Mon 14 – Sun 20 Dec)

| Person | Tasks | Deliverable by end of week |
|---|---|---|
| P1 | Run MPC mass-uncertainty tests with P3. Finalise the modelling section; agree figure style and table format for the report. | Modelling section final; MPC mass results |
| P2 | LQR: bump, irregular road, mass ×0.8 / ×1.3, saturation. Help P3 with the MPC saturation comparison. | LQR metric tables and figures |
| P3 | MPC: bump, irregular road, saturation test (larger bump), computation time per step. | MPC metric tables and figures |
| P4 | PID: bump, irregular road, mass tests. Frequency response 0.2–20 Hz for passive, PID, LQR and unconstrained MPC. | PID tables; Bode comparison of all controllers |
| P5 | PID saturation and anti-windup recovery. `run_all`; merge all metric tables; comparison figures. | Merged comparison tables and figures |

**Gate: 17 Dec** — nominal comparison complete; **20 Dec** — all technical results complete, no new simulations after this.

### Week 4 — Writing (Mon 21 – Sun 27 Dec)

| Person | Tasks | Deliverable by end of week |
|---|---|---|
| P1 | Assemble the report; sections 1–2; lead the joint discussion (section 8) on 23 Dec; consistency of notation and figures. | Full report draft (23 Dec) |
| P2 | Section 4 (LQR design) and LQR slides. Optional extension: LQR trade-off plot. | LQR section and slides |
| P3 | Section 5 (MPC design) and MPC slides. Optional extension: MPC with road preview (with P1). | MPC section and slides |
| P4 | Section 3 (PID design) and PID slides; frequency-response discussion. | PID section and slides |
| P5 | Sections 6–7 (comparison, robustness); code appendix and README. | Comparison sections, README |

**Gate: 23 Dec** — full report and slides drafted. 24–26 Dec contingency only: fixes, no new scope.

### Week 5 — Review and submission (Mon 28 – Thu 31 Dec)

| Person | Tasks | Deliverable by end of week |
|---|---|---|
| P1–P3 | Reproduce the PID results from the PID team's README; review the conclusions. | Independent rerun confirmed |
| P4–P5 | Reproduce the LQR and MPC results from the state-space team's README; review the conclusions. | Independent rerun confirmed |
| All | Presentation rehearsal (28 Dec); final package on 29 Dec; 30–31 Dec available for a final fix; designated submitter uploads. | Submission-ready package (29 Dec) |

**Gate: 29 Dec** — report, slides, scripts, parameter file and README approved by all five.

### Overview

| | Week 1 | Week 2 | Week 3 | Week 4 | Week 5 |
|---|---|---|---|---|---|
| P1 | Model, passive | MPC support | MPC tests, model section | Report editor | Rerun PID |
| P2 | LQR cost | LQR design, freeze Q/R | LQR tests | LQR section | Rerun PID |
| P3 | MPC study, draft | MPC constraints, equivalence | MPC tests | MPC section | Rerun PID |
| P4 | Transfer function | PID tuning | PID tests, Bode all | PID section | Rerun LQR/MPC |
| P5 | Test bench | PID implementation | Merge results | Comparison sections | Rerun LQR/MPC |

---

## 6. Comparison protocol

Passive, PID, LQR and MPC use the **same plant, roads, initial conditions, simulation settings,
force limit and metric windows**. Tune on one design road and evaluate on a separate fixed road
realisation. Report the difference in available information between the controllers.

| Test | Definition | What to compare |
|---|---|---|
| **Single bump** | Raised-cosine bump, 0.05 m high, 0.25 s long, starting at 1 s; 10 s window | Peak/RMS body acceleration, max travel, peak force, recovery time (threshold in physical units) |
| **Irregular road** | Fixed 30 s band-limited random signal; document amplitude, bandwidth, seed, window; different seed for tuning | RMS body acceleration, RMS tyre-load variation, RMS force, max travel |
| **Frequency response** | Linear road-to-body-acceleration and road-to-travel responses, 0.2–20 Hz (unconstrained MPC) | Attenuation at body and wheel modes; amplification elsewhere |
| **Mass uncertainty** | Bump and irregular road with $m_s \times 0.8$ and $\times 1.3$, gains unchanged | Stability and degradation relative to nominal |
| **Force saturation** | ±2 000 N on all controllers; larger bump (e.g. 0.10 m) to activate it | Fraction of time saturated, PID windup and recovery, travel-limit violations, comfort. **Key test for MPC.** |

### Metrics to report (numerical tables, not only plots)

- RMS and peak body acceleration (m/s²).
- Maximum absolute suspension travel (mm) and travel-envelope exceedance.
- RMS dynamic tyre-load variation (N); flag non-positive total tyre load.
- RMS and peak applied force (N); saturation percentage.
- Closed-loop stability, nominal and in the uncertainty tests.
- Controller complexity, tuning effort, required measured or estimated signals, computation time (MPC).

**Design ambition:** 20 % reduction in irregular-road RMS body acceleration versus passive, within
the force and travel limits. It is a target to investigate, not a promised result.

---

## 7. File structure and working rules

```text
project/
  README.md                  how to reproduce every figure
  matlab/params.m                   the ONLY place where numbers are defined
  matlab/plant/    build_plant.m    (A, B, L matrices, outputs)
  models/   quarter_car.slx
  matlab/roads/    make_bump.m      make_random_road.m (fixed seeds)
  matlab/controllers/ pid_design.m  lqr_design.m   mpc_design.m
  matlab/cad/       CAD animation, STL meshes and sospensione_cad.slx
  tests/    run_test.m       (controller, road, options -> log struct)   run_all.m
  matlab/metrics/  compute_metrics.m
  matlab/plots/    make_figures.m
  results/                   generated by scripts, never edited by hand
  report/   slides/
```

- One master plant and parameter file; controllers are separate branches that plug into the same
  test bench.
- Every run returns the same log structure (time, road displacement and velocity, states,
  acceleration, travel, tyre load, requested and applied force).
- All figures are produced by scripts from saved results; fixed random seeds.
- Use version control (**Git**) — this repository. Never overwrite another team's files.

Operational rules (branches, commits, PRs, figure naming, definition of done):
[`CONTRIBUTING.md`](../CONTRIBUTING.md).

---

## 8. Report and slides

Aim for **12–16 pages plus appendix** (if compatible with the lecturer's requirements) and **10–12
slides** with one figure per claim. The package contains: report, slides, scripts and Simulink model,
the parameter file and the README.

| Chapter | Content | Owner |
|---|---|---|
| 1 Introduction | Problem, objectives, assumptions, the information/limits storyline | Person 1 |
| 2 Mechanical modelling and dynamic analysis | Equations, parameters, state space (Rajamani form), modes, validation, passive baseline | Person 1 |
| 3 Design of the three control strategies | 3.1 PID; 3.2 LQR; 3.3 MPC — each with numerical gains, poles and evidence | Persons 4–5 (PID), Person 2 (LQR), Person 3 (MPC) |
| 4 Numerical implementation and simulation | MATLAB/Simulink framework, test bench, test definitions and metrics | Person 5 + all |
| 5 Comparative performance and robustness analysis | Bump, irregular road, frequency response; mass variation and saturation; trade-off tables and figures | Person 5 + all |
| 6 Conclusions and engineering implications | When each controller wins and why; limitations; applicability to real suspensions | All |
| Appendix | Code listing and README | Person 5 |

This structure follows the five-part study organisation required by the official brief (see
[`docs/REQUIREMENTS.md`](REQUIREMENTS.md) §2); chapter 1 is the standard introduction and does not
replace any required part.

Figure and table conventions: [`report/README.md`](../report/README.md).

---

## 9. Extensions, risks and open points

### Extensions — only after 20 December, in this order

1. LQR weight trade-off plot (comfort vs travel vs force).
2. MPC with road preview: the road profile ahead (as from a camera) is given to the MPC as a known
   future disturbance; test also with errors in bump height (±20 %) and timing.
3. Observer / Kalman filter so that LQR and MPC use realistic sensors.

### Risks and fallbacks

| Risk | Fallback |
|---|---|
| Lecturer does not accept MPC as the third method | Decide on 3 Dec: skyhook, H∞ or lead-lag compensator, same milestones |
| MPC Toolbox not licensed | Implement MPC with `quadprog`, or switch method on 3 Dec |
| MPC too slow to simulate | Increase $T_s$ to 10 ms, shorten the horizon, use a shorter irregular road for tuning |
| Unit or notation mismatch with the MathWorks example (`mb`/`mw`, `bs`, N vs kN) | Person 1 converts once in `params.m`; Person 4 cross-checks |
| Reduced availability over the holidays | Core results frozen by 20 Dec; 24–26 Dec is contingency only |

### Open points to confirm on 3 December

- The three methods (PID, LQR, MPC) are accepted, and simulation-only work is allowed.
- Available MATLAB version and toolboxes (Control System, Simulink, Model Predictive Control).
- Force and travel limits, metrics and report length; the official submission deadline.

Tracking: [`docs/DECISIONS.md`](DECISIONS.md#open-points-to-confirm-on-3-december).
