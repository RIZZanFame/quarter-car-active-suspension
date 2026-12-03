# Plant model

One plant, shared by every controller. This folder is owned by **Person 1**.

| File | Purpose |
|---|---|
| `build_plant.m` | Returns `A`, `B`, `E` and the output matrices for the 4-state quarter car. Interface documented in the file header — do not change it without announcing it (every controller and every log depends on it). |
| `quarter_car.slx` | Simulink model (to be added in week 1). It must reproduce the state-space model to machine precision on the linear, unsaturated case — this cross-check is the main validation asset. |

## State and signals

`x = [zs, zs_dot, zu, zu_dot]` — deviations from static equilibrium, positive upwards.
`u` = actuator force [N]. `zr` = road displacement [m].

## Validation targets

Check these before the 6 Dec gate, then record the measured values in the report (§2) and a note in
`docs/MEETINGS.md`.

| Check | Expected | Tolerance |
|---|---|---|
| Body mode (body bounce) | ≈ 1.12 Hz, damping ratio ≈ 0.20 | ±2 % |
| Wheel mode (wheel hop) | ≈ 9.26 Hz, damping ratio ≈ 0.15 | ±2 % |
| Force-to-travel zeros | ≈ 3.7 Hz | ±2 % |
| Passive baseline | reproducible from `run_all` with fixed seeds | exact re-run |
| Simulink vs state space | agree on bump, random road and sine sweep, linear and unsaturated | machine precision (relative error < 1e-10) |

Useful commands: `eig(A)`, `damp(A)`, `tzero(ss(A,B,C_travel,0))`, `bode(...)`, pole map.
Uncoupled estimates for sanity: `sqrt(ks/ms)` ≈ 1.16 Hz and `sqrt((ks+kt)/mu)` ≈ 9.33 Hz — the
coupling through `ks` and `cs` moves them slightly, it does not move them far.

## Why the 3.7 Hz zeros matter

At the zeros of $G_y(s) = (z_s-z_u)/u$, the actuator cannot change the suspension travel: body and
wheel move together on the tyre. The PID acts on travel feedback, so those zeros limit what it can
do — discuss this in the PID section (`report/`, §3).
