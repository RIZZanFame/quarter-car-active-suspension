# Plant model

One plant, shared by every controller. This folder is owned by **Person 1**.

| File | Purpose |
|---|---|
| `build_plant.m` | Returns `A`, `B`, `L` and the output matrices for the 4-state quarter car in the brief's representation. Interface documented in the file header — do not change it without announcing it (every controller and every log depends on it). |
| `quarter_car_displacement.m` | The same plant in the absolute-displacement form (`x = [zs; zs_dot; zu; zu_dot]`, road *displacement* as input). It is the D14 cross-check and the convenient native form for the standalone MATLAB/Simulink PID; the common harness retains the Rajamani form as primary. |
| `validate_plant.m` | Runs the validation table below and prints one line per check; `res.pass` is false if any check fails. Base MATLAB only. |
| `quarter_car.slx` | Generated Simulink model with plant/PID subsystems, filtered derivative, saturation, back-calculation anti-windup, a plant-output scope, logged outputs and explicitly routed horizontal/vertical signals. |
| `build_simulink_model.m` | Rebuilds `quarter_car.slx` programmatically from the shared matrices and parameters. |
| `quarter_car_pid_init.m` | Initializes the shared plant, tuned controller and raised-cosine road for Simulink. |

## State, input and disturbance

The official brief prescribes Rajamani's state representation
([`docs/REQUIREMENTS.md`](../docs/REQUIREMENTS.md) §3):

| Variable | Meaning |
|---|---|
| `x1 = zs - zu` | suspension deflection (rattle space) [m] |
| `x2 = zs_dot` | absolute velocity of the sprung mass [m/s] |
| `x3 = zu - zr` | tyre deflection [m] |
| `x4 = zu_dot` | absolute velocity of the unsprung mass [m/s] |
| `u = Fa` | actuator force, controlled input [N] |
| `zr_dot` | **road velocity**, disturbance input [m/s] |

$$
\dot x = A x + B u + L \dot z_r
$$

```matlab
A = [0 1 0 -1;
     -ks/ms -bs/ms 0 bs/ms;
     0 0 0 1;
     ks/mu bs/mu -kt/mu -bs/mu];
B = [0; 1/ms; 0; -1/mu];
L = [0; 0; -1; 0];
```

Because the disturbance is the road **velocity**, the road displacement `zr(t)` is integrated once
before it drives the plant (`roads/` returns both signals). The states also give the outputs
directly: travel = `x1`, dynamic tyre load = `kt * x3`, body acceleration = `Ca*x + Da*u` with
`Ca = [-ks/ms, -bs/ms, 0, bs/ms]` and `Da = 1/ms`.

## Equivalence with the displacement formulation

The MathWorks *Active Suspension Control Design* example and the earlier draft used
`x_MW = [zs; zs_dot; zu; zu_dot]` with `zr` as disturbance. Both models describe the same plant and
have the same eigenvalues and transfer functions; [`docs/REQUIREMENTS.md`](../docs/REQUIREMENTS.md) §4
gives the transformation. Implement the Rajamani form as primary and keep the displacement form only
as a validation cross-check: the two must agree on poles and on every validation signal at the
6 December gate.

## Validation targets

Check these before the 6 Dec gate, then record the measured values in the report (§2) and a note in
`docs/MEETINGS.md`.

| Check | Expected | Tolerance |
|---|---|---|
| Body mode (body bounce) | ≈ 1.12 Hz, damping ratio ≈ 0.20 | ±2 % |
| Wheel mode (wheel hop) | ≈ 9.26 Hz, damping ratio ≈ 0.15 | ±2 % |
| Force-to-travel zeros | ≈ 3.7 Hz | ±2 % |
| Passive baseline | reproducible from `run_all` with fixed seeds | exact re-run |
| Simulink PID vs MATLAB PID | no algebraic loops; nominal bump and reduced-limit anti-windup responses agree | travel < 1e-5 m, acceleration < 1e-3 m/s², force < 0.1 N |
| Rajamani vs displacement form | same poles, same force-to-travel and road-to-body responses | machine precision |

Measured on 8 December 2026 with `validate_plant` (parameters of `params.m` v1.2): body mode
1.1237 Hz with $\zeta$ = 0.203, wheel mode 9.2635 Hz with $\zeta$ = 0.147, force-to-travel zeros at
3.66 Hz, and the two formulations agree on poles and transfer functions to $4\times10^{-15}$. Every
modal check is inside the 2 % tolerance.

Useful commands: `eig(A)`, `damp(A)`, `tzero(ss(A,B,C_travel,0))`, `bode(...)`, pole map.
Uncoupled estimates for sanity: `sqrt(ks/ms)` ≈ 1.16 Hz and `sqrt((ks+kt)/mu)` ≈ 9.33 Hz — the
coupling through `ks` and `bs` moves them slightly, it does not move them far.

## Why the 3.7 Hz zeros matter

At the zeros of $G_y(s) = (z_s-z_u)/u$, the actuator cannot change the suspension travel: body and
wheel move together on the tyre. The PID acts on travel feedback, so those zeros limit what it can
do — discuss this in the PID chapter (`report/`, ch. 3).
