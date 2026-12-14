# Plant model

One plant, shared by every controller. This folder is owned by **Person 1**.

| File | Purpose |
|---|---|
| `build_plant.m` | Returns `A`, `B`, `L` and the output matrices for the 4-state quarter car in the brief's representation. Interface documented in the file header — do not change it without announcing it (every controller and every log depends on it). |
| `quarter_car_displacement.m` | The same plant in the absolute-displacement form (`x = [zs; zs_dot; zu; zu_dot]`, road *displacement* as input). It is the D14 cross-check and the convenient native form for the standalone MATLAB PID; the common harness retains the Rajamani form as primary. |
| `validate_plant.m` | Runs the validation table below and prints one line per check; `res.pass` is false if any check fails. Base MATLAB only. |

The [Simulink model and its builder](../../models/) use the Rajamani form for the PID loop.

## State, input and disturbance

The official brief prescribes Rajamani's state representation
([`docs/REQUIREMENTS.md`](../../docs/REQUIREMENTS.md) §3):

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

Because the disturbance is the road **velocity**, the road functions differentiate the displacement analytically
to drive the plant (`matlab/roads/` returns both signals). The states also give the outputs
directly: travel = `x1`, dynamic tyre load = `kt * x3`, body acceleration = `Ca*x + Da*u` with
`Ca = [-ks/ms, -bs/ms, 0, bs/ms]` and `Da = 1/ms`.

## Equivalence with the displacement formulation

The MathWorks *Active Suspension Control Design* example and the earlier draft used
`x_MW = [zs; zs_dot; zu; zu_dot]` with `zr` as disturbance. Both models describe the same plant and
have the same eigenvalues and transfer functions; [`docs/REQUIREMENTS.md`](../../docs/REQUIREMENTS.md) §4
gives the transformation. Implement the Rajamani form as primary and keep the displacement form only
as a validation cross-check: the two must agree on poles and on every validation signal at the
6 December gate.

## Validation targets

These checks use the D23 working parameters. See the [verification record](../../docs/REVIEW.md).

| Check | Expected | Tolerance |
|---|---|---|
| Body mode (body bounce) | ≈ 1.10 Hz, damping ratio ≈ 0.32 | ±2 % |
| Wheel mode (wheel hop) | ≈ 11.5 Hz, damping ratio ≈ 0.28 | ±2 % |
| Force-to-travel zeros | ≈ 3.75 Hz | ±2 % |
| Passive baseline | reproducible from `run_all` with fixed seeds | exact re-run |
| Simulink PID vs MATLAB PID | no algebraic loops; nominal bump and reduced-limit anti-windup responses agree | travel < 1e-5 m, acceleration < 1e-3 m/s², force < max(0.1 N, 0.01% of peak unlimited force) |
| Rajamani vs displacement form | same poles, same force-to-travel and road-to-travel responses | machine precision |

Measured on 13 December 2026 with `validate_plant` (parameters of `params.m` v2.0, D23): body mode
1.1011 Hz with $\zeta$ = 0.319, wheel mode 11.5021 Hz with $\zeta$ = 0.281, force-to-travel zeros at
3.751 Hz, and the two formulations agree on poles and transfer functions to $8\times10^{-15}$. Every
modal check is inside the 2 % tolerance.

At 400 kg the [common passive baseline](../../report/tables/comparison.csv) gives the following results. The input pair (A, B) has controllability rank 4.

| Road | RMS body acceleration (m/s²) | Peak absolute travel (mm) | Minimum contact load (N) |
|---|---:|---:|---:|
| 50 mm bump, 10 s | 0.49745 | 37.417 | 2550.35 |
| Irregular, 30 s, seed 20261220 | 1.30921 | 33.774 | 1229.64 |

Useful commands: `eig(A)`, `damp(A)`, `tzero(ss(A,B,C_travel,0))`, `bode(...)`, pole map.
Uncoupled estimates for sanity: `sqrt(ks/ms)/(2*pi)` ≈ 1.13 Hz and `sqrt((ks+kt)/mu)/(2*pi)` ≈ 11.7 Hz — the
coupling through `ks` and `bs` moves them slightly, it does not move them far.

## Why the 3.75 Hz zeros matter

At the zeros of $G_y(s) = (z_s-z_u)/u$, the actuator cannot change the suspension travel: body and
wheel move together on the tyre. The PID acts on travel feedback, so those zeros limit what it can
do — discuss this in the PID chapter (`report/`, ch. 3).
