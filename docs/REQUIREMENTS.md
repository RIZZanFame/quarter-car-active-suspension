# Official requirements and traceability

> **Source.** The *official project brief* — `final_project_control_suspension.pdf`, School of
> Mechanical Engineering, Tongji University, dated **29 October 2026** — is the authoritative
> requirements document for this project. A **redacted copy** is stored in
> [`docs/reference/`](reference/README.md); personal details (student name, ID, e-mail) were removed
> because this repository is public.
>
> This file maps the official requirements to the repository and the technical report, and records
> every deviation and open confirmation.

## 1. Authoritative documents

| Document | Date | Role |
|---|---|---|
| Official project brief | 29 Oct 2026 | required study structure, plant model and state representation, reference example |
| Group work plan — [`WORKPLAN.md`](WORKPLAN.md) | 3 Dec 2026 | team execution plan (dates, gates, roles, tests); implements the brief |
| MathWorks *Active Suspension Control Design* example | current | reference plant parameters and Simulink modelling |
| MathWorks *Robust Control of Active Suspension* example | older example | equivalent displacement-based formulation, used only for cross-checking |

## 2. Required study structure and where it is addressed

The brief organises the study in five points. The report sections and the work packages follow them.

| # | Official requirement | Addressed by | Owner |
|---|---|---|---|
| 1 | Mechanical system modelling and dynamic analysis | report §2; `matlab/plant/`, `params.m` | P1 |
| 2 | Design and development of three control strategies (PID, LQR, MPC) | report §3 and Appendices A–B; `matlab/controllers/` | P4–P5, P2, P3 |
| 3 | Numerical implementation and simulation in a common MATLAB/Simulink framework | report §2.6 and §4.1; `tests/`, `matlab/plots/` | P5 + P1 |
| 4 | Comparative performance and robustness analysis (ride comfort, road holding, suspension travel, actuator effort; parametric uncertainties and physical constraints) | report §4.2–4.5; `matlab/metrics/` | P5 + all |
| 5 | Conclusions and engineering implications | report §5 | all |

Report guide: [`report/README.md`](../report/README.md).

## 3. Model representation prescribed by the brief

The brief adopts the two-degree-of-freedom quarter car with Rajamani's state vector and the
**road velocity** as the disturbance input:

$$
x_1 = z_s - z_u,\qquad x_2 = \dot z_s,\qquad x_3 = z_u - z_r,\qquad x_4 = \dot z_u,
\qquad \dot x = A x + B F_a + L \dot z_r .
$$

The equations of motion (brief, eqs. 1–2) are

$$
\begin{aligned}
m_s\ddot z_s + b_s(\dot z_s - \dot z_u) + k_s(z_s - z_u) &= F_a,\\
m_u\ddot z_u - b_s(\dot z_s - \dot z_u) - k_s(z_s - z_u) + k_t(z_u - z_r) &= -F_a.
\end{aligned}
$$

Matrices, parameters and validation targets: [`docs/WORKPLAN.md`](WORKPLAN.md) §2 and
[`matlab/plant/README.md`](../matlab/plant/README.md). The repository uses $u \equiv F_a$ as the control-input
symbol and $b_s$ as the damping symbol.

**Assumptions from the brief**, to be repeated in the report: rigid bodies with vertical motion only;
linear spring, damper and tyre; no tyre damping; ideal actuator with a prescribed force-saturation
limit; displacements measured from static equilibrium; tyre always in contact with the road;
longitudinal, lateral, pitch and roll dynamics neglected.

## 4. Equivalence with the earlier displacement-based formulation

The group work plan originally used the MathWorks robust-control form
$x_{MW} = [z_s, \dot z_s, z_u, \dot z_u]^T$ with road displacement $z_r$ as input. The two
formulations are related by the linear change of state and input

$$
x = T\,x_{MW} + N z_r,\qquad
T = \begin{bmatrix} 1 & 0 & -1 & 0\\ 0 & 1 & 0 & 0\\ 0 & 0 & 1 & 0\\ 0 & 0 & 0 & 1\end{bmatrix},
\quad N = \begin{bmatrix} 0\\ 0\\ -1\\ 0\end{bmatrix}.
$$

They have the same eigenvalues, the same force-to-travel transfer function and the same
road-to-body response; they differ only in which signal (road displacement or road velocity) is the
exogenous input. The repository adopts the **brief's Rajamani form** as primary
([`docs/DECISIONS.md`](DECISIONS.md), D14) and keeps the displacement form as the week-1 cross-check:
the two models must agree on poles and on all three validation signals at the 6 December gate.

## 5. Parameters

Group model values (`model1.m`), proposed on 13 Dec and used for this comparison (DECISIONS.md D23; they replace
the MathWorks example set of D02):

| Brief symbol | `model1` name | Value |
|---|---|---|
| $m_s$ | `mb` | 400 kg |
| $m_u$ | `mw` | 50 kg |
| $b_s$ | `bs` | 2 000 N·s/m |
| $k_s$ | `ks` | 20 000 N/m |
| $k_t$ | `kt` | 250 000 N/m |

Single source of truth: [`params.m`](../matlab/params.m). Force limit ±2 000 N and travel envelope ±0.08 m
remain **illustrative**, to be confirmed with the lecturer (open point O3).

## 6. Deviations and confirmations

| Item | Decision / status |
|---|---|
| State representation | Adopted the brief's Rajamani form; earlier displacement form retained as cross-check (D14). |
| Damper symbol | Renamed $c_s \to b_s$ to match the brief and the MathWorks example (D15). |
| Report structure | Aligned to the brief's five-part study organisation, plus a standard introduction chapter (D16). |
| Personal data | Brief archived redacted; unredacted original kept outside the public repository (D17). |
| Force / travel limits, report length, deadline, report format | **Still open** — not stated in the five pages of the brief; confirm with the lecturer (O3, O4, O5). |
| MATLAB/Simulink and toolbox versions | **Still open** (O2). |
