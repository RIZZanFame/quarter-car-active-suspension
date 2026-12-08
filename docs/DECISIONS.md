# Decision log

Every decision that changes a number, an interface or the plan is recorded here. This keeps the
report honest ("why is the limit 2 kN?") and stops us from re-litigating closed points.

**How to add an entry:** append a row to the log, open a PR, and link the issue or meeting where it
was decided. Do not rewrite history — supersede an entry with a new one and set the old status to
`superseded`.

| ID | Date | Decision | Why / context | Owner | Status |
|---|---|---|---|---|---|
| D01 | 2026-12-03 | Plant is the two-degree-of-freedom, fourth-order linear quarter car; simulation only. | Lecturer scope; no hardware. | P1 | **adopted** |
| D02 | 2026-12-03 | Parameters: $m_s$ = 300 kg, $m_u$ = 60 kg, $b_s$ = 1 000 N·s/m, $k_s$ = 16 000 N/m, $k_t$ = 190 000 N/m, from the MathWorks *Active Suspension Control Design* example (`mb`, `mw`, `bs`, `ks`, `kt`) and consistent with the official brief. | Common reference plant for all controllers; values confirmed before week 1. Earlier draft values (250/45 kg, $k_t$ = 160 kN/m) are superseded. | P1 | **adopted** |
| D03 | 2026-12-03 | Actuator force limit ±2 000 N; suspension-travel envelope ±0.08 m. | Illustrative simulation limits from the plan, to be confirmed with the lecturer on 3 Dec. | P1 | **provisional** — confirm 3 Dec |
| D04 | 2026-12-03 | Controllers: PID on suspension travel (derivative filter, anti-windup), LQR full-state, MPC with explicit force and travel constraints. | The official brief lists the three methods and a MATLAB/Simulink implementation. | All | **resolved** — accepted by the official brief |
| D05 | 2026-12-03 | Tools: MATLAB + Simulink + Control System Toolbox; Model Predictive Control Toolbox expected, hand-coded QP with `quadprog` as fallback. | Licence availability checked by P3 in week 1. | P3 | **open** — confirm 3 Dec |
| D06 | 2026-12-03 | MPC baseline: $T_s$ = 10 ms, prediction horizon 100 samples (≈1 s), control horizon 10 steps; constraints on $u$ and on travel output; same normalised Q, R as the final LQR. | Consistency with LQR; resolution above the 9.3 Hz wheel mode. Revisit only if simulation is too slow. | P3 | **provisional** |
| D07 | 2026-12-03 | Tuning road ≠ evaluation road; every random road has a documented fixed seed; no result is generated without `params.m`. | Fair comparison and reproducibility. | P5 | **adopted** |
| D08 | 2026-12-03 | Report target 12–16 pages plus appendix, 10–12 slides; section ownership as in the work plan. | Compatible with lecturer's requirements. | P1 | **provisional** — confirm 3 Dec |
| D09 | 2026-12-03 | Repository is public, carries no license (all rights reserved), and contains no personal data or student IDs. | Collaboration with the group; academic-use protection. | Owner | **adopted** |
| D10 | 2026-12-03 | Report source format (LaTeX/Overleaf or Word) to be chosen by P1 after checking the lecturer's template. | Unknown until 3 Dec meeting. | P1 | **superseded** — D18 |
| D11 | 2026-12-03 | `main` is the only long-lived branch; work happens on short-lived branches merged by squash-merge PR after cross-team review. | Simple history, review before merge. | Owner | **adopted** |
| D12 | 2026-12-03 | Raw results stay out of git (`results/` ignored); figures and tables quoted in the report are committed under `report/figures/` and `report/tables/`. | Keep the repository small and evidence reproducible. | P5 | **adopted** |
| D13 | 2026-12-03 | The official project brief (Tongji University, 29 October 2026) is the authoritative requirements document; `docs/WORKPLAN.md` is its execution plan. | The brief defines the required five-part study structure and the plant representation; traceability in `docs/REQUIREMENTS.md`. | P1 | **adopted** |
| D14 | 2026-12-03 | Adopt the brief's Rajamani state representation: $x = [z_s-z_u,\ \dot z_s,\ z_u-z_r,\ \dot z_u]^T$ with road velocity $\dot z_r$ as the disturbance; the earlier displacement form is kept only as a cross-check. | Matches the lecturer's document. Both formulations are equivalent (same poles and transfer functions); verify numerically at the 6 December gate. | P1 | **adopted** |
| D15 | 2026-12-03 | Damper symbol renamed $c_s \to b_s$. | Matches the official brief and the MathWorks example (`bs`); avoids confusion in code, report and slides. | P1 | **adopted** |
| D16 | 2026-12-03 | Report chapters follow the brief's five-part study organisation, preceded by a standard introduction chapter. | Lecturer-facing structure; see `docs/REQUIREMENTS.md` §2. | P1 | **adopted** |
| D17 | 2026-12-03 | The official brief is stored in `docs/reference/` only as a redacted copy (name, student ID and e-mail removed). | The repository is public; personal data must not be committed. The unredacted original stays outside git. | Owner | **adopted** |
| D18 | 2026-12-08 | The technical report is a LaTeX project in `report/` (`main.tex` plus `sections/`), built with `latexmk -pdf main.tex`. The title page reads the student list from `report/metadata.tex`, which is git-ignored; `report/metadata.example.tex` is committed, the build falls back to red placeholders when the local file is absent, and no PDF is committed. | Ports the 29 October draft out of Google Docs and closes D10. Keeps names, student IDs and e-mail addresses out of the public repository (D09, D17) without giving up the ability to build the submitted version locally. | P1 | **adopted** |
| D19 | 2026-12-08 | First implementations merged: `plant/build_plant.m` (Rajamani form, per contract), `roads/make_bump.m` (raised cosine, returns both `zr` and `zr_dot`), `plant/quarter_car_displacement.m` (displacement form, kept only as the validation cross-check of D14) and `plant/validate_plant.m` (modal and equivalence checks). The dynamic-tyre-load output of the 29 October draft is corrected from $-k_t(z_u-z_r)$ to $+k_t(z_u-z_r)$. No number in `params.m` changed. | The draft `model1.m` and `bump_road.m` were the first working code and are now behind the documented interfaces, so every controller sees one plant and one bump. `validate_plant` reproduces the targets of `plant/README.md` (1.12 Hz / 9.26 Hz, $\zeta$ 0.20 / 0.15, 3.7 Hz zeros) within 2 % and shows the two formulations agree to $10^{-15}$. | P1 | **adopted** |
| D20 | 2026-12-08 | The development machine has MATLAB R2026b and Simulink only: the Control System Toolbox, the Model Predictive Control Toolbox and the Optimization Toolbox are **not installed**. The plant code and its validation therefore use base MATLAB (`eig`, `(sI-A)\B`, and the generalised eigenvalues of the system pencil for the transmission zeros); `ss` and `tzero` are used only when the toolbox is present. | Answers the toolchain part of O2. `ss`, `tf`, `lqr`, `bode`, `freqresp`, `c2d` and `quadprog` are unavailable, which affects `controllers/`, the MPC baseline of D06 and the "Simulink vs state space" cross-check of `plant/README.md`. | P1 | **open** — install the toolboxes or implement with base MATLAB |
| D21 | 2026-12-08 | Consolidate the PID on `params.m`, the validated shared plant and `make_bump`; implement `pid_design` with a filtered derivative, saturation, back-calculation anti-windup, numerical poles and loop margins. Move `PID_Group.m`, `model1.m` and `bump_road.m` into `controllers/`, `plant/` and `roads/`, with the latter two retained only as compatibility wrappers. Raw PID output goes to `results/`; report evidence goes to `report/figures/` and `report/tables/`. | Removes the duplicate 400/50 kg parameter set and old tyre-load sign from the executable PID path. The nominal bump remains an explicitly labelled in-sample design test; independent-road evaluation under D07 remains future common-harness work. | P4–P5 | **adopted** |

---

## Open points to confirm on 3 December

| # | Question | Owner | Due | Resolved in |
|---|---|---|---|---|
| O1 | Are the three methods (PID, LQR, MPC) accepted, and is simulation-only work allowed? | P1 | 3 Dec meeting | **resolved** — accepted by the official brief |
| O2 | Which MATLAB version and toolboxes are available (Control System, Simulink, MPC)? | P3 | 3 Dec meeting | **partly resolved** — R2026b and Simulink confirmed; Control System, MPC and Optimization toolboxes absent (D20) |
| O3 | Agreed force limit, travel envelope, metric set and report length. | P1 | 3 Dec meeting | — (not stated in the brief) |
| O4 | Official submission deadline and submission format. | P1 | 3 Dec meeting | — (not stated in the brief) |
| O5 | Report source format and lecturer template. | P1 | 3 Dec meeting | — |
| O6 | Names ↔ GitHub handles mapping (consent needed; repository is public). | Owner | 6 Dec | — |
| O7 | Confirm that the Rajamani state representation and the MathWorks *Active Suspension Control Design* example are the expected basis. | P1 | 3 Dec meeting | — |
| O8 | The parameter set quoted by the 29 October draft ($m_b$ = 400 kg, $m_w$ = 50 kg, $k_t$ = 2.5·10⁵, $k_s$ = 2·10⁴, $b_s$ = 2·10³ N/m) differs from D02 (300 kg / 60 kg / 19·10⁴ / 16·10³ / 1·10³ N·s/m). The draft values were dropped from the report on 8 December with the removal of the former section 3.1.3, so `params.m` is now the only set in the repository; the report still needs a parameter table taken from it. | P1 | before the full report draft, 23 Dec | **resolved** — D02 parameter table added to the report; executable PID consolidated on the same values by D21 |

When an open point is answered, update the row, update the affected decision above, and note it in
[`MEETINGS.md`](MEETINGS.md).
