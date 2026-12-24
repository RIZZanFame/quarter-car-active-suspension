# Team, roles and ownership

Five people, two teams, one shared repository. This file is the single place to answer "who owns
this?" and "who do I ask?".

Report section numbers quoted below refer to the work plan's original chapter layout. The
final report has Sections 1–5 and Appendices A–C; see the [report guide](../report/README.md).

---

## 1. The two teams

| Team | Persons | Controllers | Why grouped this way |
|---|---|---|---|
| **State-space team** | P1, P2, P3 | LQR + MPC | Both use the same model and the same cost (Q, R), so one team keeps them consistent. MPC does not wait for a finished LQR — it needs only the plant (6 Dec) and the frozen Q/R (13 Dec). |
| **PID team** | P4, P5 | PID + test bench | PID is the transfer-function design; the test bench is shared by everyone and is owned by the same team so supply and use stay close. |

Cross-team rule: **each PR is reviewed by someone from the other team.** The submission week requires
everyone to reproduce the other team's results, so cross-review starts on day one.

---

## 2. Roles

### Person 1 — Model owner, MPC support, report editor

- **Owns:** `params.m`, `matlab/plant/`, report assembly and consistency (`report/`), `docs/`.
- **Delivers:** validated passive model (modes ≈ 1.10 / 11.5 Hz, D23) by 6 Dec; report draft by 23 Dec.
- **Also:** converts the MathWorks example units (kN → N) once, in `params.m`; from week 2 supports
  P3 on MPC discretisation, constraints and QP formulation; leads the joint discussion (report §8)
  on 23 Dec.
- **Decision rights:** the model interface (`build_plant` outputs) and the notation of the report.

### Person 2 — LQR lead

- **Owns:** `matlab/controllers/lqr_design.m`, the LQR cost and normalisation.
- **Delivers:** draft cost + `weights.m` v0 by 6 Dec; **final Q and R frozen on 13 Dec** — these are
  shared with MPC; LQR metric tables by 17 Dec; report §4 and LQR slides by 23 Dec.
- **Decision rights:** the Q/R choice and the normalisation used by both LQR and MPC.

### Person 3 — MPC lead

- **Owns:** `matlab/controllers/mpc_design.m`, MPC constraints, horizons and the MPC test set.
- **Delivers:** first unconstrained MPC by 6 Dec; constrained MPC + LQR-equivalence check by 13 Dec;
  MPC metric tables (including the saturation test) by 17 Dec; report §5 and MPC slides by 23 Dec.
- **Decision rights:** sampling time, horizons and constraint handling of the MPC.

### Person 4 — PID design lead

- **Owns:** `matlab/controllers/pid_design.m` (design), the force→travel transfer function, frequency-response
  evidence for all controllers.
- **Delivers:** cross-checked $G_y(s)$ by 6 Dec; final PID gains with stability evidence by 13 Dec;
  PID tables + Bode comparison by 17 Dec; report §3 and PID slides by 23 Dec.
- **Decision rights:** PID structure (filter, anti-windup) and its gains.

### Person 5 — PID implementation, test-bench owner

- **Owns:** `matlab/roads/`, `tests/`, `matlab/metrics/`, `matlab/plots/`, `report/tables/` and the code appendix/README.
- **Delivers:** test bench + log structure + passive metrics by 6 Dec; PID with derivative filter and
  anti-windup wired into the bench by 13 Dec; merged comparison tables and figures by 17 Dec;
  report §6–§7 and the README by 23 Dec.
- **Decision rights:** the `run_test` interface, the log struct and the metrics definitions. Changes
  here are announced because everyone re-runs.
- **Also:** contributed the suspension CAD animation package in `matlab/cad/` (24 December).

---

## 3. Person ↔ GitHub mapping

Fill this in when the four other accounts join (only with each person's consent — the repository is
public). Until then, use "Person *n*" in issues and docs.

| Person | GitHub handle | MATLAB version | Toolboxes available |
|---|---|---|---|
| Person 1 | @RIZZanFame (repository owner) | | |
| Person 2 | | | |
| Person 3 | | | |
| Person 4 | | | |
| Person 5 | | | |

---

## 4. Dependencies (who waits for whom)

| Deliverable | From | To | Deadline | Why it blocks |
|---|---|---|---|---|
| `params.m` + `build_plant.m` validated | P1 | Everyone | **6 Dec** | Nothing can be designed or tested on an unvalidated plant. |
| `run_test` + log struct + `compute_metrics` | P5 | P2, P3, P4 | **6 Dec** | Controllers need the same bench to be comparable. |
| Final Q and R | P2 | P3 | **13 Dec** | MPC must use the same cost as LQR, otherwise the comparison is not fair. |
| Frozen controller gains | P2, P3, P4 | P5 | **13 Dec** | The merged tests can only start once nothing changes. |
| Metric tables and comparison figures | P5 | Everyone | **17 / 20 Dec** | The report sections quote these numbers. |

If you are blocked by one of these for more than half a day, comment on the issue, label it
`status:blocked`, and message the owner. Do not wait silently.

---

## 5. Week-by-week personal focus (overview)

| | W1 · 3–6 Dec | W2 · 7–13 Dec | W3 · 14–20 Dec | W4 · 21–27 Dec | W5 · 28–31 Dec |
|---|---|---|---|---|---|
| **P1** | `params.m`, `build_plant.m`, modal analysis, passive runs | MPC support, closed-loop checks, report §1–2 draft | MPC mass tests, report §2 final | Assemble report, lead §8 discussion (23 Dec) | Rerun PID results |
| **P2** | LQR cost, Bryson normalisation, `weights.m` v0 | K, poles, weight sweep, **freeze Q/R** | LQR tests (bump, road, mass, saturation) | Report §4 + slides | Rerun PID results |
| **P3** | MPC toolbox check, discretisation, unconstrained MPC | Constraints, horizons, **equivalence check** | MPC tests + saturation + timing | Report §5 + slides | Rerun PID results |
| **P4** | $G_y(s)$, cross-check, root locus/Bode | PID tuning, **freeze gains** | PID tests + Bode for all | Report §3 + slides | Rerun LQR/MPC results |
| **P5** | Test bench, roads, metrics, passive baseline | PID filter + anti-windup, wire all controllers | `run_all`, merged tables/figures | Report §6–7, README | Rerun LQR/MPC results |

Full task details and gates: [`docs/WORKPLAN.md`](WORKPLAN.md#5-weekly-roadmap).

---

## 6. Communication

- **Meetings:** 20–30 min on 3, 6, 10, 13, 17, 20, 23, 28 December. Everyone shows: latest runnable
  version → next deliverable → blocker. Minutes in [`MEETINGS.md`](MEETINGS.md).
- **Day-to-day:** the shared group chat; decisions that affect code go into an issue or
  [`DECISIONS.md`](DECISIONS.md), never only in the chat.
- **Review requests:** comment on the PR and mention the reviewer; do not merge your own PR without
  the cross-team review after the first week.
- **Response expectation:** within a working day during the project weeks.
