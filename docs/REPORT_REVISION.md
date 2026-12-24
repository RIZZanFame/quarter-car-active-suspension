# Report revision record — 24 December 2026

The report was revised from the 35-page December draft to the 46-page rewrite supplied
by the report author and then edited into its final 46-page form. The source is
[`report/main.tex`](../report/main.tex) with the sections in
[`report/sections/`](../report/sections). This file replaces the earlier page-division
plan; that plan remains in the git history.

## Revised structure

| Part | Source | Content |
|---|---|---|
| 1 Introduction and project objectives | `sections/01-objective.tex` | Research question, four objectives, report guide |
| 2 Quarter-car dynamics and numerical simulation methodology | `sections/02-modelling.tex` | Full-car reduction, assumptions, equations, parameters, road inputs, numerical framework and passive checks |
| 3 Control strategies and theoretical formulation | `sections/03-summary.tex`, `sections/03b-lqr.tex` | Filtered PID, discrete LQR and constrained MPC on the common cost |
| 4 Comparative performance and robustness | `sections/04-comparison.tex` | Test matrix, indices, time and frequency results, tuning, mass and speed sensitivity, saturation and limits |
| 5 Conclusions and engineering implications | `sections/04-comparison.tex` (last section) | Findings, trade-offs, limitations and recommendations |
| Appendix A — PID derivation and Simulink validation | `sections/03-control-strategies.tex` | PID loop, invariant zeros, anti-windup, tuning, stability and Simulink checks |
| Appendix B — Predictive control and cost sensitivity | `sections/03c-mpc.tex` | Discretisation, terminal cost, QP, constraints, equivalence and timing |
| Appendix C — Code and reproduction | `sections/05-code.tex` | Reproduction commands and plant locus |
| References | `main.tex` | Rajamani and the course references |

The old 35-page version had six sections plus appendices. The rewrite groups the three
controllers into Section 3 and keeps the long PID and MPC studies in Appendices A and B.

## Changes made in this pass

- Adopted the rewritten sections and rebuilt `report/main.pdf` (46 pages).
- Removed every author note and red draft markup from the source and PDF.
- Completed the abstract (replaced the draft note) and added six keywords.
- Added the missing report guide for Appendices A–C to Section 1.
- Added lead-in paragraphs to Sections 4.2–4.5, labelled the mixed-course figure and
  the frequency-response figure, and added the travel/contact summary in Section 4.5.4.
- Removed the unused, empty `Teacher` row and its `\courseTeacher` definition.
- Set the title-page date to 24 December 2026. Keep the original three-level table of
  contents, including all subsubsections.
- Corrected the appendix cross-reference in Section 3.1 and the Section 4 pointer in
  Appendix C.
- No simulation table or figure was regenerated; the numbers and generated evidence are
  unchanged.

## Checks

- `cd report && latexmk -pdf main.tex` builds without warnings or undefined references.
- `python3 tests/check_exports.py` passes for all 24 CSV tables and the generated
  comparison rows.
- A spot-check of the revised prose against `comparison.csv`, `frequency.csv`,
  `tuning_sweep.csv`, `mpc_cost_sensitivity.csv` and `params.m` found no changed numbers.

## Section ownership

The revision follows the contribution record: P1 edited the report and the model
sections; P2 the LQR material; P3 the MPC material and Appendix B; P4 the PID material
and Appendix A; P5 the comparison, robustness and reproduction material.
