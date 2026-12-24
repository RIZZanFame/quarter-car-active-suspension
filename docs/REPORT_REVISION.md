# Report revision record — 24 December 2026

The report in [`report/`](../report) is the 46-page version supplied by the report
author on 24 December 2026 and is committed unchanged. `main.tex`, the files in
`sections/`, `metadata.tex` and `main.pdf` match the supplied files; the PDF SHA-256 is
`7749d9c86c40dbee37285a5e54bd17e95a1da283fd014ce6d6a5f2f30d209e6b`.

An earlier editorial cleanup (removing the author's draft notes, completing the
abstract, removing the teacher row, reducing the contents depth) was reverted at the
author's request. The red draft notes in the source are part of the supplied version.
Do not edit the report text without the author's agreement.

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

The previous 35-page edition had six sections plus appendices. This version groups
the three controllers into Section 3 and keeps the long PID and MPC studies in
Appendices A and B.

## Checks

- `cd report && latexmk -pdf main.tex` builds 46 pages.
- The table of contents has 76 entries and its page numbers match the supplied
  `main.pdf`.
- `python3 tests/check_exports.py` passes for all 24 CSV tables and the generated
  comparison rows.
- No simulation table or figure was regenerated.

## Section ownership

The report follows the contribution record: P1 edited the report and the model
sections; P2 the LQR material; P3 the MPC material and Appendix B; P4 the PID material
and Appendix A; P5 the comparison, robustness and reproduction material.
