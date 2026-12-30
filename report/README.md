# How to read and reproduce the report

Start with the comparison in Section 4. On the same 50 mm bump, LQR uses 31.5 mm of suspension travel with our shared weights and 46.1 mm with the alternative weights in Appendix B. The second setting gives a much smoother ride. Before comparing controllers, check which of those two objectives the figures refer to.

The report is the 46-page version supplied by the report author on 24 December 2026, committed unchanged; see the [revision record](../docs/REPORT_REVISION.md). The file is [main.pdf](main.pdf).

## Build the report

From the repository root, run

```sh
cd report
latexmk -pdf main.tex
```

This builds `main.pdf` from the committed `metadata.tex`, so the title page lists all five students; the built PDF is committed at `report/main.pdf` (D25). To replace the list, edit `metadata.tex` and give each student a distinct field letter A–E: `\studentA`, `\studentAID`, `\studentAEmail`, then B, and so on. Reusing a letter overwrites the earlier student. `metadata.example.tex` holds the blank placeholders.

The report is 56 PDF pages, blank pages for booklet printing included: title page, contents, Sections 1–5, Appendices A–C and references. The code is not part of the report.

## What is in the report

| Part | Source | Content |
|---|---|---|
| 1 Introduction and project objectives | [01-objective.tex](sections/01-objective.tex) | Research question, four objectives and report organisation |
| 2 Quarter-car dynamics and numerical simulation methodology | [02-modelling.tex](sections/02-modelling.tex) | Reduction from the full car, equations, state space, parameters, road inputs, numerical settings and model checks |
| 3 Control strategies and theoretical formulation | [03-summary.tex](sections/03-summary.tex), [03b-lqr.tex](sections/03b-lqr.tex) | Filtered PID, discrete LQR and constrained MPC defined on the common cost |
| 4 Comparative performance and robustness | [04-comparison.tex](sections/04-comparison.tex) | Test matrix, indices, time and frequency results, tuning, mass and speed sensitivity, saturation and limits |
| 5 Conclusions and engineering implications | [04-comparison.tex](sections/04-comparison.tex) (last section) | Findings, trade-offs, limitations and recommendations |
| A PID derivation and Simulink validation | [03-control-strategies.tex](sections/03-control-strategies.tex) | PID loop, invariant zeros, anti-windup, tuning, stability and Simulink checks |
| B Predictive control and cost sensitivity | [03c-mpc.tex](sections/03c-mpc.tex) | Discretisation, terminal cost, QP, constraints, equivalence, saturation, cost sensitivity and timing |
| C LQR design, road tests and conclusions | [03d-lqr-checks.tex](sections/03d-lqr-checks.tex) | Meaning of the gain, stability, change of weights, mixed course, robustness and the 19 tests |
| References | [main.tex](main.tex) | Rajamani and the course references |

## Where to check a result

| Question | Section and source |
|---|---|
| What would justify adding an actuator? | [1. Introduction and objectives](sections/01-objective.tex) |
| How do we calculate travel, body acceleration and tyre load? | [2. Quarter-car dynamics](sections/02-modelling.tex) |
| What does each controller measure and how does it choose the force? | [3. Control strategies](sections/03-summary.tex), [3.2 LQR](sections/03b-lqr.tex) |
| Which inputs, indices and limits stay fixed? | [4.1 Comparative evaluation methodology](sections/04-comparison.tex) |
| How do the results change with road, tuning, mass and speed? | [4.2–4.5](sections/04-comparison.tex) |
| Under which conditions would we choose each design? | [5. Conclusions](sections/04-comparison.tex) |
| How do the individual studies and the common run differ? | [A. PID and Simulink](sections/03-control-strategies.tex), [B. MPC and cost sensitivity](sections/03c-mpc.tex), [C. Reproduction code](sections/05-code.tex) |

## Check the numbers

Follow the [MATLAB instructions](../README.md#reproduce-the-comparison) in a fresh clone. The [test protocol](../docs/guides/comparison.md) gives the road dimensions, seeds, time windows and figure generators. The baseline table in Section 4 (`tab:shared`) reads [generated rows](tables/comparison_rows.tex) from the same run that produces [comparison.csv](tables/comparison.csv). If a number changes, regenerate the table and check the sentences that cite it.

For the common comparison we integrate over time. The individual studies average samples, so the last decimal can differ. The MPC solver timings refer to the original toolbox run. The base MATLAB solver reproduced its nine non-timing tables within an absolute or relative tolerance of 1e-8. The [export check](../tests/check_exports.py) allows 1e-3 for the Simulink PID tables.

When revising a figure, keep its units and comparison case visible. Number figures and tables in the order they appear, then check that each conclusion points to a measurement the reader can find.
