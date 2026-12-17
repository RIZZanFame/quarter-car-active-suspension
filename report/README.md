# How to read and reproduce the report

Start with the comparison in chapter 5. On the same 50 mm bump, LQR uses 31.5 mm of suspension travel with our shared weights and 46.1 mm with the alternative weights in Appendix B. The second setting gives a much smoother ride. Before comparing controllers, check which of those two objectives the figures refer to.

## Build the report

From the repository root, run

```sh
cd report
latexmk -pdf main.tex
```

This builds `main.pdf` from the committed `metadata.tex`, so the title page lists all five students; the built PDF is committed at `report/main.pdf` (D25). To replace the list, edit `metadata.tex` and give each student a distinct field letter A–E: `\studentA`, `\studentAID`, `\studentAEmail`, then B, and so on. Reusing a letter overwrites the earlier student. `metadata.example.tex` holds the blank placeholders.

The working target is 12–16 pages for chapters 1–6, plus appendices. P1 edits the report. The team still needs to confirm the length and template with the lecturer. See the [review record](../docs/REVIEW.md) and the [course requirements](../docs/REQUIREMENTS.md).

## Where to check a result

| Question | Section and source | Owner |
|---|---|---|
| What would justify adding an actuator? | [1. Objective](sections/01-objective.tex) | P1 |
| How do we calculate travel, body acceleration and tyre load? | [2. Mechanical model](sections/02-modelling.tex) | P1 |
| What does each controller measure and how does it choose the force? | [3. PID and MPC](sections/03-summary.tex) and [LQR](sections/03b-lqr.tex) | P4–P5, P3, P2 |
| Which inputs and settings stay fixed? | [4. Implementation and simulation](sections/04-comparison.tex) | P5 and team |
| How do the results change with road, mass and force limits? | [5. Comparison and robustness](sections/04-comparison.tex) | P5 and team |
| Under which conditions would we choose each design? | [6. Conclusions](sections/04-comparison.tex) | Team |
| How do the individual studies and the common run differ? | [A. PID and Simulink](sections/03-control-strategies.tex), [B. MPC and alternative weights](sections/03c-mpc.tex), [C. Reproduction code](sections/05-code.tex) | P4–P5, P3, P5 |

## Check the numbers

Follow the [MATLAB instructions](../README.md#reproduce-the-comparison) in a fresh clone. The [test protocol](../docs/guides/comparison.md) gives the road dimensions, seeds, time windows and figure generators. The table in chapter 5 reads [generated rows](tables/comparison_rows.tex) from the same run that produces [comparison.csv](tables/comparison.csv). If a number changes, regenerate the table and check the sentences that cite it.

For the common comparison we integrate over time. The individual studies average samples, so the last decimal can differ. Appendix C explains the 1 ms difference in recovery time. The MPC solver timings refer to the original toolbox run. The base MATLAB solver reproduced its nine non-timing tables within an absolute or relative tolerance of 1e-8. The [export check](../tests/check_exports.py) allows 1e-3 for the Simulink PID tables.

When revising a figure, keep its units and comparison case visible. Number figures and tables in the order they appear, then check that each conclusion points to a measurement the reader can find.
