# Review record

## 24 December 2026 — report revision and CAD integration

The 46-page report supplied by the report author on 24 December 2026 is committed
unchanged; see the [revision record](REPORT_REVISION.md). `report/main.pdf` is
byte-identical to the supplied file (SHA-256 `7749d9c8…`). An earlier editorial cleanup
was reverted at the author's request. `cd report && latexmk -pdf main.tex` builds the
46-page source, and `python3 tests/check_exports.py` still passes for all 24 CSV tables
and the generated comparison rows.

The suspension CAD package was added under [`matlab/cad/`](../matlab/cad/README.md).
It does not change any simulation result. In MATLAB R2026b Update 1 the CAD
closed-loop routine ran for passive, PID, LQR and MPC on the nominal bump; its LQR
travel and body acceleration match `run_test`/`compute_metrics` to within 4.2e-17 m
and 1.1e-14 m/s². The saved `sospensione_cad.slx` simulated 3001 samples for the
default LQR case. The Simscape Multibody builder was not run because that add-on is
not installed. The damper stroke, mid-stroke equilibrium and lever ratio in
`dati_ammortizzatore.m` are assumptions, not measured linkage data.

## Integration review · 14 December 2026

## Technical evidence

The shared simulation uses the proposed D23 plant and D24 cost in [the decision log](DECISIONS.md). The earlier 1.12 and 9.26 Hz targets apply to D02. The [current validation](../matlab/plant/README.md) gives 1.1011 and 11.5021 Hz. The force input controls all four states. The contact flag marks the limit of the linear tyre model.

- [Run instructions](../README.md#reproduce-the-comparison) and [road definitions, windows and export map](guides/comparison.md)
- [Controller settings](../report/tables/baseline_design.csv), [cost matrix](../report/tables/baseline_cost.csv), [linear poles](../report/tables/linear_poles.csv) and [MPC equivalence](../report/tables/mpc_equivalence.csv)
- [Common metrics](../report/tables/comparison.csv), [frequency response](../report/tables/frequency.csv), [selection scores](../report/tables/tuning_sweep.csv) and [solver timings](../report/tables/mpc_timing.csv)
- [Report build](../report/README.md) and [12-slide draft](../slides/main.pdf). The revised report groups PID, LQR and MPC in Section 3, compares them in Section 4, concludes in Section 5 and keeps the longer studies in Appendices A–C.

MATLAB R2026b and Simulink checks passed. A clean clone of 8f598ab regenerated 473 rows and the study figures using the base MATLAB QP solver. All 24 CSVs and the generated LaTeX comparison rows passed [the export checks](../tests/check_exports.py). The common CSV matched byte for byte. Solver timing varies with hardware. The mild bump gave less than 6 × 10⁻¹¹ relative difference in travel and acceleration between the two state-feedback controllers on this run.

## Outstanding actions recorded on 14 December

| Issues | Who | Evidence still needed |
|---|---|---|
| #1, #6 | P1 and team | Record the lecturer’s limits, report length, format, template, deadline and expected model basis (O3–O5, O7). Confirm D23 and the plant and log interfaces. O1 and the development licence check O2 are covered in the decision log. |
| #8, #10, #13 | P1–P4 | Confirm D24 and the gains, record the approved settings and date, and give P5 the PID settings. Keep the separately tuned course designs distinct from the common baseline. |
| #20 | Team | Resolve the pending settings before declaring the 20 December technical freeze. Regenerate affected results if the approved inputs change. |
| #21 | P1 and team | Hold the 23 December discussion and record any changes to the conclusions. |
| #27, #28 | P1–P3 for PID, P4–P5 for LQR/MPC | Independently repeat the README steps in fresh clones. Record commit, software, discrepancies and whether the conclusions follow. |
| #29, #30 | All five and the designated submitter | Time the 28 December rehearsal. Complete the private five-person author list, check the final package and record five approvals. Confirm the actual deadline before the planned 29 December upload. Record the receipt and tag the submitted commit as `v1.0-submission`. |

Keep personal details and submission receipts private. The public project can record the outcome by role. See the [calendar](MEETINGS.md) for the planned dates.
