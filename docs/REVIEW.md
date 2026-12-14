# Integration review · 14 December 2026

## Technical evidence

The shared simulation uses the proposed D23 plant and D24 cost in [the decision log](DECISIONS.md). The earlier 1.12 and 9.26 Hz targets apply to D02. The [current validation](../matlab/plant/README.md) gives 1.1011 and 11.5021 Hz. The force input controls all four states. The contact flag marks the limit of the linear tyre model.

- [Run instructions](../README.md#reproduce-the-comparison) and [road definitions, windows and export map](guides/comparison.md)
- [Controller settings](../report/tables/baseline_design.csv), [cost matrix](../report/tables/baseline_cost.csv), [linear poles](../report/tables/linear_poles.csv) and [MPC equivalence](../report/tables/mpc_equivalence.csv)
- [Common metrics](../report/tables/comparison.csv), [frequency response](../report/tables/frequency.csv), [selection scores](../report/tables/tuning_sweep.csv) and [solver timings](../report/tables/mpc_timing.csv)
- [Report build](../report/README.md) and [12-slide draft](../slides/main.pdf). The work plan’s PID, LQR and MPC sections are now grouped in chapter 3. Chapters 4–6 cover implementation, comparisons and conclusions. Appendices A–C contain the longer controller studies and reproduction code.

MATLAB R2026b and Simulink checks passed. A clean clone of 8f598ab regenerated 473 rows and the study figures using the base MATLAB QP solver. All 24 CSVs and the generated LaTeX comparison rows passed [the export checks](../tests/check_exports.py). The common CSV matched byte for byte. Solver timing varies with hardware. The mild bump gave less than 6 × 10⁻¹¹ relative difference in travel and acceleration between the two state-feedback controllers on this run.

## Outstanding actions

| Issues | Who | Evidence still needed |
|---|---|---|
| #1, #6 | P1 and team | Record the lecturer’s limits, report length, format, template, deadline and expected model basis (O3–O5, O7). Confirm D23 and the plant and log interfaces. O1 and the development licence check O2 are covered in the decision log. |
| #8, #10, #13 | P1–P4 | Confirm D24 and the gains, record the approved settings and date, and give P5 the PID settings. Keep the separately tuned course designs distinct from the common baseline. |
| #20 | Team | Resolve the pending settings before declaring the 20 December technical freeze. Regenerate affected results if the approved inputs change. |
| #21 | P1 and team | Hold the 23 December discussion and record any changes to the conclusions. |
| #27, #28 | P1–P3 for PID, P4–P5 for LQR/MPC | Independently repeat the README steps in fresh clones. Record commit, software, discrepancies and whether the conclusions follow. |
| #29, #30 | All five and the designated submitter | Time the 28 December rehearsal. Complete the private five-person author list, check the final package and record five approvals. Confirm the actual deadline before the planned 29 December upload. Record the receipt and tag the submitted commit as `v1.0-submission`. |

Keep personal details and submission receipts private. The public project can record the outcome by role. See the [calendar](MEETINGS.md) for the planned dates.
