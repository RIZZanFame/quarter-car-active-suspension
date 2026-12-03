# Reference material

External sources and the original project material live here.

## Agreed work plan

The original PDF (`Active Suspension Control Project – Work Plan`, 3 December 2026, shared in the
group chat) is transcribed, with all tables and dates, into
[`docs/WORKPLAN.md`](../WORKPLAN.md). If you have the PDF, drop it in this folder as
`work-plan-2026-12-03.pdf` so the group keeps a copy in the repository.

## Plant and parameters

- MathWorks, *Robust Control of Active Suspension* — the parameter set and plant structure used here
  ($m_s$ = 300 kg, $m_u$ = 60 kg, $k_s$ = 16 000 N/m, $c_s$ = 1 000 N·s/m,
  $k_t$ = 190 000 N/m). Note the example expresses force in kN; the conversion happens once in
  `params.m`.
- Quarter-car ride dynamics: standard 2-DOF quarter-car formulation, e.g. Gillespie, *Fundamentals
  of Vehicle Dynamics*; Wong, *Theory of Ground Vehicles* — cite the edition you actually use.

## Controller references (cite in the report, do not copy)

- PID: any standard control textbook for root-locus/loop-shaping tuning; derivative filtering and
  anti-windup (clamping or back-calculation).
- LQR: Bryson's rule for weight normalisation; the state–input cross term when acceleration is
  penalised (`lqr` with the 5-argument form, or `lqry`).
- MPC: Mayne et al., *Constrained model predictive control: stability and optimality* (Automatica,
  2000) — background on constraint handling and horizons.
- Invariant points of active suspension (optional discussion): Hedrick & Butsuen (1990).

## How to add a reference

Add the full citation (authors, title, venue, year, DOI/URL) and say which part of the report uses
it. If you copy a PDF into this folder, make sure its redistribution is allowed; otherwise keep the
citation only.
