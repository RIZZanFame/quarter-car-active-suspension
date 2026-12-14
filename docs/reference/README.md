# Reference material

External sources and the original project material live here.

## Official project brief

`project-brief-tongji-redacted.pdf` — *Design and Performance Evaluation of a Two-Degree-of-Freedom
Quarter-Car Active Vehicle Suspension System*, School of Mechanical Engineering, Tongji University,
**29 October 2026**, course *Project for Fundamentals of Control Engineering*.

This is the authoritative requirements document: it defines the five-part study structure and the
plant representation (Rajamani state vector, road velocity as disturbance). The copy committed here
is **redacted** — the student name, student ID and e-mail address have been removed because this
repository is public. The unredacted original is kept by the team outside version control.

Traceability of the requirements to the repository and the report:
[`docs/REQUIREMENTS.md`](../REQUIREMENTS.md).

## Group work plan

The agreed execution plan (`Active Suspension Control Project – Work Plan`, 3 December 2026, shared
in the group chat) is transcribed, with all tables and dates, into
[`docs/WORKPLAN.md`](../WORKPLAN.md). If you have the PDF, drop it in this folder as
`work-plan-2026-12-03.pdf`.

## Plant and parameters

* MathWorks, *Active Suspension Control Design* — the reference example named in the official brief:
  <https://www.mathworks.com/help/robust/gs/active-suspension-control-design.html>. Physical
  parameters: `mb` = 300 kg, `mw` = 60 kg, `bs` = 1 000 N·s/m, `ks` = 16 000 N/m,
  `kt` = 190 000 N/m. These were the project values until 13 Dec; they are now superseded by the group
  `model1` set in [`params.m`](../../matlab/params.m) (400 kg / 50 kg / 2 000 N·s/m / 20 000 N/m /
  250 000 N/m, DECISIONS.md D23). The example formulates
  the plant with body/wheel displacements; the repository uses the brief's Rajamani state vector
  instead and keeps the displacement form as a cross-check
  ([`docs/REQUIREMENTS.md`](../REQUIREMENTS.md) §4).
* R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012 — the textbook cited by the
  official brief for the quarter-car model and its state-space representation (chapter on active
  automotive suspensions).

## Controller references (cite in the report, do not copy)

* PID: any standard control textbook for root-locus/loop-shaping tuning; derivative filtering and
  anti-windup (clamping or back-calculation).
* LQR: Bryson's rule for weight normalisation; the state-input cross term when acceleration is
  penalised (`lqr` with the 5-argument form, or `lqry`).
* MPC: Mayne et al., *Constrained model predictive control: stability and optimality* (Automatica,
  2000) — background on constraint handling and horizons.
* Invariant points of active suspension (optional discussion): Hedrick & Butsuen (1990).

## How to add a reference

Add the full citation (authors, title, venue, year, DOI/URL) and say which part of the report uses
it. If you copy a PDF into this folder, make sure its redistribution is allowed and that it contains
no personal data; otherwise keep the citation only.
