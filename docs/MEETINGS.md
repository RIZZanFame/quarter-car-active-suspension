# Meetings and minutes

20–30 minutes, on 3, 6, 10, 13, 17, 20, 23 and 28 December. **Every person shows:** the latest
runnable version, the next deliverable, and any blocker — in that order, two minutes each.

Minutes are short: decisions, blockers, who does what by when. Decisions that change numbers or
interfaces are copied into [`DECISIONS.md`](DECISIONS.md); tasks into the GitHub issue board.

---

## Calendar

| Date | Week | Focus | Gate that day |
|---|---|---|---|
| Thu 3 Dec | W1 | Kick-off: confirm open points with the lecturer, agree limits, toolboxes, week-1 split, repository walkthrough | — |
| Sun 6 Dec | W1 | Model review: one validated plant, test-bench interface agreed | **6 Dec gate** |
| Thu 10 Dec | W2 | Integration check: all three controllers running and stable | **10 Dec gate** |
| Sun 13 Dec | W2 | Freeze day: final Q/R, frozen PID/LQR/MPC gains, interfaces verified | **13 Dec gate** |
| Thu 17 Dec | W3 | Nominal comparison review: merged metric tables and figures | **17 Dec gate** |
| Sun 20 Dec | W3 | Technical freeze: no new simulations after this point | **20 Dec gate** |
| Wed 23 Dec | W4 | Full report and slides drafted; joint discussion (§8) led by P1 | **23 Dec gate** |
| Mon 28 Dec | W5 | Presentation rehearsal and submission-package approval | **29 Dec gate** |

Key deadlines: **23 Dec** full draft · **29 Dec** submission-ready package · 24–26 Dec contingency
only (fixes, no new scope).

---

## Minutes template

```markdown
### YYYY-MM-DD — meeting title (20 min)

**Present:** P1, P2, …   **Absent:** …

**Show and tell (2 min each)**
- P1: <latest runnable thing> → <next> → <blocker>
- …

**Decisions**
- <decision> → recorded as D__ in DECISIONS.md (or "no decision needed")

**Blockers / risks**
- <blocker> — owner: P_, action: …

**Actions**
- [ ] <action> — P_ — due YYYY-MM-DD
```

---

## Minutes

### 2026-12-03 — Kick-off

**Present:** P1, P2, P3, P4, P5

**Agenda**
1. Review the official project brief (29 October 2026): five-part study structure, Rajamani state
   representation, parameter set, report organisation — see `docs/REQUIREMENTS.md`.
2. Confirm with the lecturer (P1): force/travel limits, metrics, report length, submission deadline,
   report format, toolbox availability (open points O2–O5, O7).
3. P3: MATLAB and toolbox availability, MPC Toolbox.
4. Walk through the repository: `params.m`, `matlab/plant/`, test bench, branch/PR workflow.
5. Freeze the week-1 split (P1–P5 tasks from the work plan) and the 6 Dec gate.

**Show and tell**
- P1: —
- P2: —
- P3: —
- P4: —
- P5: —

**Decisions**
- *(to be filled)*

**Blockers / risks**
- *(to be filled)*

**Actions**
- [ ] P1: ask the lecturer the open points O2–O5 and O7, and brief the group on the official brief.
- [ ] P3: check MATLAB/Simulink/MPC Toolbox licences and record in DECISIONS.md.
- [ ] All: accept the GitHub collaborator invitation, clone, run `params()`.

## 14 December 2026 · Repository verification

This entry records test results only. The calendar above lists planned meetings.

- **Integration (#12).** Filtered PID, discrete LQR and constrained MPC ran through the same logging interface as passive. Closed-loop linear poles passed stability checks. The MPC linear check describes inactive constraints.
- **Nominal comparison (#19).** The bump, irregular-road and frequency studies are in the [comparison exports](../report/tables/). A clean run reproduced the 473 common rows and passed all 24 CSV checks.
- **Draft (#26).** The report builds with 12 main pages plus appendices. The presentation has 12 slides. The timed rehearsal remains scheduled for 28 December.
- **Pending.** See [the review record](REVIEW.md) for approvals and independent checks still needed.

## 24 December 2026 · Report revision and CAD integration

- **Report revision.** The 46-page report supplied by the report author is committed unchanged, matching the supplied PDF byte for byte (see [the revision record](REPORT_REVISION.md)). An earlier editorial cleanup was reverted at the author's request, so the draft notes in the source remain. `latexmk` builds the 46-page source and `tests/check_exports.py` passes.
- **CAD package.** The suspension CAD animation was added under [`matlab/cad/`](../matlab/cad/README.md). The closed-loop CAD routine ran for passive, PID, LQR and MPC on the nominal bump; the LQR result matches the common comparison to within 4.2e-17 m in travel. The saved Simulink model ran 3001 samples for LQR. The Simscape Multibody builder remains unverified (add-on not installed).
- **Pending.** The 14 December [review actions](REVIEW.md) and the independent reproduction and submission approvals remain open.
