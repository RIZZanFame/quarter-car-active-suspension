<!--
  Pull request template — see CONTRIBUTING.md section 3.
  Title: same style as a commit, e.g. "feat(plant): add build_plant with A, B, E"
-->

## What this PR does

<!-- One or two sentences. -->

Closes #

## Area

- [ ] `params.m` / `plant/` (P1)
- [ ] `controllers/lqr_design.m` / `weights.m` (P2)
- [ ] `controllers/mpc_design.m` (P3)
- [ ] `controllers/pid_design.m` (P4–P5)
- [ ] `roads/` / `tests/` / `metrics/` / `plots/` (P5)
- [ ] `report/` / `slides/`
- [ ] `docs/` / repository organisation

## Checklist

- [ ] Runs from a clean MATLAB session with only `addpath(genpath(pwd))`.
- [ ] No numbers outside `params.m`; parameters added there are listed below.
- [ ] If results/figures changed: produced by a script, fixed seeds, saved in the right folder
      (`results/` ignored, `report/figures/` / `report/tables/` committed).
- [ ] Interface unchanged — or changed deliberately and announced to the affected people.
- [ ] No personal data, student IDs, lecturer material, licence files or secrets.
- [ ] Docs updated if a decision or a number changed (`docs/DECISIONS.md`).

## How to check it

<!-- The reviewer's smoke check: commands to run, expected result. -->

```matlab
addpath(genpath(pwd)); p = params();
```

## Reviewer

- [ ] Reviewed by someone from the **other** team (PID ↔ state-space).
