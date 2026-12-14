# Project set-up and collaboration report (LaTeX)

Status report for the initial phase of the project: agreed scope and plant, repository
architecture, interface contracts, collaboration rules, verification evidence and the points
still open at the 3 December meeting. The directory names and 300/60 kg plant in this dated report describe the initial checkout. For the current plant and cost see [D23 and D24](../DECISIONS.md). The [project map](../../README.md#project-map) gives the current paths.

| Item | Value |
|---|---|
| Source | `main.tex` |
| Scope source | official project brief (Tongji University, 29 October 2026) — see `docs/REQUIREMENTS.md` |
| Compiled | `main.pdf` (committed, so the group can read it without a TeX installation) |
| Owner | Person 1 (model owner, report editor) |
| Version | 1.1 — 3 December 2026 (aligned with the official brief of 29 October 2026) |

## Build

Requires a TeX Live distribution with `pdflatex` and `latexmk` (any recent release).

```bash
latexmk -pdf main.tex     # build main.pdf
latexmk -c                # remove auxiliary files, keep main.pdf
latexmk -C                # full clean, removes main.pdf too
```

Auxiliary files (`*.aux`, `*.log`, `*.out`, `*.toc`, `*.fls`, `*.fdb_latexmk`) are
git-ignored. Commit `main.tex`, `main.pdf` and this README.

## Editing rules

* Numbers in Section 2 come from `params.m`; if a parameter changes, change it there first and
  update both the report and `docs/DECISIONS.md`.
* Dates, gates, issue counts and milestones must match `docs/WORKPLAN.md` and the GitHub
  milestones; the report is a snapshot and should say "at the date of this report" for values
  that evolve.
* No personal names, e-mail addresses or student identifiers: the repository is public and
  people are referred to as P1--P5.
* When the document is revised, update the version and date on the title page and mention the
  change in the pull-request description.
