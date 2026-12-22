# Report revision: who edits which pages

This is the single file for the prose-revision pass. It divides the final report into pages and
gives each of the five people one set of pages to revise.

- Reference: `report/main.pdf` (35 PDF pages).
- Page numbers below are the printed page numbers at the bottom of the report: title page `i`,
  abstract and contents `ii`, then `1`–`33`.
- The title page, abstract and contents are fine as they are and are **not** part of the pass.
  The pass covers numbered pages 1–33 only.

## 1. The division at a glance

| Person | Sections to revise | Printed pages | Amount of text |
|---|---|---|---:|
| **Anita Corpetti** (P1) | §1, §2, §6, References | 1–5, 12, 33 | 5.41 |
| **Roman Philipp Oermann** (P2) | §3 opening, §3.2 | 5–6 | 0.78 |
| **Luigi Latagliata** (P3) | §3.3, Appendix B | 6–7, 24–31 | 8.20 |
| **Matteo Rizzolio** (P4) | §3.1, Appendix A.1–A.4 | 5–6, 13–16 | 4.11 |
| **Anna Murati** (P5) | §4, §5, Appendix A.5–A.8, Appendix C | 7–11, 16–23, 32 | 11.62 |
| | **Total** | **1–33** | **30.11** |

"Amount of text" is measured in full pages: 1.00 is one full page of text, including the tables
and figures in that section. It is not the number of page numbers spanned, because sections
start and end in the middle of pages. The figures are rounded; the total is computed before
rounding.

The shares follow who wrote each part, so they are not equal. If you want a more equal split,
the easiest change is to give Appendix A.5–A.8 (6.51 pages) to Roman: Roman would have 7.29 and
Anna 5.11; everyone else stays the same.

## 2. Exact pages and where to find the text

| Person | Block | Printed pages | Amount | File |
|---|---|---|---:|---|
| Anita Corpetti (P1) | §1 How much suspension travel do we need to save? | 1 | 0.44 | `report/sections/01-objective.tex` |
| Anita Corpetti (P1) | §2 Mechanical system modelling and dynamic analysis | 1–5 | 4.27 | `report/sections/02-modelling.tex` |
| Anita Corpetti (P1) | §6 Conclusions and engineering implications | 12 | 0.38 | `report/sections/04-comparison.tex` (last section) |
| Anita Corpetti (P1) | References | 33 | 0.32 | `report/main.tex` (end of file) |
| Roman Philipp Oermann (P2) | §3 opening: shared cost and normalisation, up to §3.1 | 5 | 0.19 | `report/sections/03-summary.tex` (first part) |
| Roman Philipp Oermann (P2) | §3.2 Discrete linear quadratic regulator | 6 | 0.59 | `report/sections/03b-lqr.tex` |
| Luigi Latagliata (P3) | §3.3 Predictive control with explicit limits | 6–7 | 0.27 | `report/sections/03-summary.tex` (last part) |
| Luigi Latagliata (P3) | Appendix B Predictive control and cost sensitivity | 24–31 | 7.93 | `report/sections/03c-mpc.tex` |
| Matteo Rizzolio (P4) | §3.1 Filtered PID on travel | 5–6 | 0.40 | `report/sections/03-summary.tex` (middle) |
| Matteo Rizzolio (P4) | Appendix A heading and A.1–A.4 | 13–16 | 3.71 | `report/sections/03-control-strategies.tex` (start) |
| Anna Murati (P5) | §4 Numerical implementation and simulation | 7 | 0.83 | `report/sections/04-comparison.tex` (first part) |
| Anna Murati (P5) | §5 Comparative performance and robustness | 8–11 | 3.32 | `report/sections/04-comparison.tex` (middle) |
| Anna Murati (P5) | Appendix A.5–A.8 | 16–23 | 6.51 | `report/sections/03-control-strategies.tex` (end) |
| Anna Murati (P5) | Appendix C Code and reproduction | 32 | 0.96 | `report/sections/05-code.tex` |

Two files are shared by several people:

- `report/sections/03-summary.tex` holds the §3 opening (Roman), §3.1 (Matteo) and §3.3 (Luigi).
- `report/sections/04-comparison.tex` holds §4–§5 (Anna) and §6 (Anita).

Edit only your own section in those files.

## 3. Page-by-page map

Use this table when a page contains more than one person's text. Each person edits only their own
section on that page.

| Page | What is on the page — who edits it |
|---|---|
| 1 | §1; §2 and §2.1 start — Anita Corpetti |
| 2 | §2.1 ends, §2.2, §2.3, §2.3.1 starts — Anita Corpetti |
| 3 | §2.3.1 ends, §2.3.2 starts — Anita Corpetti |
| 4 | §2.3.2 — Anita Corpetti |
| 5 | §2.4 — Anita Corpetti; §3 opening — Roman Philipp Oermann; §3.1 starts — Matteo Rizzolio |
| 6 | §3.1 ends — Matteo Rizzolio; §3.2 — Roman Philipp Oermann; §3.3 starts — Luigi Latagliata |
| 7 | §3.3 ends — Luigi Latagliata; §4 — Anna Murati |
| 8 | §5 and §5.1 start — Anna Murati |
| 9 | §5.1 ends, §5.2 starts — Anna Murati |
| 10 | §5.2 ends, §5.3 starts — Anna Murati |
| 11 | §5.3 ends — Anna Murati (text ends at 38% of the page) |
| 12 | §6 — Anita Corpetti (text ends at 44% of the page) |
| 13 | Appendix A heading and A.1 start — Matteo Rizzolio |
| 14 | A.1 ends, A.2, A.3 starts — Matteo Rizzolio |
| 15 | A.3 ends, A.4 starts — Matteo Rizzolio |
| 16 | A.4 ends — Matteo Rizzolio; A.5 starts — Anna Murati |
| 17 | A.5 — Anna Murati |
| 18 | A.5 ends, A.6 starts — Anna Murati |
| 19 | A.6 — Anna Murati |
| 20 | A.6 ends, A.7 starts — Anna Murati |
| 21 | A.7 — Anna Murati |
| 22 | A.7 — Anna Murati |
| 23 | A.8 — Anna Murati (text ends at 29% of the page) |
| 24 | Appendix B heading, B.1–B.4 start — Luigi Latagliata |
| 25 | B.4 ends, B.5 starts — Luigi Latagliata |
| 26 | B.5 ends, B.6, B.7 starts — Luigi Latagliata |
| 27 | B.7 ends, B.8 starts — Luigi Latagliata |
| 28 | B.9 — Luigi Latagliata |
| 29 | B.10, B.11 starts — Luigi Latagliata |
| 30 | B.11 ends, B.12 starts — Luigi Latagliata |
| 31 | B.12 ends, B.13, B.14 — Luigi Latagliata |
| 32 | Appendix C — Anna Murati |
| 33 | References — Anita Corpetti |

## 4. Rules for the pass

1. **Only rewrite prose in your own sections.** Do not change results, numbers, equations,
   labels, tables or figures. If a claim looks wrong, tell the section owner and Anita Corpetti
   (P1, report editor).
2. **Boundary pages are shared.** If a page has more than one name in the page map, edit only
   your own text on it.
3. **Do not edit generated files.** `report/tables/` and `report/figures/` come from the scripts
   and must stay as they are.
4. **Keep the report's style:** British spelling (modelling, tyre, programme), the existing
   symbols (`b_s`, $u \equiv F_a$) and the citation style.
5. **No Git branches or pull requests are needed for this pass.** Edit your section and send
   the changed text or file to Anita Corpetti (P1). She merges the five sets of changes,
   rebuilds the PDF and does the final consistency check. If you would rather not edit the
   `.tex` file, send the rewritten paragraphs with their page numbers.
6. **Page numbers may move after the rebuild.** Use the section titles to find your text, not
   the page numbers alone.

## 5. Note on section numbers

The older plan uses different section numbers: PID, LQR and MPC were later grouped into
§3.1–§3.3, implementation is §4, comparison and robustness are §5, conclusions are §6, and the
long controller studies are Appendices A–C. This file already uses the current report.
