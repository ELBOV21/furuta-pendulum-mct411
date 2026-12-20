# docs/report

The technical report and the Phase 1 and Phase 2 submission packs.

| Folder | Holds |
|---|---|
| `figures/` | Screenshots and plots, named after the ticket that made them; the table in its README says what each shows |
| `tables/` | Result tables as CSV, written by the scripts in `analysis/`. `fp38-open-loop-validation.csv`: tests A to F of the plant validation, each with its result, tolerance and pass |
| `tables/fp61-pendulum-free-swing.csv` | Pendulum inertia and bearing friction from the free swings (FP-61): value, spread, method and data files |
| `tables/fp61-identified-parameters.csv` | Every identified rig parameter: fitted value, value in `furutaParams`, spread, method and data file. Written by `analysis/identifiedParameters.m` |

**Final report:** [final-report.md](final-report.md) is the source. The demo video plan is [../video-storyboard.md](../video-storyboard.md).

**Word and PDF versions:** edit `final-report.md`, close the report in Word, then from this folder run

```
py -3.12 buildReport.py
```

It needs [pandoc](https://pandoc.org) (3.14 used) and Microsoft Word. `buildReport.py` adds the cover page (`figures/cover-rig.png`) and the table of contents and converts with pandoc; `formatReport.ps1` then formats it in Word (styles, tables, figure sizes, page numbers) and writes `Furuta-final-report.docx` and `Furuta-final-report.pdf`.
