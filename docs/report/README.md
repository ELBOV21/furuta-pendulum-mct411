# docs/report

The technical report and the Phase 1 and Phase 2 submission packs.

| Folder | Holds |
|---|---|
| `figures/` | Screenshots and plots, named after the ticket that made them; the table in its README says what each shows |
| `tables/` | Result tables as CSV, written by the scripts in `analysis/`. `fp38-open-loop-validation.csv`: tests A to F of the plant validation, each with its result, tolerance and pass |
| `tables/fp61-pendulum-free-swing.csv` | Pendulum inertia and bearing friction from the free swings (FP-61): value, spread, method and data files |
| `tables/fp61-identified-parameters.csv` | Every identified rig parameter: fitted value, value in `furutaParams`, spread, method and data file. Written by `analysis/identifiedParameters.m` |

**Final report draft:** [final-report.md](final-report.md). The demo video plan is [../video-storyboard.md](../video-storyboard.md).

**Word version:** edit `final-report.md`, then rebuild `Furuta-final-report.docx` from this folder with [pandoc](https://pandoc.org) (3.14 used):

```
pandoc final-report.md -t docx --resource-path=. -o Furuta-final-report.docx
```

Finish in Word: page numbers, a table of contents if wanted, the photo and the chart screenshot. Export the PDF from Word.
