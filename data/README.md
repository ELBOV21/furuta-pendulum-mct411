# data

Experiment logs. File name: `YYYY-MM-DD_<controller>_<test>_runN.mat`. Each file stores the signals, the sample time, the controller gains and the git commit hash it was recorded with.

Keep files small. Do not commit raw video.

| Files | Test | Used by |
|---|---|---|
| `2026-11-18_none_freeswing_run2.mat` to `run8.mat` | Pendulum free swings with the 609ZZ bearing, motor off, MT6701 at 200 Hz (`swing` struct: raw counts, angle, notes, git commit). Runs 6 to 8 from about 30° give the parameters; runs 2 to 5 are large swings | `analysis/pendulumFreeSwing.m` (FP-61) |
