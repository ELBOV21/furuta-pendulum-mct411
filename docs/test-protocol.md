# Benchmark test protocol

How PID, pole placement and LQR are compared, in simulation and on the rig (FP-88, spec section 4.7). Everything here is fixed **before** the benchmark runs (FP-89 rig campaign, FP-90 robustness, FP-91 comparison table). Change it only by changing this page first.

The metrics are computed by [analysis/benchmarkMetrics.m](../analysis/benchmarkMetrics.m) from the functions in [analysis/+metrics](../analysis/+metrics) (FP-87), the same code for simulation and rig runs.

**Status:** proposed 2026-11-28. To be reviewed by roles C and D.

## Setup

| | Rig | Simulation |
|---|---|---|
| Gains | the rig's (`params/rigGains.m`, built with `rigBuild`) | the design (report), and the rig's for the simulation-versus-experiment comparison (`gainSet("rig")`) |
| Plant | the rig | `FurutaPlantAnalytic` with the harness effects; for rig comparisons the backlash plant with **4° of play**: it gives the rig's 11 Hz chatter, 2.1° rms against the rig's 2.9° and 6.6 V rms against 7.3 V; 5° fits better ([sim-vs-experiment.md](sim-vs-experiment.md), FP-92) |
| MAX VOLTAGE | **11 V** for every benchmark run | P.uLimit (10 V) for the design; 11 V with the rig's gains |
| Arm target | 0°, except in the step test | 0° |
| Before | [docs/rig-checklist.md](rig-checklist.md) | — |

## The tests

Each run holds **one** test. Record each run with the console's RECORD and the **test name** in the table, so the file is `YYYY-MM-DD_<law>_<test>_runN.mat`.

| Test (name) | What is done | Start of the window | Window | Error | Band |
|---|---|---|---|---|---|
| **Physical disturbance** (`release`) | The pendulum is held still at **+5°** against the gauge, leaning toward the arm's positive direction; ENABLE on and let go **at once**: while it is held, the arm keeps accelerating to bring it up | rig: the first Stabilize step; simulation: t = 0 of the `disturbance` scenario | 5 s | θ1 from upright | 1° |
| **Software-injected disturbance** (`step`) | Balancing, settled for at least 5 s: ARM TARGET from 0 to **+20°**; after 10 s back to 0 (a second step, in the same run) | rig: the first change of the recorded arm target; simulation: t = 0 of a run started with the arm at −20° from its target | 10 s | θ0 minus the new target | 5° |
| **Hold** (`hold`) | Quiet balancing, nobody touches the rig | rig: 2 s after the catch; simulation: t = 0 | 30 s | θ1 from upright | 1° |
| **Handover** (from the `swingUp` runs) | Nothing extra: every caught swing-up is an event. The hands-free stand-in for the release: it starts from wherever the swing-up delivers the pendulum (within the capture region, still moving), not from a fixed 5° | the step of each catch (SwingUp to Stabilize) | 2.5 s | θ1 from upright | 1° |
| **Swing-up** (`swingUp`) | From hanging still: SWING-UP and ENABLE on; after each catch, knock the pendulum down by hand | — | the whole run | — | — |

The software-injected step is the standard disturbance of the benchmark: it is the same every time, comes from the console, and is recorded. The physical release depends on the operator, but it is the disturbance of the requirements ([docs/requirements.md](requirements.md)).

## Metrics

For `release`, `step` and `hold` (`benchmarkMetrics(run, test)`); angles in degrees, times in seconds, voltage in volts:

| Metric | Definition |
|---|---|
| maximum deviation | largest \|e\| in the window |
| rise time | time from the first sample at or below 90 % of the starting \|e\| to the first at or below 10 % (Inf if it never gets there) |
| peak time | time of the largest excursion past the reference, on the side opposite to the start (NaN if none) |
| overshoot | that excursion, in % of \|e\| at the start |
| settling time | first time after which \|e\| stays inside the band; Inf if it never does within the window |
| steady-state error | mean and rms of e over the last 1 s of the window |
| IAE, ISE, ITAE | ∫\|e\| dt, ∫e² dt, ∫(t − t₀)\|e\| dt over the window |
| peak and rms control | of the voltage that reached the motor (rig) or the controller's output (simulation) |
| saturation | fraction of the window with \|u\| within 1 % of MAX VOLTAGE |
| arm / pendulum max | largest \|θ0\| and \|θ1\| in the window; for the step, how far the pendulum leans while the arm moves |
| held | Stabilize throughout the window |

For `swingUp`: `swingUpAttempts(run)`, the attempts caught within 10 s without the arm limit, the median catch time and the worst arm angle (FP-68).

## Repeats

| | Rig (FP-89) | Simulation |
|---|---|---|
| `release` | 3 per law | 1 per law and gain set (it is deterministic) |
| `step` | 3 per law (each run gives 2 steps; the first is reported) | 1 per law and gain set |
| `hold` | 1 per law (30 s) | 1 per law and gain set |
| `swingUp` | 1 run of at least 10 attempts | the 10 cases of FP-68 |
| robustness (FP-90) | — | each law at the parameter spreads of the report, pushes, pendulum offsets of −1.2° and +0.4° |

The table reports the **mean and the range** (smallest, largest) of each metric over the repeats. It is built by [analysis/benchmarkComparison.m](../analysis/benchmarkComparison.m) (FP-91) into `docs/report/tables/fp91-comparison.csv` and `.md`, with the overlay plots `docs/report/figures/fp91-*.png`. Its simulations: "sim design" (the report's gains, the plant without gear play) and "sim rig" (the rig's gains on the plant with 4° of play: the like-for-like model of the rig). A simulated step starts with the pendulum 2° off upright, as it never is still on the rig.

## Run record

- Every run is kept, also a bad one. A run where something outside the test happened (the arm touched, the cable caught, a trip from the operator) gets a note starting **"invalid:"** and the reason; it is left out of the table but not deleted.
- The note of each run says: the test, MAX VOLTAGE if not 11 V, and anything unusual.
- The file itself holds the git commit (and whether the tree had changes), the gains, the parameters, the applied arm target and MAX VOLTAGE per step (since FP-87), the step timing and the health counters.
- Commit the runs of a session with the ticket they belong to.

## One rig session per law, in this order

1. Checklist, `rigConsole`, CONNECT, choose the law, MAX VOLTAGE 11 V.
2. `hold`: catch the pendulum (hold it upright, ENABLE on, let go), wait, RECORD for at least 35 s.
3. `release` ×3: each its own recording.
4. `step` ×3: each its own recording (0 → 20° → 0).
5. `swingUp`: one recording of at least 10 attempts.
6. The full hybrid sequence of FP-77 (one recording).
