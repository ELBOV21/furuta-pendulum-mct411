# analysis

Scripts for stability analysis, controller design and performance metrics. A script that produces a figure or number for the report says so in its first comment line.

## Parameter identification (FP-61)

| File | What it does |
|---|---|
| `identifiedParameters.m` | The parameter table: re-runs every fit below on `data/` and writes `docs/report/tables/fp61-identified-parameters.csv` |
| `fitMotorParams.m` | Motor resistance, back-EMF constant, brush drop, running friction and driver map from the steady-speed and stall tests |
| `fitArmStep.m` | Arm inertia and viscous friction from six voltage steps; writes `fp61-arm-step-fit.png` |
| `pendulumFreeSwing.m` | Live script: pendulum inertia and bearing friction from free swings (uses `fitFreeSwing.m`, `fitSwingFriction.m`) |

## Controller design (FP-47, FP-48, FP-49)

| File | What it does |
|---|---|
| `lqrDesign.m` | Live script: the LQR from Bryson's rule, its tuning log on the nonlinear harness, margins, robustness and capture region; writes `params/lqrGains.m` and `fp49-lqr-disturbance.png` |
| `pidDesign.m` | Live script: the two-loop PID by linear analysis (why one loop and Ziegler–Nichols fail, successive loop closure, margin-based fine tuning), its tuning log on the nonlinear harness, poles, margins and robustness; writes `params/pidGains.m` and `fp47-*.png` |
| `polePlacementDesign.m` | Live script: the pole locations from the requirements, the gain from `place`, the search over the poles on the margins and the nonlinear harness, repeatability, robustness, and the poles and responses of all three laws; writes `params/polePlacementGains.m` and `fp48-*.png` |
| `checkRequirements.m` | Measures a disturbance run against the eight control requirements |

## Hardware (FP-71, FP-74)

| File | What it does |
|---|---|
| `armPendulumCoupling.m` | The decisive pendulum sign check: how the hanging pendulum accelerates when the arm is turned, against the model's sign (FP-74) |
| `hardwareSignCheck.m` | Sign check of the first hardware run with the motor off: the LQR voltage against the pendulum lean; writes `fp71-sign-check.png` |

## Velocity estimate (FP-72, FP-107)

| File | What it does |
|---|---|
| `velocityFilter.m` | Live script: the velocity filter cutoff from the linear margins, the nonlinear simulation and the hardware runs, the uneven step timing and the estimate over the measured interval; writes `fp72-velocity-filter.png` |
| `velocityEstimate.m` | Offline copy of the controller's velocity estimate, to replay any cutoff on a logged run; optionally divides by the measured step gaps |
| `velocityFilterMargins.m` | Margins of the LQR loop with the velocity filter inside it, for each cutoff |
| `velocityCutoffSweep.m` | The standard disturbance on the realistic harness for each cutoff: requirements, voltage chatter |
| `swingVelocityError.m` | Error of the estimate on a hardware swing against a zero-phase derivative on the real sample times |

## Swing-up (FP-68)

| File | What it does |
|---|---|
| `swingUpAttempts.m` | Counts the swing-up attempts of a rig or simulation run and judges them against FP-68: at least 8 in 10 caught within 10 s without the arm limit |

## Benchmarking (FP-87)

| File | What it does |
|---|---|
| `+metrics/` | One function per metric: `maxDeviation`, `peakTime`, `overshoot`, `settlingTime`, `steadyStateError`, `iae`, `ise`, `itae`, `peakControl`, `rmsControl`, `saturation` (called as `metrics.iae(t, e)`). Tested on signals with known answers (`tests/tMetrics.m`) |
| `benchmarkMetrics.m` | All the metrics of one run for the tests of [docs/test-protocol.md](../docs/test-protocol.md) (`release`, `step`, `hold`), the same for simulation and rig runs |
| `benchmarkComparison.m` | The comparison table (mean and range per law, test and source: rig, simulation with the rig gains and gear play, design) and the overlay plots, from `data/` and cached simulations (FP-91). Writes `docs/report/tables/fp91-comparison.*` and `docs/report/figures/fp91-*.png` |
