# analysis

Scripts for stability analysis, controller design and performance metrics. A script that produces a figure or number for the report says so in its first comment line.

## Parameter identification (FP-61)

| File | What it does |
|---|---|
| `identifiedParameters.m` | The parameter table: re-runs every fit below on `data/` and writes `docs/report/tables/fp61-identified-parameters.csv` |
| `fitMotorParams.m` | Motor resistance, back-EMF constant, brush drop, running friction and driver map from the steady-speed and stall tests |
| `fitArmStep.m` | Arm inertia and viscous friction from six voltage steps; writes `fp61-arm-step-fit.png` |
| `pendulumFreeSwing.m` | Live script: pendulum inertia and bearing friction from free swings (uses `fitFreeSwing.m`, `fitSwingFriction.m`) |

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
