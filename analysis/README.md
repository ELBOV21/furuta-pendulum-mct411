# analysis

Scripts for stability analysis, controller design and performance metrics. A script that produces a figure or number for the report says so in its first comment line.

## Parameter identification (FP-61)

| File | What it does |
|---|---|
| `identifiedParameters.m` | The parameter table: re-runs every fit below on `data/` and writes `docs/report/tables/fp61-identified-parameters.csv` |
| `fitMotorParams.m` | Motor resistance, back-EMF constant, brush drop, running friction and driver map from the steady-speed and stall tests |
| `fitArmStep.m` | Arm inertia and viscous friction from six voltage steps; writes `fp61-arm-step-fit.png` |
| `pendulumFreeSwing.m` | Live script: pendulum inertia and bearing friction from free swings (uses `fitFreeSwing.m`, `fitSwingFriction.m`) |

## Hardware (FP-71)

| File | What it does |
|---|---|
| `hardwareSignCheck.m` | Sign check of the first hardware run with the motor off: the LQR voltage against the pendulum lean; writes `fp71-sign-check.png` |
