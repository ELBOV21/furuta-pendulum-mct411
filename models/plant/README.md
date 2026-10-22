# models/plant

Analytic nonlinear plant (from the equations of motion) and the Simscape Multibody plant. Both read their numbers from `params/`.

| File | What it gives |
|---|---|
| `motorTorque.m` | Torque on the arm and winding current from the motor voltage and arm speed, with back-EMF, gear ratio and brush drop |
| `frictionTorques.m` | Friction on both joints: stick-slip on the arm (breakaway, running and viscous), viscous on the pendulum; `"viscous"` gives the linear model for design |

In the equations of motion the generalized torques are `[motorTorque(u, dtheta0, P); 0] + frictionTorques([dtheta0; dtheta1], tauDrive0, P)`, with `tauDrive0 = motorTorque(u, 0, P)`. Tests: `tests/tMotorModel.m`, against the bench measurements.
