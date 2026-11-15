# models

Simulink and Stateflow models. One small file per subsystem, connected by model reference, so two people never edit the same `.slx`.

| Folder | Content |
|---|---|
| `FurutaSimHarness.slx` | Simulation harness: FurutaController drives a plant model in closed loop. Commands in its model workspace, start state `x0` in the plant's. Realistic sampling and sensor effects come with FP-46 |
| `plant/` | Analytic nonlinear plant and the Simscape Multibody plant |
| `controllers/` | PID, pole placement, LQR and swing-up laws |
| `supervisor/` | Top controller model `FurutaController.slx`, its buses (`FurutaInterface.sldd`), the mode enumeration and the supervisor |
| `hil/` | Hardware harness: controller reference plus Arduino IO blocks |
| `twin/` | Digital twin model or geometry |

Before you edit a model: take the Jira ticket, tell the team, and work on a branch.
