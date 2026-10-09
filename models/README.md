# models

Simulink and Stateflow models. One small file per subsystem, connected by model reference, so two people never edit the same `.slx`.

| Folder | Content |
|---|---|
| `plant/` | Analytic nonlinear plant and the Simscape Multibody plant |
| `controllers/` | PID, pole placement, LQR and swing-up laws |
| `supervisor/` | Stateflow chart and the top controller model `FurutaController.slx` |
| `hil/` | Hardware harness: controller reference plus Arduino IO blocks |
| `twin/` | Digital twin model or geometry |

Before you edit a model: take the Jira ticket, tell the team, and work on a branch.
