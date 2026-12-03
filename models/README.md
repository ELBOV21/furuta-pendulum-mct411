# models

Simulink and Stateflow models. One small file per subsystem, connected by model reference, so two people never edit the same `.slx`.

| Folder | Content |
|---|---|
| `FurutaSimHarness.slx` | Simulation harness: FurutaController drives a plant model in closed loop, through the Driver (supply limit, MD10C loss) and the Sensors (encoder counts, θ1 wrapped). Commands and the `effects` switches in its model workspace, start state `x0` in the plant's |
| `runScenario.m` | Runs the harness from code: `out = runScenario("disturbance", Law=ControlLaw.Lqr, Plant="analytic")` returns the controller signals at Ts and the plant state. Scenarios `hanging`, `disturbance` (the standard 5° push), `swingUp`; options to turn each effect off |
| `encoderAngles.m`, `driverVoltage.m` | The sensor counts and the driver, as functions the harness blocks call, so they can be unit-tested |
| `plant/` | Analytic nonlinear plant and the Simscape Multibody plant |
| `controllers/` | PID, pole placement, LQR and swing-up laws |
| `supervisor/` | Top controller model `FurutaController.slx`, its buses (`FurutaInterface.sldd`), the mode enumeration and the supervisor |
| `hil/` | Hardware harness `FurutaHardware.slx`: FurutaController on the ESP32 with the rig's sensor and motor drivers |
| `twin/` | The 3D digital twin (`FurutaTwin`) and its model ghost (`TwinGhost`), shown in the rig console |

Before you edit a model: take the Jira ticket, tell the team, and work on a branch.
