# Repository guide

Where everything is, which files matter, and what to open in the discussion. Written 2026-12-01.

Read section 1, practise section 2, and use section 4 when someone asks a question.

## 1. The project in one picture

```mermaid
flowchart LR
    P["params/<br/>all the numbers"] --> C
    P --> S
    D["derivation/<br/>the equations"] --> S["models/plant/<br/>simulated rig"]
    C["models/supervisor/FurutaController.slx<br/>THE CONTROLLER"]
    C --> H["FurutaSimHarness.slx<br/>simulation"]
    S --> H
    C --> R["models/hil/FurutaHardware.slx<br/>the real rig (ESP32)"]
    R <--> K["rigConsole<br/>dashboard and 3D twin"]
    K --> DATA["data/<br/>recorded runs"]
    H --> A["analysis/<br/>design, metrics, figures"]
    DATA --> A
    A --> REP["docs/report/<br/>figures and tables"]
```

**The main idea: one controller, used twice.** `FurutaController.slx` runs against a simulated plant in `FurutaSimHarness.slx`, and the same model runs on the ESP32 inside `FurutaHardware.slx`. The controller is not rewritten for the rig. Only its gains change.

Three more rules explain the layout:

- **Numbers live only in `params/`.** Models and scripts read them from there.
- **The logic is in small `.m` files.** The Simulink blocks call them, so each can be tested on its own.
- **Some files are generated.** Edit the script that writes them (section 6).

## 2. The ten files to know

Open the project first (`FurutaPendulum.prj`), then use these commands.

| # | File | What it shows | Open with |
|---|---|---|---|
| 1 | `models/supervisor/FurutaController.slx` | The whole controller: StateEstimate, Supervisor, BalanceLaws, SwingUp, SafetyGate | `open_system("FurutaController")` |
| 2 | `FurutaController/Supervisor/ModeLogic` | The Stateflow chart: the hybrid part | `open_system("FurutaController/Supervisor/ModeLogic")` |
| 3 | `models/FurutaSimHarness.slx` | Closed-loop simulation with sensor and driver effects | `open_system("FurutaSimHarness")` |
| 4 | `models/plant/FurutaPlantSimscape.slx` | The Simscape Multibody plant, with the CAD pendulum | `open_system("FurutaPlantSimscape")` |
| 5 | `models/hil/FurutaHardware.slx` | What runs on the ESP32: Sense, Decide, Act, Link | `open_system("FurutaHardware")` |
| 6 | `derivation/deriveFurutaEquations.m` | The equations of motion, step by step | `edit deriveFurutaEquations` |
| 7 | `analysis/lqrDesign.m` (also `pidDesign.m`, `polePlacementDesign.m`) | How the gains were designed, with results | `edit lqrDesign` |
| 8 | `models/controllers/swingUpLaw.m` | The energy swing-up, in about 40 lines | `edit swingUpLaw` |
| 9 | `params/furutaParams.m` and `params/rigGains.m` | Every physical number, and the gains the rig uses | `edit furutaParams` |
| 10 | `models/hil/rigConsole.m` | The dashboard, with the 3D twin | `rigConsole` |

`FurutaHardware` has many small Goto and From blocks. They only carry signals, so follow the four coloured areas.

## 3. What each folder is for

| Folder | Holds | Start with |
|---|---|---|
| `params/` | Physical parameters, gains, requirements, rig wiring | `furutaParams.m` |
| `derivation/` | Equations of motion and linearisation (symbolic) | `deriveFurutaEquations.m` |
| `models/plant/` | Two simulated plants, friction, motor, linear model, gear play | `furutaDynamics.m` |
| `models/controllers/` | PID, pole placement, LQR and swing-up, one model each | `lqrLaw.m` |
| `models/supervisor/` | The top controller, the Stateflow chart, the velocity estimate and the observer | `FurutaController.slx` |
| `models/hil/` | Everything for the rig: board model, C drivers, safety trip, serial link, console | `rigConsole.m` |
| `models/twin/` | The 3D twin and its model ghost | `FurutaTwin.m` |
| `analysis/` | Design scripts, parameter fits, metrics, comparison | `lqrDesign.m` |
| `tests/` | Unit tests, one file per subject | `tSupervisor.m` |
| `data/` | Recorded runs: `date_law_test_runN.mat` | `data/README.md` |
| `docs/` | Decisions, requirements, protocols, report material | `design-decisions.md` |
| `hardware/` | Wiring, pin map, CAD | `wiring.md` |
| `setup/` | Checks that your MATLAB has what it needs | `checkEnvironment.m` |
| `resources/`, `FurutaPendulum.prj` | MATLAB's project bookkeeping | do not edit |
| `slprj/`, `work/`, `.buildtool/` | Generated, not in git | ignore |
| `_local/` | Private notes, study guides and the course PDFs, not in git | `_local/study/` |
| `app/` | Only a README: the dashboard is `rigConsole.m` | ignore |

## 4. If they ask this, open that

### Modelling and stability

| Question | Open | Point at |
|---|---|---|
| How did you derive the equations? | `derivation/deriveFurutaEquations.m` | Euler-Lagrange, then the grouped form |
| Show me the nonlinear model | `models/plant/furutaDynamics.m` | `M(q)`, `h(q, dq)` and the torques |
| How do you know it is right? | `analysis/openLoopValidation.m` | Two independent plants agree; energy is conserved |
| How did you get the parameters? | `analysis/identifiedParameters.m`, `docs/report/tables/fp61-identified-parameters.csv` | Method, data file and spread for each |
| Linearisation, A and B | `derivation/linearizeFuruta.m` | Jacobian at upright |
| Is it stable? | `analysis/stabilityAnalysis.m` | Eigenvalue +11.17 rad/s at upright |
| Controllable, observable? | `analysis/controllabilityObservability.m` | Rank 4 and rank 4 |

### Controllers

| Question | Open | Point at |
|---|---|---|
| PID design | `analysis/pidDesign.m`, `PidController.slx` | Two loops: pendulum and arm |
| Pole placement | `analysis/polePlacementDesign.m`, `polePlacementLaw.m` | Chosen poles, `K` |
| LQR, why this Q and R? | `analysis/lqrDesign.m`, `lqrLaw.m` | Bryson's rule and the trial table |
| Do they meet the requirements? | `docs/requirements.md`, `analysis/checkRequirements.m` | The eight requirements |
| Where are the gains? | `params/lqrGains.m`, `pidGains.m`, `polePlacementGains.m` | Design gains |
| Why are the rig gains different? | `params/rigGains.m` | The comments give the reasons (gear play) |
| How do you get the velocities? | `models/supervisor/velocityStep.m` | Filtered difference, 30 Hz |
| The observer | `models/supervisor/observerStep.m`, `analysis/observerDesign.m` | Predict, correct, look one step ahead |

### Hybrid control and swing-up

| Question | Open | Point at |
|---|---|---|
| Show the Stateflow chart | `FurutaController/Supervisor/ModeLogic` | Idle, Enabled (Waiting, SwingUp, Stabilize, Recover), SafeStop |
| When does it switch? | `docs/supervisor.md` | The guards table and the transitions table |
| How is the chart tested? | `tests/tSupervisor.m` | A test for every transition |
| How does the swing-up work? | `models/controllers/swingUpLaw.m` | Pump energy until it reaches upright |
| What if the arm runs away? | `models/controllers/recoverLaw.m` | Brake, then back to the middle |

### Hardware, dashboard and twin

| Question | Open | Point at |
|---|---|---|
| What runs on the board? | `FurutaHardware.slx` | The Controller block is the same model as in simulation |
| Wiring and pins | `hardware/wiring.md`, `params/rigHardware.m` | Pin map |
| How do you read the sensors? | `models/hil/src/pcnt_encoder.c`, `mt6701_i2c.c` | Pulse counter, I2C |
| Safety | `models/hil/safetyTrip.m`, `rigLinkWatchdog.m`, `docs/rig-checklist.md` | Trips 1 to 4, and the heartbeat |
| How does the PC talk to it? | `models/hil/rigLinkFormat.m`, `RigLink.m` | A telemetry frame every 5 ms |
| The dashboard | `models/hil/rigConsole.m` | Plots, mode, STOP, RECORD |
| The twin | `models/twin/FurutaTwin.m` | `update(theta0, theta1)` moves the arm and the pendulum |

### Results

| Question | Open | Point at |
|---|---|---|
| Which controller is best? | `docs/report/tables/fp91-comparison.md` | Simulation and rig, per test |
| How is each metric computed? | `analysis/+metrics/`, `docs/test-protocol.md` | One small file per metric |
| Why did you choose X? | `docs/design-decisions.md` | Choices with reasons; section 15 lists likely questions |

## 5. Things to run live (no rig needed)

Each was run on 2026-12-01. Try them once before the discussion: the first run of a model takes longer, because MATLAB compiles it.

```matlab
% 1. Balance from a 5 degree push, and check the requirements
out = runScenario("disturbance", Law=ControlLaw.Lqr);
checkRequirements(out)

% 2. Swing up and catch
out = runScenario("swingUp");
plot(out.tPlant, rad2deg(out.x(:, 2)))

% 3. Stability, controllability, observability
sys = furutaLinearModel(furutaParams());
eig(sys.A), rank(ctrb(sys)), rank(obsv(sys))

% 4. The dashboard on a recorded run (press CONNECT)
rigConsole(Replay="2026-11-28_lqr_swingUp_run1.mat")

% 5. A recorded run from the rig, in numbers
run = loadHardwareRun("2026-11-28_lqr_swingUp_run1.mat");
swingUpAttempts(run)
```

For the rig itself, follow [rig-checklist.md](rig-checklist.md).

## 6. Do not edit these by hand

| File | Written by |
|---|---|
| `models/plant/furutaEquationTerms.m`, `furutaEnergy.m` | `derivation/deriveFurutaEquations.m` |
| `models/plant/furutaLinearTerms.m` | `derivation/linearizeFuruta.m` |
| `params/lqrGains.m`, `pidGains.m`, `polePlacementGains.m` | `analysis/lqrDesign.m`, `pidDesign.m`, `polePlacementDesign.m` |
| `params/observerGains.m` | `analysis/observerDesign.m` |
| The Stateflow chart | `models/supervisor/buildSupervisorChart.m` |
| `models/supervisor/FurutaInterface.sldd` | `models/supervisor/createControllerInterface.m` |
| `models/hil/FurutaHardware.slx` | `models/hil/buildFurutaHardware.m` |
| `docs/report/tables/fp91-comparison.*` | `analysis/benchmarkComparison.m` |

`rigBuild` loads the board with the rig gains and then puts the simulation back on the design gains.

## 7. File types and names

| Ending | What it is | How to open |
|---|---|---|
| `.m` | Function, class or test | `edit name` |
| `.m` starting with `%[text]` | Live script: text, equations and results | Opens in the Live Editor |
| `.slx` | Simulink model | `open_system("name")` |
| `.sldd` | The buses between models | Through the model |
| `.mat` in `data/` | A recorded run | `loadHardwareRun("name.mat")` (older tests: `load`) |
| `.c`, `.h` | Board drivers | Any editor |
| `.ps1` | Serial bridge and link probe | Any editor |

- **`FP-91`** and similar are Jira ticket numbers. They appear in commits, file headers and figure names (`fp91-hold.png`).
- **`t...` in `tests/`** is a test file: `tLqr.m` tests the LQR.
- **Signs, symbols and units** are in [conventions.md](conventions.md).

## 8. Known gaps

Say these before someone finds them.

- **Observer:** off unless built with `rigBuild(Observer=true)`. On the rig it has run with pole placement only, and there is no same-day run of the filter to compare with.
- **Trip 3 (missed sensor reads):** a retry was added on 2026-11-30, but no read failed in the run after it, so it is untested.
- **5° releases and measured pushes** are not recorded on the rig.
- **`fp91-comparison` is from 28 November,** before the observer.
- **Out-of-date lines in other files:** `models/controllers/README.md` calls the swing-up a placeholder (it is finished); `README.md` says Arduino (the board is an ESP32, programmed through the Arduino support package); `app/README.md` mentions an `.mlapp` that does not exist; `models/hil/README.md` describes the link and trip 3 as they were before the bridge and the missed-read changes.
- **`CONTRIBUTIONS.md`** has an empty team table.
