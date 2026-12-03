# Furuta Pendulum

Rotary inverted pendulum: modelling, hybrid control and real-time dashboard.
Major task project for MCT411 Hybrid Control Systems, MCT413s Control Systems Design (2) and MCT414 Modern Control, Ain Shams University, Fall 2026.

A motor turns a horizontal arm. A free pendulum hangs at the arm's tip. The system swings the pendulum up with an energy controller, balances it upright with PID, pole placement or LQR, and switches between them with a Stateflow supervisor. The controller runs in real time on an ESP32 board, built from Simulink through the Arduino support package, and a MATLAB dashboard (the rig console) shows the signals and a 3D digital twin.

## Quick start

Requires MATLAB **R2026a** with Simulink, Stateflow, Control System Toolbox, Simscape, Simscape Multibody, Symbolic Math Toolbox and Simulink Control Design. Hardware work also needs the Simulink Support Package for Arduino Hardware. Git LFS must be installed.

Clone to a short path without spaces, then in MATLAB open `FurutaPendulum.prj` and run:

```matlab
checkEnvironment
buildtool
```

## Repository map

| Folder | Content |
|---|---|
| `setup/` | Environment check |
| `params/` | Physical parameters and controller gains, the single source of numbers |
| `derivation/` | Symbolic derivation of the equations of motion |
| `models/` | Simulink and Stateflow models: plant, controllers, supervisor, hardware harness, twin |
| `analysis/` | Stability, design and metrics scripts |
| `app/` | Dashboard app |
| `tests/` | Unit tests |
| `data/` | Experiment logs |
| `hardware/` | Bill of materials, wiring, CAD |
| `docs/` | Notation and conventions, report, contribution log |

Where everything is and what to open for the discussion: [docs/repo-guide.md](docs/repo-guide.md).

Notation, signs, units and naming: [docs/conventions.md](docs/conventions.md).

## Working rules

- Open the project before working. Do not use `addpath` by hand.
- One task, one branch, one reviewed pull request. Branch and commit names start with the Jira key.
- Only one person edits a given `.slx`, `.mlapp` or `.sldd` at a time.
- Run `buildtool` before opening a pull request.

## Team

Contribution log: [docs/CONTRIBUTIONS.md](docs/CONTRIBUTIONS.md).

## Academic integrity

Derivation, parameter identification, controller design and tuning in this repository are the team's own work. External material is listed in [docs/report/references.md](docs/report/references.md).
