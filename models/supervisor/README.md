# models/supervisor

The top controller model `FurutaController.slx` that both harnesses reference, its interface, and the supervisor that picks the mode.

| File | What it gives |
|---|---|
| `FurutaController.slx` | The controller as one discrete model at `P.Ts`. In: `sensors` (SensorBus), `commands` (CommandBus). Out: `u` (V) to the motor driver, `status` (StatusBus). Inside, left to right: StateEstimate, Supervisor, BalanceLaws and SwingUp (referenced law models), SafetyGate |
| `ControlMode.m` | The mode enumeration: `Idle` (0), `SwingUp` (1), `Stabilize` (2), `SafeStop` (3). The values are fixed: logs and the hardware store them |
| `createControllerInterface.m` | Builds `FurutaInterface.sldd`. Change a bus here, run it, and commit both files |
| `FurutaInterface.sldd` | Data dictionary with the three buses. Generated: do not edit by hand |

## The interface

| Bus | Direction | Elements |
|---|---|---|
| `SensorBus` | harness → controller | `theta0` (rad, not wrapped), `theta1` (rad, wrapped to (−π, π]) |
| `CommandBus` | operator → controller | `enable`, `swingUp`, `law` (ControlLaw), `theta0Ref` (rad) |
| `StatusBus` | controller → logs, dashboard | `mode` (ControlMode), `xHat` (4×1), `uRequest` (V), `saturated`, `gateOpen` |

The voltage `u` has its own port: it is the one signal the hardware acts on.

## Inside FurutaController

- **StateEstimate**: angles pass through; velocities from the difference of two samples, low-pass at `P.velocityCutoff`. The θ1 difference is wrapped, so the jump at ±π during the swing-up is not read as a huge speed. It sits in the controller, not the harness, so the same filter runs in simulation and on the ESP32.
- **Supervisor**: placeholder logic until the Stateflow chart (FP-66) replaces it. Idle while not enabled; SafeStop (latched until disabled) past the arm soft limit `P.theta0Limit`; Stabilize inside the capture region of `controlRequirements`; SwingUp if allowed; Idle otherwise.
- **BalanceLaws**: the PID, pole-placement and LQR models all run; `commands.law` picks one.
- **SafetyGate**: picks the voltage by mode (Idle, SafeStop and any unknown mode give 0 V), limits it to ±`P.uLimit`, and lets it through only while enabled, driving (SwingUp or Stabilize) and inside the arm soft limit. Packs the status bus.

Colours follow `docs/conventions.md`: controllers blue, supervisor orange; the safety gate is red.
