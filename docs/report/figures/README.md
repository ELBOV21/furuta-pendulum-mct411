# docs/report/figures

Screenshots and plots for the report, saved as the work is done. Name: `fpNN-what.png`, with the ticket that produced it.

| File | Shows | Ticket | Made with |
|---|---|---|---|
| `fp61-arm-step-fit.png` | Six arm voltage steps on the rig (pendulum tied to the arm), measured against the fitted model: alpha 5.29e-3 kg·m², b0 5.9e-3 N·m·s/rad, 0.82° rms | FP-61 | Step-test fit script, data of 2026-11-01, `exportgraphics` |
| `fp61-pendulum-mass-properties-model.png` | `analysis/PendulumMassProperties.slx` after a run: printed pendulum from the CAD plus the 8 g coin, Inertia Sensor readings m1 = 15 g, l1 = 61.2 mm, beta = 6.66e-5, J1 = 1.04e-5 | FP-61 | `print -sPendulumMassProperties` |
| `fp36-plant-top-level.png` | `FurutaPlantAnalytic.slx` top level: voltage u in, the Plant subsystem, state x out | FP-36 | `print -sFurutaPlantAnalytic` |
| `fp36-plant-subsystem.png` | Inside Plant: the MATLAB Function block calling `furutaDynamics` and the integrator that closes the loop | FP-36 | `print -sFurutaPlantAnalytic/Plant` |
| `fp36-fall-from-2deg.png` | Simulation released 2° from upright with u = 0: the pendulum passes 90° after 0.4 s and swings about hanging; the arm stays still, held by breakaway friction | FP-36 | `Simulink.SimulationInput` with `x0` set, `exportgraphics` |
| `fp37-simscape-top-level.png` | `FurutaPlantSimscape.slx` top level: the same outside view as the analytic plant, u in, x out | FP-37 | `print -sFurutaPlantSimscape` |
| `fp37-simscape-plant-subsystem.png` | Inside the Simscape Plant: the mechanism (World, ArmJoint, arm box, frame transforms, PendulumJoint, pendulum STEP), the motor (`motorTorque`) and the sensing to x. Matches the analytic plant within 0.001° and gives the same linear model | FP-37 | `print -sFurutaPlantSimscape/Plant` |
| `fp37-mechanics-explorer.png` | Mechanics Explorer during a free swing from 60° off hanging: the arm box and the pendulum from the CAD STEP file | FP-37 | `sim` with `x0` set by `setVariable`, image saved from Mechanics Explorer |
| `fp38-pendulum-only.png` | Test A: arm locked, pendulum released 20° off hanging. Both plants on top of each other and inside the theoretical decay e^(−σt); the period of each swing cycle on the exact damped-pendulum curve (within 0.003 %) | FP-38 | `analysis/openLoopValidation.m` |
| `fp38-free-response.png` | Test B: both joints free, released 20° off hanging, u = 0. The arm rocks against the pendulum; the plants agree within 0.0001° | FP-38 | `analysis/openLoopValidation.m` |
| `fp38-voltage-pulse.png` | Test C: 3 V for 0.2 s from hanging at rest. The arm turns 40° CCW and the pendulum swings; the plants agree within 0.0004° | FP-38 | `analysis/openLoopValidation.m` |
| `fp38-fall-from-upright.png` | Test D: released 2° from upright, u = 0, and the difference between the plants on a log scale; within 0.0008° over the compared 0.8 s | FP-38 | `analysis/openLoopValidation.m` |
| `fp38-energy.png` | Test E: no friction and no back-EMF, released 60° off hanging. Total energy constant within 0.007 % of the swing energy in both plants | FP-38 | `analysis/openLoopValidation.m` |
| `fp41-pole-map.png` | Poles of the linear models: upright 0, +11.2, −12.0, −20.5 (one unstable); hanging 0, −0.52 ± 11.6j, −20.3 | FP-41 | `eig(furutaLinearModel(P, ...))`, `exportgraphics` |
| `fp42-linear-vs-nonlinear.png` | Release 2° from upright, u = 0: linear model against the nonlinear plant (same friction assumptions); within 5 % until about 81°, 10 % at 113° | FP-42 | `analysis/stabilityAnalysis.m` |
| `fp43-arm-zero.png` | Poles and zeros from u to the arm angle (zero +11.15 next to the unstable pole +11.17: non-minimum phase, falling mode nearly invisible in theta0) and to the pendulum angle (zero at 0) | FP-43 | `analysis/controllabilityObservability.m` |
| `fp45-controller-top-level.png` | `FurutaController.slx`: sensors and commands in; StateEstimate, Supervisor, the balance laws and the swing-up, SafetyGate; u and status out | FP-45 | `print -sFurutaController` |
| `fp45-safety-gate.png` | Inside SafetyGate: voltage chosen by mode (0 V for Idle, SafeStop and any unknown mode), limited to ±uLimit, passed only while enabled, driving and inside the arm soft limit; the status bus | FP-45 | `print -sFurutaController/SafetyGate` |
| `fp45-sim-harness.png` | `FurutaSimHarness.slx`: FurutaController and FurutaPlantAnalytic in closed loop, the Sensors subsystem (θ1 wrapped into SensorBus), the operator commands and the logged status | FP-45 | `print -sFurutaSimHarness` |
| `fp46-sim-harness.png` | `FurutaSimHarness.slx` with the realistic effects: the Driver between the controller and the plant (supply limit, 0.12 V driver loss), the Sensors with encoder counts | FP-46 | `print -sFurutaSimHarness` |
| `fp46-sensors.png` | Inside Sensors: encoder counts (θ0 0.146°, θ1 0.022° steps), θ1 wrapped to (−π, π], packed into SensorBus with the sample interval `dt` = `P.Ts` (FP-107) | FP-46 | `print -sFurutaSimHarness/Sensors` |
| `fp61-free-swing.png` | Free swing with the 609ZZ bearing, motor off (run 7, released 29° from hanging): the measured swing and the analytic plant with the identified friction on top of each other; the decay of the swing amplitude, measured against the identified friction (dry 4.5e-5 N·m plus viscous 6.4e-5 N·m·s/rad) and the old estimate | FP-61 | `analysis/pendulumFreeSwing.m` |
| `fp47-pid-subsystem.png` | The PID law inside `PidController.slx`: PD loop on theta1, PID loop on the arm (integral clamped to ±iLimit and held at 0 while not balancing), friction compensation | FP-47 | `analysis/pidDesign.m` |
| `fp47-pid-poles.png` | Closed-loop poles of the PID (with the arm integral) in the z-plane at Ts = 5 ms | FP-47 | `analysis/pidDesign.m` |
| `fp47-pid-disturbance.png` | PID (trial 5) next to the LQR on the nonlinear harness, standard disturbance: theta1 settles in 0.40 s with 28 % overshoot, the arm returns within 1.4 s, u peaks at 5.98 V | FP-47 | `analysis/pidDesign.m` |
| `fp48-closed-loop-poles.png` | Closed-loop poles (s = ln z / Ts) of pole placement, the LQR and the PID with its arm integral, with the open-loop poles | FP-48 | `analysis/polePlacementDesign.m` |
| `fp48-pole-placement-disturbance.png` | Pole placement next to the LQR and the PID on the nonlinear harness, standard disturbance: theta1 settles in 0.24 s with 27 % overshoot, the arm returns within 1.1 s, u peaks at 5.8 V | FP-48 | `analysis/polePlacementDesign.m` |
| `fp49-lqr-disturbance.png` | LQR (trial 8) on the nonlinear harness with every rig effect, standard disturbance: theta1 settles in 0.29 s with 27 % overshoot, the arm returns in steps (stick-slip) within 2 s, u peaks at 5.8 V and chatters while balancing (friction compensation) | FP-49 | `analysis/lqrDesign.m` |
| `fp71-hardware-harness.png` | `FurutaHardware.slx`: the rig's sensors (encoder and MT6701 drivers, counts to radians) → FurutaController (the same model as in simulation) → the motor (volts to PWM and DIR); commands, logging and health displays | FP-71 | `print -sFurutaHardware` |
| `fp71-sign-check.png` | First hardware run with the motor output forced to zero: the pendulum held near upright and leaned by hand, and the LQR voltage the controller computed (not applied). The voltage follows the lean with the right sign (correlation +0.90) | FP-71 | `analysis/hardwareSignCheck.m` |
| `fp72-velocity-filter.png` | Choice of the velocity filter cutoff (30 Hz): loop margins, simulated voltage chatter against pendulum rms, the estimate error on a hardware swing over Ts and over the measured interval, and the step gaps of the board with full logging and with only the gaps logged | FP-72, FP-107 | `analysis/velocityFilter.m` |
| `fp58-wiring-diagram.png` | Wiring of the ESP32, MD10C, motor, MT6701, E-stop and XL4015 buck (PNG of `hardware/wiring-diagram.svg`) | FP-58 | SVG rendered at 1800 × 1360 |

Regenerate a figure after the numbers behind it change (for example a new value in `params/furutaParams.m`).
