# Conventions

The spec (section 7) requires the same notation in the report, the block diagrams and the Simulink model. Fix these in Sprint 0 (ticket FP-12) and do not change them afterwards: a sign flipped in Week 10 costs days.

Items marked **proposed** are a starting point for FP-12. The rest follow Figure 1 of the project description.

## Symbols

| Symbol | In code | Meaning | Unit |
|---|---|---|---|
| θ0 | `theta0` | Arm angle about the vertical motor axis | rad |
| θ1 | `theta1` | Pendulum angle, zero at upright | rad |
| θ0', θ1' | `dtheta0`, `dtheta1` | Angular velocities | rad/s |
| τ | `tau` | Motor torque on the arm | N·m |
| u | `u` | Actuator command: motor voltage | V |
| L0 | `L0` | Arm length, motor axis to pendulum pivot | m |
| l1 | `l1` | Pendulum pivot to pendulum centre of mass | m |
| m1 | `m1` | Pendulum mass | kg |
| J0 (I0 in Figure 1) | `J0` | Arm inertia about the motor axis, including the rotor reflected through the gearbox | kg·m² |
| J1 | `J1` | Pendulum inertia about its centre of mass | kg·m² |
| b0, b1 | `b0`, `b1` | Viscous friction of arm joint and pendulum joint | N·m·s/rad |
| g | `g` | 9.81 | m/s² |

Motor: `Rm` (Ω), `Kt` (N·m/A), `Ke` (V·s/rad), `Ng` (gear ratio).

## Signs and zero (proposed)

- θ0 is positive counter-clockwise seen from above (right-hand rule about z up).
- θ1 = 0 is upright. θ1 = ±π is hanging.
- θ1 is positive when the pendulum tip leans toward the direction the arm tip moves for positive θ0'.
- Positive `u` produces positive τ, which produces positive θ0''.
- θ1 is wrapped to (−π, π] before it reaches any controller. θ0 is not wrapped.

Test for the hardware: with the arm held, push the pendulum tip the way the arm would move for positive θ0. The θ1 reading must go positive. Apply a small positive `u`: θ0 must increase.

The push test depends on reading a direction by eye, and on 2026-11-20 it passed with the pendulum sign reversed (FP-74). The decisive test for θ1 is the mechanics: with the pendulum hanging, turn the arm back and forth by hand during a run, save it, and run `analysis/armPendulumCoupling.m`. The pendulum must accelerate with the sign the model gives (`signsAgree` true); if not, flip `encoderSignPendulum`. Check θ0 first (turn the arm counter-clockwise seen from above: θ0 rises), because a mirrored θ0 flips the ratio too.

## State vector

```
x = [theta0; theta1; dtheta0; dtheta1]
```

Same order everywhere: in `A`, `B`, in `K`, in buses and in logs. A gain matrix `K` is only meaningful with this order.

## Units

SI in every model, script and log. Radians, not degrees, in all signals. Degrees are allowed only on a dashboard display or a plot axis, with the unit in the label. Encoder counts are converted to radians in one place only: the IO subsystem of the hardware harness.

## Parameters

- All numbers come from `params/furutaParams.m`. No literal physical value inside a model or script.
- Each parameter has a comment with its unit and source: `% kg, weighed 2026-10-20` or `% datasheet` or `% identified, see data/...`.
- Controller gains live in `.m` files too, one per controller, with the design script that produced them named in a comment.

## Names

| Thing | Rule | Example |
|---|---|---|
| Functions and variables | lowerCamelCase | `computeEnergy`, `settlingTime` |
| Models | UpperCamelCase, noun | `FurutaPlantAnalytic.slx`, `LqrController.slx` |
| Test files | start with `t` | `tResponseMetrics.m` |
| Signals in models | the code names above | `theta1`, `u`, `mode` |
| Stateflow states | UpperCamelCase | `SwingUp`, `Stabilize`, `SafeStop` |
| Data files | date, controller, test, run | `2026-11-30_lqr_tap_run2.mat` |
| Branches | ticket key first | `FP-48-simscape-plant` |

## Models

- Name every signal that crosses a subsystem boundary.
- Top level of every model reads left to right: inputs, a few named subsystems, outputs. No loose blocks at the top level.
- One annotation at the top of each model: what it is, the owner role, the ticket.
- Controllers are discrete with the sample time `Ts` from the parameter file. The plant is continuous.
- Colour: plant subsystems green, controllers blue, supervisor orange, IO grey (proposed).

## Files added to the project

When you create a file in MATLAB with the project open, MATLAB offers to add it to the project. Say yes. If you created it outside MATLAB, right-click it in the Project panel > Add to Project.

## Citing

Any tutorial, video, paper or code snippet you used goes into `docs/report/references.md` on the day you use it, with the link and what you took from it (spec sections 7 and 10).
