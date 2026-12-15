# Furuta Pendulum: Modelling, Hybrid Control and Real-Time Dashboard

MCT411 Hybrid Control Systems, MCT413s Control Systems Design (2), MCT414 Modern Control
Faculty of Engineering, Ain Shams University, Fall 2026

**Team:** *[team name, members and IDs, and the team leader]*
**Repository:** *[link]*  **Demo video:** *[link]*

> **DRAFT, 2026-12-15.** Parts marked *[...]* are still to be filled in: the team, the links, the contribution log and the reference check.

---

## Contents

1. Introduction
2. The system and the rig
3. Modelling
4. Parameter identification
5. Open-loop validation and stability analysis
6. Controller design
7. Hybrid control: swing-up and the Stateflow supervisor
8. Hardware-in-the-loop, dashboard and digital twin
9. Results and comparison of the controllers
10. Simulation against experiment
11. Conclusions
12. Contribution of each team member
13. References

Appendix A. Where everything is in the repository

---

## 1. Introduction

A Furuta pendulum is a horizontal arm, turned by a motor, with a free pendulum hanging from its tip. One motor controls two angles, so the system is underactuated. Upright is an unstable equilibrium: a small lean grows by a factor of e every 90 ms.

This project:
- models the pendulum and identifies every parameter on our own rig;
- designs three balance controllers (PID, pole placement and LQR) and an energy-based swing-up;
- combines them in a hybrid controller, with a Stateflow supervisor;
- runs that controller in real time on the hardware, with a dashboard and a 3D digital twin.

One idea runs through the whole project: **a single controller model, `FurutaController.slx`, runs both in simulation and on the board.** The simulation tests exactly what the rig runs; only the gains differ, and section 6.6 explains why.

## 2. The system and the rig

| Part | Choice |
|---|---|
| Motor | DC gear motor, 56:1 gearbox, with a Hall encoder on the motor shaft (2464 counts per arm turn, 0.146° per count) |
| Driver | Cytron MD10C, PWM at 20 kHz, 12.1 V supply |
| Pendulum sensor | MT6701 14-bit magnetic angle sensor over I²C (16384 counts per turn, 0.022° per count) |
| Board | ESP32, programmed from Simulink through the Arduino support package |
| Pendulum | 3D-printed rod with an 8 g coin at the tip, 15 g in total, on a 609ZZ bearing |
| Link to the PC | USB serial at 921600 baud: telemetry every 5 ms, commands at 10 Hz |

![The rig balancing with LQR, the console behind it (15 December)](figures/final-rig-photo.jpg)

The wiring and pin map are in `hardware/wiring.md` (Figure: `fp58-wiring-diagram.png`).

**Conventions.**
- **State:** x = [θ0, θ1, θ̇0, θ̇1].
- **θ0** is the arm angle, positive counter-clockwise seen from above.
- **θ1** is the pendulum angle: 0 upright, ±π hanging, positive when the tip leans the way the arm tip moves for positive θ0.
- **Input:** the motor voltage u.

Symbols follow Figure 1 of the project description (`docs/conventions.md`).

## 3. Modelling

### 3.1 Equations of motion

We used the Euler–Lagrange method, with the two angles as generalised coordinates, as in the reference derivation of [2]. It needs only the kinetic and potential energies, and the internal forces between the arm and the pendulum never appear. The derivation is a live script, `derivation/deriveFurutaEquations.m` (Symbolic Math Toolbox). It writes the generated files that the models call.

The result has the form

> M(q) q̈ + h(q, q̇) = Q

The parameters appear only in these groups:

| Group | Formula | Meaning |
|---|---|---|
| α | J0 + m1 L0² | arm inertia seen by the motor |
| β | J1 + m1 l1² | pendulum inertia about its joint |
| γ | m1 L0 l1 | coupling: how the arm's acceleration reaches the pendulum |
| δ | m1 g l1 | gravity torque |

### 3.2 Assumptions

| Assumption | Why it is safe |
|---|---|
| Rigid links | the aluminium arm and printed pendulum barely bend at these loads |
| The arm turns in a horizontal plane | gravity does no work on the arm, so it appears only in the pendulum equation |
| Thin pendulum | its inertia about its own long axis is negligible |
| Motor inductance neglected | the electrical time constant L/R is well under 1 ms, against the 5 ms sample time |
| Ideal gear in the design model | the gear play was found on the rig later; it is an option of the analytic plant (sections 6.6 and 10) |

### 3.3 Motor and friction

The input is a voltage, because that is what the driver delivers. The motor model turns it into the torque on the arm:

> τ = Ng Kt (u − Ke Ng θ̇0 − Vb sign(i)) / Rm

The brush drop Vb is in this equation; the winding inductance is left out (section 3.2). Linearised, this is τ = kU u − kB θ̇0, with kU = 0.105 N·m/V and kB = 0.100 N·m·s/rad. The back-EMF term acts like viscous damping, 17 times larger than the arm's mechanical friction.

**Friction:**
- **Arm:** stick-slip, after Karnopp [7]. It holds up to a breakaway torque Ts0, and once moving it has a running torque Tc0 plus viscous b0.
- **Pendulum bearing:** viscous b1 plus a small dry friction Tc1.

### 3.4 Two simulation models

| Model | How it is built | File |
|---|---|---|
| Analytic plant | MATLAB Function block calling our equations (`furutaDynamics`) | `models/plant/FurutaPlantAnalytic.slx` |
| Simscape Multibody plant | bodies and joints from the CAD (`hardware/cad/`); does **not** use our equations | `models/plant/FurutaPlantSimscape.slx` |

Because the Simscape plant is independent, agreement between the two checks the derivation (section 5.1).

![Simscape mechanism](figures/fp37-mechanics-explorer.png)

### 3.5 Linear model

Linearising at upright (`derivation/linearizeFuruta.m`) gives, with the identified parameters:

```
A = [ 0   0        1        0      ]     B = [  0      ]
    [ 0   0        0        1      ]         [  0      ]
    [ 0  -1.823  -20.358    0.013  ]         [  20.196 ]
    [ 0  136.881  21.564   -0.976  ]         [ -21.393 ]
```

The outputs are the two measured angles. The positive 136.881 is gravity pulling the pendulum away from upright.

## 4. Parameter identification

Every parameter was measured on our rig. The scripts are in `analysis/`, the data in `data/`, and the summary table in `docs/report/tables/fp61-identified-parameters.csv`.

| Parameter | Value | Spread | Method |
|---|---|---|---|
| Gear ratio Ng | 56 | exact | encoder counts over one output turn |
| Winding resistance Rm | 9.04 Ω | ±2.1 % | stall test and steady speeds, least squares (`fitMotorParams`) |
| Ke = Kt | 0.0170 V·s/rad | ±5.8 % | same fit |
| Brush drop Vb | 0.13 V | | same fit |
| Driver offset | −0.12 V | | motor voltage against duty, 0.2 to 1.0 |
| Arm running friction Tc0 | 0.039 N·m | ±5.6 % | same fit |
| Arm breakaway Ts0 | 0.19 N·m (about 1.9 V) | | voltage raised until the arm moved |
| Arm inertia J0 | 5.20e-3 kg·m² | ±4.3 % | simulation fitted to six voltage steps of the arm (`fitArmStep`); 98 % of it is the rotor through the gearbox |
| Arm viscous b0 | 5.9e-3 N·m·s/rad | ±15 % | same fit |
| Pendulum inertia β | 6.65e-5 kg·m² | ±1.6 % | period of each cycle of three free swings (`fitFreeSwing`) |
| J1 | 1.07e-5 kg·m² | ±10 % | β − m1 l1²; the CAD gives 1.04e-5 |
| Bearing viscous b1 | 6.4e-5 N·m·s/rad | ±3.1 % | simulated decay fitted to the swings |
| Bearing dry Tc1 | 4.5e-5 N·m | ±7.9 % | same fit |
| m1, L0, l1 | 15 g, 77 mm, 61 mm | | scale, ruler, CAD |

The spreads are the variation between repeated tests. Section 6.5 moves the parameters by these spreads to test robustness.

![Arm step fit](figures/fp61-arm-step-fit.png)

![Free swing](figures/fp61-free-swing.png)

## 5. Open-loop validation and stability analysis

### 5.1 Open-loop validation

| Test | What | Result |
|---|---|---|
| A | arm locked, pendulum released 20° off hanging | period and decay within 0.003 % and 0.1 % of the damped-pendulum formula |
| B | both joints free, released off hanging: analytic against Simscape | within 0.00006° |
| C | 3 V pulse on the motor: analytic against Simscape | within 0.0003° |
| D | released 2° from upright | falls past 90° in about 0.4 s; the models agree within 0.0008° |
| E | no friction: total energy | 0.006 % drift, which is integration error |
| F | linear models of the two plants | equal to 2e-7 |

(`analysis/openLoopValidation.m`, table `fp38-open-loop-validation.csv`.)

![Fall from upright](figures/fp38-fall-from-upright.png)

### 5.2 Equilibria and stability

| | Eigenvalues (1/s) | Meaning |
|---|---|---|
| Upright | 0, **+11.17**, −11.98, −20.53 | unstable: a lean grows by e every 90 ms and doubles every 62 ms. The 0 is the arm angle, which has no spring to any position |
| Hanging | 0, −0.52 ± 11.62j, −20.29 | stable: a 1.85 Hz swing that decays slowly |

The linear model follows the nonlinear fall within 5 % up to about 80°, so it is valid well beyond the few degrees the controllers need (`fp42-linear-vs-nonlinear.png`).

![Pole map](figures/fp41-pole-map.png)

### 5.3 Controllability and observability

| Check | Result | Meaning |
|---|---|---|
| Controllability rank | 4 of 4 | the one voltage can steer all four states, so the poles can be placed anywhere |
| Observability rank, both angles | 4 of 4 | the two angle sensors give the full state, including the velocities |
| Observability rank, θ1 only | 3 | the pendulum alone cannot tell where the arm is: the arm encoder is essential |
| Zeros of u → θ0 | **+11.15** and −12.11 | right-half-plane zero: the arm is **non-minimum phase**. To bring the arm home it must first move the wrong way, so arm positioning must be slow |
| Zero of u → θ1 | 0 | a constant voltage spins the arm at constant speed without the pendulum noticing, so a loop on θ1 alone cannot stop the arm drifting |

(`analysis/controllabilityObservability.m`.)

![Arm zero](figures/fp43-arm-zero.png)

## 6. Controller design

### 6.0 The design procedure (Figure 2 of the project description)

Each controller was designed by the standard procedure of Figure 2 of the project description [1]. The table shows where each step is done in this report and in the repository.

| Step of Figure 2 | What it means here | PID | Pole placement | LQR |
|---|---|---|---|---|
| 1. Physical system | the rig, its sensors, motor and limits | §2 | §2 | §2 |
| 2. Setting control requirements | the eight requirements, the same for all three laws | §6.1 | §6.1 | §6.1 |
| 3. Control system modelling | the identified nonlinear model, linearised at upright and discretised at 5 ms | §3–5 | §3–5 | §3–5 |
| 4. Apply control theory | design the law and choose its gains | two loops, pole and margin search (§6.3, `pidDesign.m`) | poles bounded by the requirements, 270 sets screened (§6.4, `polePlacementDesign.m`) | Bryson's rule, eight trials (§6.5, `lqrDesign.m`) |
| 5. Verify control results | simulate against the requirements, on the nonlinear plant with the rig's effects, and test robustness | §6.6 | §6.6 | §6.6 |
| 6. Test the control loop | run the same controller on the hardware | §8–9 | §8–9 | §8–9 |

Where step 6 showed a gap (the gear play), the loop went back to step 3: the play was added to the model (§10) and the rig's gains were re-tuned on it (§6.6).

### 6.1 Requirements

The project description names the metrics but gives no values, so we derived them from the analysis and the rig's limits (`docs/requirements.md`). The **standard disturbance** is a release from θ1 = 5°, at rest, with the arm at 0.

| Requirement | Value | Why |
|---|---|---|
| Sample time | 5 ms | 18 samples per 90 ms of the fall; the ESP32 holds it |
| Largest \|θ1\| | ≤ 8° | the 5° start plus margin for the arm's wrong-way first move |
| Settling into ±1° | ≤ 1.5 s | poles a few times faster than the fall |
| Overshoot past 0 | ≤ 30 % | a calm catch |
| Largest \|θ0\| | ≤ 60° | far from the 150° soft limit and the cable |
| Arm back into ±5° | ≤ 4 s | slow on purpose, because of the +11.15 zero |
| Largest \|u\| | ≤ 6 V | half the supply: headroom for model error |
| θ1 rms while balancing | ≤ 0.5° | above the sensor resolution |
| \|θ0\| while balancing | ≤ 5° | stays near the middle |

### 6.2 What all three laws share

- **One controller model.** `FurutaController.slx` contains:
  - the velocity estimate;
  - the supervisor;
  - the three laws and the swing-up;
  - a safety gate that limits the voltage to 10 V.

  The operator chooses the law.
- **Discrete design** at Ts = 5 ms (`place` and `lqrd` on the discrete model), so the sampling delay is in the design from the start.
- **Velocities** from the filtered difference of the angles. A first-order low-pass at 30 Hz, dividing by the measured time between samples (`velocityStep.m`). The system is observable, so this works. Section 6.7 adds an optional observer.
- **Friction compensation** in the design: uc·tanh(v/0.2 V) with uc = 1.8 V, in the direction the feedback already pushes. The arm needs about 1.9 V to break free.
- **Verification** on `FurutaSimHarness.slx`, which runs `FurutaController` against the nonlinear plant with the rig's effects. The effects:
  - 5 ms sampling;
  - encoder counts;
  - stick-slip friction;
  - the driver's supply limit and loss.

  This is harder to pass than the linear model.

![Controller](figures/fp45-controller-top-level.png)

### 6.3 PID

The PID has two loops:

> u = Kp1 θ1 + Kd1 θ̇1 + Kp0 e0 + Ki0 ∫e0 dt + Kd0 θ̇0, with e0 = θ0 − θ0,ref

- **Two loops are needed.** θ1/u has a zero at 0, so with a loop on the pendulum alone one closed-loop pole stays unstable whatever the gains: the arm drifts away while the pendulum looks fine.
- **Ziegler–Nichols does not apply.** It raises a gain until the loop oscillates, assuming small gains are stable, but our plant falls with any small gain.
- **Kp0 is positive.** It looks like positive feedback, but it isn't: the arm is non-minimum phase, so to bring it home the controller first tips the pendulum toward home.
- **Anti-windup:** the integral is clamped to ±3 V and held at 0 while \|θ1\| > 30°.

**Method:**
1. Pendulum poles at 40 rad/s, ζ = 0.9, from Kp1 and Kd1.
2. A search of the arm gains on the full discrete loop, for damping and phase margin.
3. Refinement of all five gains for delay margin.
4. Tuning on the nonlinear harness.

(`analysis/pidDesign.m`.)

| Kp1 | Kd1 | Kp0 | Ki0 | Kd0 | uc |
|---|---|---|---|---|---|
| 47.84 V/rad | 4.592 V·s/rad | 1.223 V/rad | 0.112 V/(rad·s) | 1.910 V·s/rad | 1.8 V |

**Closed-loop poles:** −81.7, −8.14, −1.72 ± 1.61j, −0.10 rad/s. **Margins:** phase 86.7°, delay 27.8 ms; the gain can drop to 0.59× before instability.

![PID poles](figures/fp47-pid-poles.png)

### 6.4 Pole placement

u = −K(x − x_ref), with K = place(Ad, Bd, poles).

Each requirement bounds the poles:

| Requirement | Bound on the poles |
|---|---|
| catch the fall | the pendulum pair well faster than 11.2 rad/s |
| settle in 1.5 s | real parts below −2.7 rad/s |
| arm back in 4 s | arm poles faster than about 1 rad/s |
| overshoot ≤ 30 % | slow arm poles, because of the right-half-plane zero |
| ≤ 6 V at release | \|K2\|·5° + uc ≤ 6 V caps how fast the pendulum pair can be |

**How the poles were chosen:**
- We screened 270 pole sets on margins and release voltage, then simulated the survivors on the harness.
- With the pendulum pair at 20 rad/s, every set overshot. At 25 rad/s, eight sets passed everything.
- We chose the one with the most overshoot margin.

| Poles | K | Margins |
|---|---|---|
| −23.75 ± 7.81j (25 rad/s, ζ = 0.95), −2, −2.6 | [−1.105, −45.823, −2.080, −3.330] | phase 67.3°, delay 43.5 ms |

(`analysis/polePlacementDesign.m`.)

### 6.5 LQR

J = ∫ (xᵀQx + Ru²) dt, with K = lqrd(A, B, Q, R, Ts).

**Bryson's rule** [6]: each weight is 1/(largest acceptable value)². That turns rad, rad/s and V into equal costs at the limit, so each weight has a physical meaning.

| Quantity | Limit | Why |
|---|---|---|
| θ0 | 180° | a soft arm: with 60° the arm came back too fast and tipped the pendulum (33–35 % overshoot) |
| θ1 | 12° | keep the pendulum tight |
| θ̇0 | 3 rad/s | damp the arm |
| θ̇1 | 1.5 rad/s | damp the swing; limits the overshoot |
| u | 2.4 V | expensive voltage keeps the release under 6 V |

| K | Closed-loop poles | Margins |
|---|---|---|
| [−0.692, −45.782, −2.343, −3.953] | −44.72, −8.44 ± 2.69j, −0.59 | phase 76.4°, delay 42.6 ms |

The design log of eight trials is in `analysis/lqrDesign.m`.

**Robustness (all three laws):** they still balance in each of these cases:
- J0 moved by ±9 %;
- arm friction moved by ±15 %;
- twice the bearing friction;
- the Simscape plant;
- releases from the corners of the capture region.

### 6.6 Design results in simulation

Release from 5° on the nonlinear harness:

| Requirement | Limit | PID | Pole placement | LQR |
|---|---|---|---|---|
| largest \|θ1\| | 8° | 5.00 | 5.00 | 5.00 |
| settling into ±1° | 1.5 s | 0.40 | 0.24 | 0.26 |
| overshoot | 30 % | 27.9 | 26.8 | 28.8 |
| largest \|θ0\| | 60° | 17.2 | 11.7 | 12.3 |
| arm return | 4 s | 1.37 | 1.08 | 1.67 |
| largest \|u\| | 6 V | 5.98 | 5.81 | 5.80 |
| θ1 rms | 0.5° | 0.12 | 0.17 | 0.15 |
| \|θ0\| settled | 5° | 3.57 | 2.10 | 2.26 |

- **All three pass every requirement.**
- **Each law has two kinds of pole.** A fast pendulum mode catches the fall, and a slow arm mode respects the right-half-plane zero.
- **All overshoots are near 30 %.** Overshoot and release voltage trade against each other through K2, and all three designs end at the same corner of that trade-off.

![LQR release](figures/fp49-lqr-disturbance.png)

**Gains on the rig.** The rig has gearbox play between the motor and the arm (section 10), which these designs did not include. The rig therefore runs gentler pendulum loops and no friction compensation, because the compensation rattled the gears. The values are in `params/rigGains.m`, and `rigBuild` loads them for the board.

| Law | Rig gains |
|---|---|
| PID | Kp1 37.90, Kd1 3.122, Kp0 1.681, Ki0 1.0, Kd0 2.248, uc 0 |
| Pole placement | K = [−1.681, −37.899, −2.248, −3.122] (poles −11.2, −12, −18, −2), uc 0 |
| LQR | K = [−1.295, −39.176, −2.265, −3.228] (Bryson limits 25°, 20°, 4 and 4 rad/s, 0.6 V), uc 0 |

The PID on the rig uses the pole-placement gains in PID form, plus an arm integral.

**Arm integral for LQR and pole placement.** The pendulum's zero is taken at power-up, and it changed by up to 1.6° between power-ups. A pure state-feedback law then parks the arm wherever the offset pushes it. A slow arm integral, 0.3 V/(rad·s) clamped to ±3 V, finds the offset by itself (`ArmTrim`).

### 6.7 State observer (optional)

**Why:** the rig's pendulum chatters at about 11 Hz, which section 10 traces to the gear play. To reduce it, we designed a steady-state Kalman filter [4] on the discrete upright model. It looks one step (5 ms) ahead, and trusts the motor-side arm encoder only to within the play (`analysis/observerDesign.m`, `models/supervisor/observerStep.m`). The idea of an observer that predicts past the sensor lag came from another team's report [8], which traced a similar 9–11 Hz oscillation to motor-side encoder play. The design, gains and tests here are our own.

**Where it is used:**
- **Only the balance laws** use the observer's estimate. The supervisor, the safety gate, the trips and the logs keep the measured one.
- **Only near upright:** it starts inside 30° and stops past 40°.
- **Only when built in:** it is off unless the board is built with `rigBuild(Observer=true)`.

**In simulation** with 4° of play, it holds with **1.9–2.0 V rms instead of 6.6–6.9 V**, and never reaches the voltage limit. The chatter stays, but becomes slower (about 6 Hz) and smaller.

**On the rig** (30 Nov, pole placement): it held for **48 s, 30 s and 27 s** between hard taps, and for **129 s** in a second run, at about **1.0 V rms** and a pendulum spread of **0.4–0.6°**. The filter on 28 November gave 7.3 V and 2.9°.

That comparison spans two days and different tapping. A same-day comparison was not made (section 9.5), so the observer's gain on the rig is indicative only.

![Observer in simulation](figures/fp108-observer.png)

## 7. Hybrid control: swing-up and the Stateflow supervisor

### 7.1 Energy-based swing-up

The swing-up follows the energy control of Åström and Furuta [3]. The pendulum's energy, zero when upright at rest, normalised:

> E = β/2 θ̇1² + δ(cos θ1 − 1),  e = E / (2δ)

So e = −1 hanging still, and e = 0 just reaching upright. From the pendulum equation:

> dE/dt = −γ cos θ1 θ̇1 θ̈0

So the arm adds energy when it accelerates against cos θ1·θ̇1. The law asks for the arm acceleration

> a = −a_pump · sat(k_E (e0 − e)) · tanh(cos θ1 θ̇1 / w) − ωc² (θ0 − θ0,ref) − 2 ζc ωc θ̇0

**How it behaves:**
- It pushes fully until the energy nears its target, then fades the push, and brakes past the target.
- A weak spring and damper keep the arm near the middle.
- Hanging still, there is no swing to pump, so a small kick starts it.
- The identified motor model turns the acceleration into a voltage (`armVoltage.m`).

| Knob | Value | Why |
|---|---|---|
| e0 | 0.05 | a little above "just reaches upright", for the friction losses |
| k_E | 20 | the push fades over the last e0 |
| a_pump | 120 rad/s² | strong enough to beat the gear play; 40 stalled, and 90 left the energy short |
| ωc, ζc | 8 rad/s, 0.7 | keeps the arm inside about 70° while pumping |
| limit | 11 V | the rig's clamp |

(`models/controllers/swingUpLaw.m`, `params/swingUpGains.m`.)

### 7.2 The supervisor

The supervisor is the Stateflow chart `FurutaController/Supervisor/ModeLogic`, built by `models/supervisor/buildSupervisorChart.m`. It decides which law drives the motor.

| State | Mode | Motor |
|---|---|---|
| Idle | Idle (0) | off |
| Enabled / Waiting | Idle (0) | off: enabled, hanging, swing-up not allowed |
| Enabled / SwingUp | SwingUp (1) | energy swing-up |
| Enabled / Stabilize | Stabilize (2) | the chosen balance law |
| Enabled / Recover | Recover (4) | brakes the arm and brings it to the middle |
| SafeStop | SafeStop (3) | off, latched until disabled |

![The supervisor chart, FurutaController/Supervisor/ModeLogic](figures/final-stateflow-chart.png)

| Guard | When | Numbers (rig) |
|---|---|---|
| Catch: SwingUp → Stabilize | the pendulum near upright and slow (or moving toward upright), and the arm slow and near the middle | \|θ1\| ≤ 12°, \|θ̇1\| ≤ 2 rad/s (5 toward upright), \|θ0\| ≤ 40°, \|θ̇0\| ≤ 6.5 rad/s |
| Fall: Stabilize → SwingUp | \|θ1\| > 30°, at any speed | the hysteresis between 12° and 30° stops the rig's chatter from ending the balance |
| Recover | the arm would stop past 100° if braked now at 60 rad/s² | brakes before the trip |
| Recover done | \|θ0\| ≤ 10° and \|θ̇0\| ≤ 0.5 rad/s | then the swing-up tries again |
| SafeStop | \|θ0\| > 150° | before the cable winds up |
| Disable | ENABLE off | wins over everything |

**Order:** the outer transitions (disable, the arm limit) are checked before the inner ones. A junction makes the first step choose the right mode, so there is no one-step delay in Idle.

**Tests:** `tests/tSupervisor.m` tests each of the 21 transitions, each guard's edges and the priorities: 44 tests in all (`docs/supervisor.md`).

### 7.3 Results in simulation

From hanging, the simulated swing-up reaches the catch and ends in Stabilize (`runScenario("swingUp")`). On the plant with 4° of play, all three laws hold after the handover.

## 8. Hardware-in-the-loop, dashboard and digital twin

### 8.1 The controller on the board

`models/hil/FurutaHardware.slx` places the same `FurutaController` between the rig's sensors and its motor. It is laid out Sense → Decide → Act:

| Block | Does |
|---|---|
| Sensors | **Arm encoder:** read by the ESP32's pulse counter, in hardware, so no edge is lost (`src/pcnt_encoder.c`). **MT6701:** read over I²C with a 2 ms limit per read and up to two retries in the same step (`src/mt6701_i2c.c`). The counts become radians |
| Link In | Command frames from the PC (MOTOR, ENABLE, SWING-UP, law, MAX VOLTAGE, arm target), with the heartbeat rule |
| Controller | `FurutaController` by model reference: the same model as in simulation |
| Actuator | The software trip (below), then volts to PWM duty and the direction pin |
| Link Out | One telemetry frame per 5 ms step (60 bytes, CRC-16) |

The C drivers are called from MATLAB Function blocks with `coder.ceval`, and compiled into the board's image by `coder.updateBuildInfo`. In simulation on the PC the calls are skipped.

![Hardware harness](figures/fp71-hardware-harness.png)

**Timing:** the board holds the 5 ms step. The measured gaps between steps were 4988–5012 µs, with 0 overruns, in the runs of 30 November.

### 8.2 Safety

| Protection | What | Clears |
|---|---|---|
| Voltage clamp | MAX VOLTAGE from the console, and the controller's 10 V gate | — |
| Trip 1 | arm past 120° | by itself, once the arm is back and still for 1 s |
| Trip 2 | arm faster than 10 rad/s for 0.15 s | the same |
| Trip 3 | the pendulum sensor misses 3 reads in a row, or more than 5 in 1 s | only by switching MOTOR off |
| Trip 4 | voltage pinned at MAX VOLTAGE for 0.5 s | by itself |
| SafeStop | arm past 150° (supervisor) | ENABLE off |
| Heartbeat | no command from the PC for 0.5 s: MOTOR, ENABLE and SWING-UP off, latched | switching them off and on |
| STOP button | all three off at once | — |
| 12 V switch | the **emergency stop**: it cuts the motor supply directly. Within reach in every session, with someone assigned to it (`docs/rig-checklist.md`) | — |

`tests/tSafetyTrip.m` tests every trip and every re-arm condition. `docs/rig-checklist.md` is the session procedure.

### 8.3 The dashboard

The rig console, `models/hil/rigConsole.m`, is the dashboard. It runs on the PC and talks to the board over the USB serial link.

**What it shows:**
- **Controls:** STOP, the MOTOR, ENABLE and SWING-UP switches, the law, MAX VOLTAGE and the arm target.
- **Status:** the current mode and trip (with their meaning), and the link's health.
- **Plots:** the last 10 s of the pendulum angle (with the capture region), the arm angle (with its target) and the motor voltage (with MAX VOLTAGE).
- **Twin:** the 3D twin (section 8.4).
- **Recording:** RECORD saves the run, every 5 ms step, into `data/`.

The serial port lives in a separate helper process, `rigBridge.ps1`. While MATLAB is held up, the helper repeats MATLAB's last command for up to 1 s, so that a short pause of MATLAB does not stop the motor. If MATLAB freezes for longer, the board still switches off.

![Rig console](figures/fp83-console-twin.png)

### 8.4 The digital twin

`models/twin/FurutaTwin.m` draws the rig in 3D, with its real dimensions:
- the arm box;
- the pendulum joint at L0;
- the pendulum, Lp long, with its end disc.

It moves from the same two measured angles the controller uses, ten times a second. `tests/tFurutaTwin.m` checks the zero and the sign of both angles against the conventions, and the frame rate (more than 20 frames a second; about 100 on our PC).

A second, cyan "ghost" rig, `TwinGhost.m`, shows the plant model's prediction. It runs from the board's state with the voltage the board applied, resynchronises every 0.2 s, and shows how far the model drifts in that time.

**Limitation:** drawing the 3D view can hold MATLAB up. On the rig the twin is therefore switched on from the console (VIEW) and starts off.

**Live on the rig:** in the final session (15 December) the twin ran with the rig for over a minute, with LQR: a swing-up, a hold, a fall and an automatic swing-up again, with no trip and no link loss during the recording. The screen recording is in the demo video.

![The console with the twin, live on the rig](figures/final-twin-live.png)

![Twin](figures/fp82-twin.png)

## 9. Results and comparison of the controllers

The tests follow `docs/test-protocol.md`; metric definitions are in section 9.1. The rig runs are from 28 November (holds, swing-ups, arm steps; section 9.3) and 15 December (holds, releases, pushes; section 9.5), with the rig's gains and the velocity filter. The table is built by `analysis/benchmarkComparison.m` (`tables/fp91-comparison.md`).

### 9.1 Metrics

The definitions follow [5].

| Metric | Definition |
|---|---|
| Maximum deviation | largest \|e\| in the window |
| Rise time | time from 90 % to 10 % of the starting error (the response is a regulator: it starts away from 0 and should return to 0) |
| Overshoot, peak time | largest excursion past the reference, in % of the starting error, and when |
| Settling time | time after which \|e\| stays inside the band (1° for θ1, 5° for θ0) |
| Steady-state error | mean and rms of e over the last 1 s |
| IAE, ISE, ITAE | ∫\|e\|dt, ∫e²dt, ∫(t − t0)\|e\|dt |
| Control effort | peak and rms of the motor voltage; time at the voltage limit |

All averages are weighted by time, so the simulation's uneven solver steps count correctly.

### 9.2 Simulation: every metric, release from 5°

The standard disturbance on the nonlinear harness, with the design gains (table `fp91-comparison.md`, rows "sim design").

| Metric | PID | Pole placement | LQR |
|---|---|---|---|
| Maximum deviation | 5.0° | 5.0° | 5.0° |
| Rise time (90 % to 10 %) | 0.086 s | 0.053 s | 0.057 s |
| Peak time | 0.29 s | 0.19 s | 0.18 s |
| Overshoot | 28 % | 27 % | 29 % |
| Settling time (±1°) | 0.40 s | 0.25 s | 0.27 s |
| Steady-state error, rms over the last second | 0.13° | 0.12° | 0.19° |
| IAE | 1.2 deg·s | 1.0 deg·s | 1.1 deg·s |
| ISE | 1.4 deg²·s | 1.1 deg²·s | 1.2 deg²·s |
| ITAE | 1.7 deg·s² | 1.6 deg·s² | 2.0 deg·s² |
| Peak voltage | 6.0 V | 5.8 V | 5.8 V |
| RMS voltage | 1.7 V | 1.6 V | 1.8 V |

Pole placement is the quickest (rise, settling and IAE), and LQR has the earliest peak. All three have the same maximum deviation, the 5° start itself.

The "sim rig" rows of the same table (rig gains, 4° of play) show why rise time means little on the rig: the 11 Hz chatter crosses 10 % of the start within 0.03 s, before the pendulum has truly settled.

### 9.3 Rig results, 28 November

**Holding, 30 s:**

| Law | Pendulum rms | Pendulum max | Arm max | Voltage rms | Time at the limit |
|---|---|---|---|---|---|
| PID | 2.9° | 8.0° | 22° | 7.3 V | 29 % |
| Pole placement (2 runs) | 2.9° (2.7–3.1) | 9.5° | 37° | 7.3 V | 32 % |
| LQR | 2.9° | 8.3° | 67° | 7.6 V | 36 % |

**Swing-up and catch:**

| Law | Swing-ups caught | Median time to catch | Handovers held |
|---|---|---|---|
| PID | 100 % | 0.88 s | 11 of 13 |
| Pole placement | 100 % | 0.94 s | 11 of 13 |
| LQR | 100 % | 0.88 s | 12 of 12 |

**Arm target step of 20°** (3 runs each):

| Law | Arm max deviation | Pendulum max | Held |
|---|---|---|---|
| PID | 32° (25–43) | 7.5° | 3 of 3 |
| Pole placement | 41° (38–47) | 9° in 2 runs; 1 run fell | 2 of 3 |
| LQR | 42° (30–55) | 7.9° | 3 of 3 |

![Holding, rig and simulation](figures/fp91-hold.png)

### 9.4 Comparison

- **In simulation, on the design model:** all three meet every requirement. Pole placement settles fastest, LQR has the lowest error integrals, and PID has the largest phase margin (section 6.6).
- **On the rig:** all three balance with the same 2.9° chatter, set by the gear play rather than by the law (section 10). The differences show in the arm:
  - **PID**, which has the strongest arm integral, kept the arm closest to the middle.
  - **LQR** lets the arm wander furthest, but held every handover.
  - **Pole placement** had the one fall during a step.

### 9.5 Rig results, final session (15 December)

The velocity-filter build, MAX VOLTAGE 11 V, the rig's gains. Computed by `analysis/finalSession.m` (`tables/final-*.csv`). In the whole session there were no trips, no missed sensor reads and one repeated read.

**Why "settling into the chatter".** On the rig the pendulum never stays inside the protocol's 1° band, because the gear play keeps it chattering at about 3° rms (section 10). We therefore measure settling against each law's own **holding level L**: the 99th percentile of |θ1| while it holds undisturbed (7.1–7.5°). Settling time is the time after which |θ1| stays below L for 1 s.

**Holding, 30 s** (a second day, to compare with 28 November in section 9.3):

| Law | Pendulum rms | Pendulum max | Holding level L | Voltage rms | Time at the limit | Chatter | Arm range |
|---|---|---|---|---|---|---|---|
| PID | 3.0° | 10.4° | 7.5° | 7.3 V | 30 % | 11.5 Hz | 85° |
| Pole placement | 3.1° | 9.0° | 7.1° | 7.5 V | 33 % | 10.5 Hz | 60° |
| LQR | 3.1° | 9.1° | 7.4° | 7.5 V | 36 % | 10.9 Hz | 88° |

The two days agree within 0.2° and 0.2 V: the chatter is a property of the rig, not of the day.

**Release from a tilt** (three runs per law). The pendulum was held against a gauge and ENABLE switched on as it was let go. It read 5.3–11.9° at the release, not 5°, probably because the pendulum moved off the gauge before the controller took over. Each run is reported with its own start. Ranges over the three runs:

| Metric | PID | Pole placement | LQR |
|---|---|---|---|
| Start | 6.2–11.9° | 5.3–11.8° | 5.6–10.5° |
| Maximum deviation | 7.8–11.9° | 8.7–12.8° | 6.7–11.8° |
| Rise time (90 % to 10 %) | 0.045–0.080 s | 0.035–0.110 s | 0.040–0.060 s |
| Settling into the chatter | 0.03–0.54 s | 0.03–0.45 s | 0–0.27 s |
| rms from 1 s to 5 s | 3.1–3.4° | 2.9–3.0° | 2.7–2.9° |
| IAE, 5 s | 13.5–14.6 deg·s | 13.1–13.3 deg·s | 11.5–13.6 deg·s |
| Arm movement | 22–25° | 27–47° | 24–51° |
| Voltage: peak, rms | 10 V, 7.4–7.5 V | 10 V, 7.1–7.3 V | 10 V, 7.1–7.3 V |

Read with care:
- **Every release was caught**, and the pendulum was back in its chatter within 0.55 s, against 0.25–0.40 s to ±1° in simulation (section 9.2).
- **Overshoot (51–115 %) and peak time are not meaningful here.** The first chatter swing after the catch is about as large as the start, so the numbers measure the chatter, not the response. The same holds for the IAE: about 12 deg·s of the 5-second total is the chatter itself (3° rms for 5 s), against 1.0–1.2 deg·s in simulation.
- **LQR did slightly best** (lowest IAE, rms and settling), but the differences are within the spread of the runs.

![Releases on the rig](figures/final-release.png)

**Pushes** (one run per law, 4–5 taps about 5 s apart):

| Law | Taps | Peak lean | Settling into the chatter | Arm movement |
|---|---|---|---|---|
| PID | 5 | 7.1–8.7° | 0–0.11 s | 20–46° |
| Pole placement | 4 | 7.1–8.5° | 0–0.01 s | 24–30° |
| LQR | 5 | 6.2–9.8° | 0–0.19 s | 18–55° |

- **All three rejected every tap** and were back in the chatter within 0.2 s, but the taps were gentle: their peak lean is only 1–2° above the holding level.
- **Harder taps**, in three earlier push runs of the same session, knocked the pendulum over with each law. The largest lean recovered from, in a release or a push, was **12.8°**. These runs are kept in `data/` and not used in the table.
- The pushes, like the holds, rank the laws by the arm, not by the pendulum: **pole placement** moved the arm least (24–30°) and recovered fastest.

![Pushes on the rig](figures/final-push.png)

**The observer was not compared on the same day.** The session went to the graded tests and the video. The observer's rig results remain those of 30 November (section 6.7).

## 10. Simulation against experiment

### 10.1 The gap

The design model predicts a pendulum held within 0.25° with a quarter of a volt. On the rig it chatters at 2.9° and about 11 Hz, with 7.3 V and 31 % of the time at the voltage limit. **Every difference was traced to a cause** by adding the rig's effects to the model one at a time (`analysis/simVsExperiment.m`, `docs/sim-vs-experiment.md`).

**Holding, pole placement:**

| Model | Pendulum spread | Voltage | Time at 10 V | Chatter |
|---|---|---|---|---|
| **Rig** | **2.9°** | **7.3 V** | **31 %** | **11.3 Hz** |
| A ideal | 0.25° | 0.24 V | 0 % | none |
| B + arm stick-slip friction | 0.77° | 0.95 V | 0 % | none |
| C + encoder counts | 0.81° | 1.0 V | 0 % | none |
| D + driver | 0.85° | 1.2 V | 0 % | none |
| E + pendulum zero error | 0.86° | 1.2 V | 0 % | none |
| F + gear play 4° | 2.1° | 6.6 V | 20 % | 11.7 Hz |
| F with 5° of play | 2.5° | 7.3 V | 33 % | 11.1 Hz |

![Ladder](figures/fp92-ladder.png)

![Chatter](figures/fp92-hold.png)

### 10.2 Each difference and its cause

| Difference | Cause | Evidence |
|---|---|---|
| Pendulum chatters at about 2.9° | **Gearbox play.** The arm encoder is on the motor, so the controller acts on the motor angle while the arm lags inside the play. That delay makes a limit cycle | Row F; the amplitude grows with the play |
| Chatter at 10.5–11.3 Hz | The same play: 11.1–11.7 Hz in the model with 4–5° | Play sweep |
| 7.3 V rms and about 30 % of the time at the limit | The controller chases the limit cycle | 5° of play gives 7.3 V and 33 % |
| A slow arm limit cycle without the play | Arm stick-slip friction (breakaway at about 1.9 V) | Row B |
| Encoder counts | Negligible in the hold | Row C |
| Driver loss and supply limit | Small: +0.2 V rms | Row D |
| The pendulum reads 0.6–1.1° off zero | Zero error of the pendulum sensor, set at power-up. It shifts the mean reading, not the spread | Row E |
| The arm wanders up to 67° while holding, and overshoots a 20° step by 16–55° | **Partly explained.** Weak damping in the gear contact reproduces the overshoot (41–54°) and the slow arm swing (0.5–0.6 Hz), but then the chatter is too fast (19 Hz). The gear contact is more complex than the model's spring and damper | Gear sweep, step cases |

The play measured by hand at the arm was about 2°; the closed-loop behaviour fits 4–5°.

**Limits of this analysis:**
- the pendulum sensor's own lag was not measured;
- the arm friction was fitted without the chatter;
- the hold ladder uses the rig data of 28 November; the holds of 15 December agree within 0.2° and 0.2 V (section 9.5).

![Step](figures/fp92-step.png)

### 10.3 What it means for the design

The rig's performance is limited by the gear play, not by the choice of law. That is why:
- the three laws chatter alike;
- the rig needs gentler gains than the design (section 6.6);
- the observer, which looks past the play, cut the voltage most in the runs so far (section 6.7; not yet compared on the same day).

A gearbox without play, or an encoder on the arm itself, would bring the rig close to the design model.

## 11. Conclusions

**Done:**
- Every parameter of the model was identified on the rig.
- Two independent simulation models agree within a thousandth of a degree.
- Three balance controllers meet all eight requirements in simulation.
- The energy swing-up and the Stateflow supervisor caught every swing-up on the rig, with all three laws, with a median time under a second.

**Single source:** the same controller model runs in simulation and on the board, with a dashboard and a 3D twin.

**The gap:** the main difference between simulation and the rig is the gearbox play. The model reproduces it once the play is added.

**On the rig:** all three laws caught every release from up to 12° and rejected every tap, returning to their chatter within about half a second. The chatter (3° rms, about 11 Hz) is the same for all three laws and on both test days, so the rig cannot separate the laws by their balance. It separates them by the arm.

**Still open:**
- the observer, which cut the voltage from 7.3 V to about 1 V on the rig, was not compared with the filter on the same day;
- the arm's slow wander is only partly explained by the model (section 10.2);
- the remedy for the chatter is mechanical: a gearbox without play, or an encoder on the arm itself.

## 12. Contribution of each team member

*[Required: the rubric gives 0 for this item without it. Put each member's name against the areas they did, using `docs/CONTRIBUTIONS.md`, the Jira assignees and the git history. Add hardware and meeting work that has no commit. Then delete this note.]*

| Member (ID) | Role | Work areas | Jira tickets |
|---|---|---|---|
| *[name]* | Team lead, integration | repository, Jira, merging, the rig sessions | FP-1–4, FP-11–12 |
| *[name]* | Modelling and stability | derivation, the two plants, validation, linearisation, stability, controllability and observability | FP-32–38, FP-41–43 |
| *[name]* | PID and pole placement | requirements, PID, pole placement, their rig tuning | FP-44, FP-47–48, FP-75–76 |
| *[name]* | LQR and hybrid control | LQR, swing-up, Stateflow supervisor, its tests | FP-49, FP-63–68 |
| *[name]* | Hardware | build, wiring, identification, the board model, the safety trips | FP-53–61, FP-69–74 |
| *[name]* | Dashboard and twin | the rig console, the link, the twin and its ghost | FP-78–83 |
| *[name]* | Testing and documentation | benchmark protocol and metrics, simulation against experiment, observer, report, video | FP-86–92, FP-108, FP-93–106 |

The ticket ranges are where the work is recorded in Jira; change them to match who actually did each ticket.

## 13. References

*[Confirm each source was used, and add any other: every external source must be cited (project description, section 7). Sources marked † are the ones the team's notes and code point to; check them before submission.]*

1. Project description, *Furuta Pendulum (Rotary Inverted Pendulum): Modelling, Hybrid & Control, and Real-Time Dashboard*, MCT411 / MCT413s / MCT414, Faculty of Engineering, Ain Shams University, Fall 2026.
2. † B. S. Cazzolato and Z. Prime, "On the dynamics of the Furuta pendulum", *Journal of Control Science and Engineering*, vol. 2011, article 528341, 2011. Used for: the reference derivation of the equations of motion.
3. † K. J. Åström and K. Furuta, "Swinging up a pendulum by energy control", *Automatica*, vol. 36, no. 2, pp. 287–295, 2000. Used for: the energy-based swing-up.
4. † K. J. Åström and R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, 2nd ed., Princeton University Press, 2021 (free at fbsbook.org). Used for: state feedback, LQR, observers and the Kalman filter, PID.
5. † K. Ogata, *Modern Control Engineering*, 5th ed., Prentice Hall, 2010. Used for: the transient-response definitions and the error integrals.
6. † A. E. Bryson and Y.-C. Ho, *Applied Optimal Control*, Hemisphere, 1975. Used for: Bryson's rule for the LQR weights.
7. D. Karnopp, "Computer simulation of stick-slip friction in mechanical dynamic systems", *Journal of Dynamic Systems, Measurement, and Control*, vol. 107, no. 1, pp. 100–103, 1985. Used for: the arm's stick-slip friction model.
8. † *Furuta Pendulum: Modeling, Identification and Control*, technical report of another MCT411 team (Team 8), Ain Shams University, 21 November 2026 *[confirm the team's name with them]*. Used for: the idea of a predicting observer (§6.7). Cited for academic integrity, as the project description requires.
9. † R. Tedrake, *Underactuated Robotics*, course notes, MIT (underactuated.mit.edu). Used for: energy shaping and LQR background.
10. MagnTek, *MT6701 magnetic angle sensor datasheet*. Used for: the I²C angle registers and resolution.
11. Cytron Technologies, *MD10C 10 A DC motor driver datasheet*. Used for: the PWM and direction inputs.
12. Espressif Systems, *ESP32 Technical Reference Manual* and *ESP-IDF v4.4 Programming Guide* (pulse counter and I²C drivers). Used for: the encoder and sensor drivers in `models/hil/src/`.
13. The MathWorks, documentation for Simulink, Stateflow, Simscape Multibody, Control System Toolbox (`place`, `lqrd`, `dlqe`) and the Simulink Support Package for Arduino Hardware, R2026a.
14. *[Any video from section 9 of the project description that the team used, with its link.]*

---

## Appendix A. Where everything is in the repository

| What | Where |
|---|---|
| Equations of motion | `derivation/deriveFurutaEquations.m`, `linearizeFuruta.m` |
| Parameters, gains, requirements | `params/` |
| Plants | `models/plant/` |
| Controllers and swing-up | `models/controllers/` |
| Controller model and supervisor | `models/supervisor/` |
| Simulation harness | `models/FurutaSimHarness.slx`, `models/runScenario.m` |
| Board model, drivers, safety, link, console | `models/hil/` |
| Digital twin | `models/twin/` |
| Design scripts, identification, metrics | `analysis/` |
| Recorded runs | `data/` (index in `data/README.md`) |
| Unit tests | `tests/`, run with `buildtool` |
| Design decisions and numbers | `docs/design-decisions.md` |
| Simulation against experiment | `docs/sim-vs-experiment.md` |
| Guide to the repository | `docs/repo-guide.md` |
