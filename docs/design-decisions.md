# Design decisions and numbers

Every design choice in the Furuta pendulum project: what we chose, the number, and why. Use it to prepare for the Phase 1–2 discussion. The last part lists the questions most likely to come up, each with a short answer.

Where the numbers live: `params/furutaParams.m` (plant), `params/controlRequirements.m` (requirements, supervisor), `params/pidGains.m`, `params/polePlacementGains.m`, `params/lqrGains.m`, `params/swingUpGains.m`, `params/armTrimGains.m`, `params/rigHardware.m` (board, safety trip).

> **Two sets of gains.** The report shows the **simulation designs** (Phase 2), which meet every requirement on the model. The rig runs **gentler gains**, because of the gear play. Both are listed below. If asked, say: "the report is the Phase 2 design; the rig gains are the start of the Phase 3 simulation-versus-experiment work."

---

## 1. The system

| Choice | Value | Why |
|---|---|---|
| State | x = [θ0, θ1, θ̇0, θ̇1] | θ0 arm angle, θ1 pendulum angle (0 = upright). Two angles plus their speeds fully describe a 2-DOF mechanism |
| Input | motor voltage u (V) | That is what the driver delivers. The motor model turns u into torque τ, so the mechanical equations still have τ, as the rubric asks |
| Sign of θ1 | 0 upright, positive the same way as θ0 | The controllers work around upright, so upright is the origin |
| Method | Euler–Lagrange | Needs only two energies (T and V) and the generalised coordinates; internal forces between arm and pendulum never appear |

### Modelling assumptions

| Assumption | Why it is safe |
|---|---|
| Rigid links | Aluminium arm and printed pendulum barely bend at these loads |
| Arm turns in a horizontal plane | Gravity does no work on the arm, so gravity appears only in the pendulum equation |
| Thin pendulum | Its inertia about its own long axis is tiny |
| Motor inductance neglected | Electrical time constant L/R is well under 1 ms, much faster than the 5 ms sample |
| No backlash in the design model | The design uses an ideal gear. The play was found on the rig later; it is now an option in the analytic plant (`backlash = 1`) |

### Parameter groups (they appear in the equations)

| Group | Formula | Meaning |
|---|---|---|
| α | J0 + m1 L0² | arm inertia seen by the motor |
| β | J1 + m1 l1² = 6.65e-5 kg·m² | pendulum inertia about its joint |
| γ | m1 L0 l1 | coupling: how arm acceleration reaches the pendulum |
| δ | m1 g l1 | gravity torque |
| kU | Ng Kt / Rm = 0.105 N·m/V | voltage to torque |
| kB | Ng² Kt Ke / Rm = 0.100 N·m·s/rad | back-EMF damping |

---

## 2. Identified parameters (all measured on our rig)

| Parameter | Value | How we got it |
|---|---|---|
| Gear ratio Ng | 56 | encoder counts over one output turn (exact) |
| Winding resistance Rm | 9.04 Ω (±0.19) | stall test plus steady-speed fit |
| Ke = Kt | 0.0170 V·s/rad | steady speeds at several voltages, least squares. Equal in SI units |
| Brush drop Vb | 0.13 V | same fit |
| Supply Vmax | 12.1 V | measured at the motor at duty 1 |
| Driver offset | −0.12 V | fit of motor voltage against duty, 0.2–1.0 |
| Arm inertia J0 | 5.2e-3 kg·m² (±4.4 %) | six voltage steps on the arm, simulation fitted to the angle. 98 % of it is the rotor through the 56:1 gearbox (reflected inertia scales with 56² ≈ 3100) |
| Arm viscous b0 | 5.9e-3 N·m·s/rad (±16 %) | same fit; weakly set because kB is 17× larger |
| Arm running friction Tc0 | 0.039 N·m | steady-speed fit (0.037 CCW / 0.041 CW) |
| Arm breakaway Ts0 | 0.19 N·m | raised the voltage until the arm moved (≈ 1.9 V) |
| L0 | 0.077 m | measured, motor axis to pendulum joint |
| m1 | 0.015 kg | scale: 7 g printed part + 8 g coin |
| l1 | 0.061 m | CAD (61.2 mm), agreed 61 mm |
| J1 | 1.07e-5 kg·m² (±10 %) | period of the free swing gives β, then J1 = β − m1 l1². CAD gives 1.04e-5 |
| Bearing viscous b1 | 6.4e-5 N·m·s/rad (±3 %) | decay of three free swings (609ZZ bearing) |
| Bearing dry Tc1 | 4.5e-5 N·m (±8 %) | same swings |
| Gear backlash | ≈ 2° at the arm | measured by hand (2026-11-20). In the analytic plant as an option |
| Arm encoder | 2464 counts/rev (11 PPR × 4 × 56) = 0.146°/count | motor Hall encoder on the ESP32 pulse counter |
| Pendulum sensor | 16384 counts/rev (14-bit MT6701) = 0.022°/count | magnetic angle sensor over I2C |

**Why the spreads matter:** the ± values are the variation between repeated tests. The robustness test moves each parameter by its spread and checks that every controller still balances.

---

## 3. Open-loop validation

| Test | What | Result | Why we did it |
|---|---|---|---|
| A | arm locked, pendulum released 20° off hanging | period and decay within 0.003 % and 0.1 % of the damped-pendulum formula | hanging is stable and oscillates (rubric) |
| B | both joints free, released off hanging: Simscape vs equations | 0.00006° | independent check of the derivation |
| C | 3 V pulse with the motor: Simscape vs equations | 0.0003° | checks the motor and coupling terms |
| D | released 2° from upright | falls past 90° in about 0.4 s; models agree within 0.0008° | upright is unstable (rubric) |
| E | no friction: total energy | 0.006 % drift | a wrong term would make energy drift; 0.006 % is integration error |
| F | linear models of the two plants | equal to 2e-7 | linearisation is the same from both plants |

- **Two plants on purpose:** the analytic plant uses our equations; the Simscape Multibody plant is built from bodies and joints with the CAD and does not use our equations. Agreement proves the derivation.
- **Linear model range:** follows the nonlinear fall within 5 % up to about 80°. The controllers only need a few degrees.
- **Simscape comparison used viscous friction only:** the stick-slip friction is a custom model in the analytic plant, so it was switched off for a like-for-like comparison. It stays on in every controller simulation.

---

## 4. Stability analysis (linearised at upright)

```
A = [ 0   0        1        0      ]     B = [  0      ]
    [ 0   0        0        1      ]         [  0      ]
    [ 0  -1.823  -20.358    0.013  ]         [  20.196 ]
    [ 0  136.881  21.564   -0.976  ]         [ -21.393 ]
```

| Result | Value | Meaning |
|---|---|---|
| Upright eigenvalues | 0, **+11.17**, −11.98, −20.53 rad/s | +11.17 is unstable: a lean grows by e every 90 ms, doubles every 62 ms. 0 = the arm angle has no spring to any position |
| Hanging eigenvalues | 0, −0.52 ± 11.62j, −20.29 | stable; swing at 11.6 rad/s = 1.85 Hz, slow decay −0.52 |
| Controllability rank | 4 (condition number 3.1e5) | one voltage steers all four states, so any poles can be placed |
| Observability rank, both angles | 4 | the two encoders give the full state |
| Observability rank, θ1 only | 3 | the pendulum cannot tell where the arm is: the arm encoder is essential |
| Zero of u → θ0 | **+11.15** and −12.11 rad/s | right-half-plane zero: the arm is **non-minimum phase**. To bring the arm home you must first move it the wrong way. Arm positioning must be slow |
| Zero of u → θ1 | 0 | a constant voltage spins the arm at constant speed and the pendulum does not notice. A loop on θ1 alone cannot stop arm drift |
| 136.881 in A | gravity term | positive sign = the instability |
| B signs | +20.2 arm, −21.4 pendulum | pushing the arm forward tips the pendulum back: this is how the arm corrects a lean |

---

## 5. Control requirements (same for all three controllers)

Standard test: release from θ1 = 5°, at rest, arm at 0.

| Requirement | Value | Why that number |
|---|---|---|
| Sample time Ts | 5 ms | 18 samples per 90 ms e-folding time of the fall (rule of thumb ≥ 10). The ESP32 holds 5 ms with both sensors and the motor |
| Disturbance | 5° | repeatable on the rig (hold against a gauge and let go), well inside the linear range |
| Largest \|θ1\| | ≤ 8° | 5° start plus margin for the wrong-way arm move |
| Settling into ±1° | ≤ 1.5 s | poles a few times faster than the 90 ms fall |
| Overshoot past 0 | ≤ 30 % of the tilt | a calm catch |
| Largest \|θ0\| | ≤ 60° | far from the 150° soft limit and the ±180° cable |
| Arm back into ±5° | ≤ 4 s | slow on purpose: the +11.15 zero |
| Largest \|u\| | ≤ 6 V | half the 12.1 V supply: headroom for model error and bigger pushes |
| θ1 rms while balancing | ≤ 0.5° | above sensor resolution, allows a small friction limit cycle |
| \|θ0\| while balancing | ≤ 5° | stays near the middle |

The course spec names the metrics but gives no values, so we set them from the analysis and the rig limits.

---

## 6. Controller choices shared by all three laws

| Choice | Value | Why |
|---|---|---|
| One controller model | `FurutaController.slx` | same velocity estimate, voltage limit and supervisor for every law; only the law changes. Simulation and rig run the same model |
| Velocity estimate | filtered difference of the angles, low-pass 30 Hz | the system is observable from the angles, so speeds can be computed. 15 Hz until the step time was measured (FP-107); 30 Hz halves the velocity error and adds 7° of phase margin |
| State observer (optional, FP-108) | Kalman on the 5 ms upright model: 0.5 V, 0.02 rad/s, 0.5° arm play, 1 step ahead | on the plant with 4° of play it holds with 1.9 to 2.0 V rms instead of 6.6 to 6.9, never at the limit, pendulum 2.1 to 2.2° rms instead of 2.8°; the limit cycle stays, slower (about 6 Hz). The arm swings further when the pendulum zero is off (39 to 50° instead of 32 to 41°). Simulation only so far. Only the balance laws use it; trips, supervisor and logs keep the measured estimate |
| Discrete design | place / lqrd on the 5 ms discrete model | the sampling delay is in the design from the start |
| Friction compensation (design) | uc · tanh(v / 0.2 V), uc = 1.8 V | the arm needs about 1.9 V to break free; without it every law sticks and hunts in a limit cycle. Added in the direction the feedback already pushes |
| Friction compensation (rig) | uc = 0 | with the gear play the compensation rattled the gears; the integral (ArmTrim) handles the offset instead |
| Safety gate voltage | 10 V (P.uLimit) | below the 12.1 V supply, above the 6 V balance requirement so the swing-up has headroom |
| Arm soft limit | 150° → SafeStop | before the cable winds up (±180°) |
| Verification harness | `FurutaSimHarness.slx` | nonlinear plant plus the rig's effects: 5 ms sampling, encoder resolution, velocity filter, saturation, stick-slip friction. Harder to pass than the linear model |

---

## 7. PID (two loops)

```
u = Kp1·θ1 + Kd1·θ̇1                     ← pendulum PD loop
  + Kp0·e0 + Ki0·∫e0 dt + Kd0·θ̇0        ← arm PID loop, e0 = θ0 − θ0,ref
```

| Choice | Why |
|---|---|
| Two loops, not one | θ1/u has a zero at 0: one closed-loop pole stays unstable whatever the gains. The arm drifts away while the pendulum looks fine |
| Not Ziegler–Nichols | Z–N raises a gain until the loop oscillates, assuming small gains are stable. Our plant falls with any small gain |
| Kp0 positive (looks like positive feedback) | non-minimum-phase arm: to bring the arm home, first tip the pendulum toward home, which means moving the arm away first |
| Integral on the arm | removes a steady arm offset (sensor zero error, friction) |
| Anti-windup | integral clamped to ±3 V and held at 0 when \|θ1\| > 30° (not balancing) |

**Design method:** (1) pendulum poles at 40 rad/s, ζ = 0.9 from Kp1, Kd1; (2) search the arm gains on the full discrete loop for damping and phase margin; (3) refine all five for delay margin; (4) tune on the nonlinear harness (trial 5).

| Gain | Design (report) | Rig |
|---|---|---|
| Kp1 (V/rad) | 47.84 | 35.68 |
| Kd1 (V·s/rad) | 4.592 | 2.940 |
| Kp0 (V/rad) | 1.223 | 1.0 |
| Ki0 (V/(rad·s)) | 0.112 | 0.3 |
| Kd0 (V·s/rad) | 1.910 | 2.0 |
| uc (V) | 1.8 | 0 |

Design poles: −81.7, −8.14, −1.72 ± 1.61j, −0.10 rad/s (five poles: the integral adds a state). Phase margin 86.7°, delay margin 27.8 ms, gain can drop to 0.59× before instability.

Rig reasons: a gentler pendulum loop for the gear play; a stiffer arm loop because the pendulum zero is off by about 1° (run K tripped on arm drift with Kp0 0.18, Ki0 0.1).

---

## 8. Pole placement

u = −K (x − x_ref), K = place(Ad, Bd, poles).

**How the requirements pick the poles:**

| Requirement | Bound on the poles |
|---|---|
| catch the fall | pendulum pair well faster than 11.2 rad/s |
| settle in 1.5 s | real part below −4/1.5 = −2.7 rad/s |
| arm back in 4 s | arm poles faster than about 1 rad/s |
| overshoot ≤ 30 % | arm poles slow (right-half-plane zero) |
| ≤ 6 V at release | \|K2\|·5° + uc ≤ 6 V caps how fast the pendulum pair can be |

We screened 270 candidate pole sets on margins and release voltage, then simulated the survivors. With the pendulum pair at 20 rad/s every set overshot; at 25 rad/s eight sets passed everything. We chose the one with the most overshoot margin.

| | Design (report) | Rig |
|---|---|---|
| Poles | −23.75 ± 7.81j (25 rad/s, ζ = 0.95), −2, −2.6 | −11.2, −12, −18, −2 |
| K | [−1.105, −45.823, −2.080, −3.330] | [−1.681, −37.899, −2.248, −3.122] |
| Phase / delay margin | 67.3°, 43.5 ms | |

Rig poles: −11.2 mirrors the unstable +11.17; −12 keeps the plant's own stable pendulum pole; −18 fast; −2 arm. Slower poles = smaller gains = tolerate the gear play.

---

## 9. LQR

J = ∫ (xᵀQx + R u²) dt, K = lqrd(A, B, Q, R, Ts).

**Bryson's rule:** each weight = 1 / (largest acceptable value)². It turns mixed units (rad, rad/s, V) into equal costs at the limit, so each weight means something physical.

| Quantity | Design limit | Why | Rig limit |
|---|---|---|---|
| θ0 | 180° | soft arm: a stiff arm (60°) came back too fast and tipped the pendulum, overshoot stuck at 33–35 % | 25° |
| θ1 | 12° | keep the pendulum tight | 20° |
| θ̇0 | 3 rad/s | damp the arm | 4 rad/s |
| θ̇1 | 1.5 rad/s | damp the swing; limits overshoot | 4 rad/s |
| u | 2.4 V | expensive voltage keeps the release kick under 6 V | 0.6 V |

Design: Q = diag(1/π², 1/(12°)², 1/3², 1/1.5²), R = 1/2.4² (trial 8).

| | Design (report) | Rig |
|---|---|---|
| K | [−0.692, −45.782, −2.343, −3.953] | [−1.295, −39.176, −2.265, −3.228] |
| Poles | −44.72, −8.44 ± 2.69j, −0.59 | |
| Phase / delay margin | 76.4°, 42.6 ms | |

Rig: gentler pendulum loop for the play; arm limit 25° instead of 180° because with a 1° pendulum offset the 180° arm drifted to the trip in the backlash model.

---

## 10. Results (nonlinear harness, release from 5°)

| Requirement | Limit | PID | PP | LQR |
|---|---|---|---|---|
| largest \|θ1\| | 8° | 5.00 | 5.00 | 5.00 |
| settling into ±1° | 1.5 s | 0.40 | 0.24 | 0.26 |
| overshoot | 30 % | 27.9 | 26.8 | 28.8 |
| largest \|θ0\| | 60° | 17.2 | 11.7 | 12.3 |
| arm return | 4 s | 1.37 | 1.08 | 1.67 |
| largest \|u\| | 6 V | 5.98 | 5.81 | 5.80 |
| θ1 rms | 0.5° | 0.12 | 0.17 | 0.15 |
| \|θ0\| settled | 5° | 3.57 | 2.10 | 2.26 |

- **IAE** = ∫\|θ1\|dt (total error), **ISE** = ∫θ1²dt (punishes big errors), **ITAE** = ∫t\|θ1\|dt (punishes errors that last). LQR has the lowest IAE and ITAE; PP the fastest peak time (0.16 s).
- **Pole justification:** every pole is in the left half-plane; each law has a fast pendulum mode (faster than 11.2 rad/s) to catch the fall and a slow arm mode near the origin because of the +11.15 zero.
- **Robustness:** all three still balance with J0 ±9 %, arm friction ±15 %, twice the bearing friction, on the Simscape plant, and from the corners of the capture region.
- **Why all overshoots are near 30 %:** overshoot and release voltage trade against each other through K2. All three designs end at the same corner of that trade-off, just under both limits.

**On the rig** (until stopped by hand): PID 17.7 s, LQR 53 s, pole placement 97 s (arm within ±21°).

---

## 11. Swing-up (energy pumping)

Pendulum energy, zero upright at rest, normalised: E = β/2·θ̇1² + δ(cos θ1 − 1), e = E/(2δ) (−1 hanging still, 0 just reaching upright).

dE/dt = −γ cos θ1 θ̇1 θ̈0, so the arm adds energy when it accelerates against cos θ1·θ̇1.

```
a = −aPump·sat(kE·(e0 − e))·tanh(cos θ1·θ̇1 / wSign) − wc²·(θ0 − θ0,ref) − 2·zc·wc·θ̇0
```

The acceleration a becomes a voltage through the identified motor model (`armVoltage`: inertia, back-EMF, running and breakaway friction, driver loss).

| Knob | Value | Why |
|---|---|---|
| e0 | 0.05 | target a little above "just reaches upright", for friction losses |
| kE | 20 = 1/e0 | push fades over the last e0 below target; past it, it brakes |
| aPump | 120 rad/s² | strong enough to beat the gear play: 40 stalled with 4.5° of play, and 90 left the energy short at 4° (FP-68) |
| wSign | 1 rad/s | smooth the pumping sign (no chatter at the turning points) |
| aKick, eKick | 60 rad/s², 0.002 | hanging still there is no swing to pump: kick to start it |
| wc, zc | 8 rad/s, 0.7 | arm centring spring: keeps the arm inside 70° while pumping |
| uDrop | 0.25 V | brush drop 0.13 + driver loss 0.12 |
| uMax | 11 V | rig clamp |

---

## 12. Stateflow supervisor (`FurutaController/Supervisor/ModeLogic`)

Modes: Idle(0), SwingUp(1), Stabilize(2), SafeStop(3), Recover(4).

- **Why Stateflow:** the mode logic is a state machine (enable, swing up, catch, fall, limit). Drawn as states and transitions it is readable and testable; the same chart runs in simulation and on the ESP32.
- **Priority:** outer transitions first: Enable off → Idle; arm past 150° → SafeStop (latched until re-enabled).
- **Junction default transitions:** the very first step already decides the mode (no one-step delay in Idle).

| Rule | Numbers | Why |
|---|---|---|
| Catch (SwingUp → Stabilize) | \|θ1\| ≤ 20° (rig 12°), \|θ̇1\| ≤ 3 rad/s (rig 2), or up to 5 rad/s if moving toward upright | the swing-up arrives at about 5 rad/s; accepting only 2 rad/s let it spin over the top up to 65 times (run Q) |
| … and the arm slow | \|θ̇0\| ≤ 6.5 rad/s | the swing-up brings the pendulum near upright with the arm at 5–6 rad/s; at 3–4 rad/s half the swing-ups were never caught (FP-67, FP-68). Recover brakes a catch that runs out |
| … and the arm near the middle | \|θ0\| ≤ 40° | a rig catch with the arm at 49° moving out asked 18–27 V and ran to the trip; 40 not 30 so the swing-up's usual arrival (arm at 32–38°) is caught (FP-68) |
| Fall (Stabilize → SwingUp) | \|θ1\| > 30°, whatever the speed | hysteresis: without it the rig's shake (θ̇1 up to 5 rad/s near upright) switched the motor off every few steps |
| Recover trigger | predicted stop point \|θ0 + θ̇0\|θ̇0\|/(2·60)\| > 100°, or \|θ0\| > 100° | brake before the trip; 60 rad/s² is braking the motor surely gives (it reaches 65 at 10 V) |
| Recover law | a = −6²·θ0 − 2·1.5·6·θ̇0, ≤ 11 V | overdamped spring: the rig's bad catch now stops at 89° (155° without Recover), back in about 1.1 s. ω 4, ζ 1 let it reach 109° |
| Recover done | \|θ0\| ≤ 10° and \|θ̇0\| ≤ 0.5 rad/s | back in the middle and nearly still, then swing up again |

Capture-region note: with the design LQR it recovers from 15° at up to 2.25 rad/s, 20° only at 1.0 rad/s, and not from 25° (every edge set by the 10 V gate).

---

## 13. ArmTrim (arm integral for LQR and pole placement)

u = uLaw + Ki0·∫(θ0 − θ0,ref) dt, Ki0 = 0.3 V/(rad·s), clamp ±3 V, held at 0 when \|θ1\| > 30°. Not used with the PID (it already has its own integral, same values).

**Why:** the pendulum zero is the first reading after power-up (taken hanging). Its offset at upright changed from −1.2° to +0.4° between boots, so a fixed correction cannot work. A state-feedback law parks the arm wherever the offset pushes it (−40° in the run that hit the trip). The integral finds any offset by itself. Arm mean while balancing dropped from 22–60° to about 1–4°.

---

## 14. Rig and safety

| Choice | Value | Why |
|---|---|---|
| Board | ESP32, Simulink code generation, Monitor & Tune over USB | runs the same controller model; tune live |
| Loop | 5 ms, worst gap 5.01 ms | holds the sample-time requirement |
| Arm encoder | ESP32 pulse counter (PCNT), glitch filter 5 µs | counts in hardware, never misses pulses |
| Pendulum sensor | MT6701 over I2C at 400 kHz, 2 ms timeout | 14-bit absolute angle |
| Glitch rejection | a jump > 2000 counts (44°) in one 5 ms step is ignored | not physical |
| PWM | 20 kHz | above hearing |
| Start voltage clamp | 4 V | first runs safe; LQR holds starts up to 3° and taps to 1.5 rad/s at 4 V. Raise in Monitor & Tune |
| Trip: arm angle | 120° | swing-up and catch reach 77° on the backlash plant; 30° short of SafeStop, 60° short of the cable |
| Trip: arm speed | 10 rad/s for 0.15 s | swing-up pumps to 8 rad/s; the play rattles the estimate to 6.1 rad/s for a few ms |
| Trip: voltage pinned | 0.5 s at the clamp | taps pin it 0.08 s at most; a runaway pins it for good |
| Re-arm | arm inside 110° (or asked toward the middle), \|θ̇0\| ≤ 0.5, \|u\| ≤ 7 V, for 1 s | the swing-up kick asks 5.1 V, Recover 5.2–6.8 V; past the limit a gentle request back to the middle is allowed so Recover can return the arm |
| Overrun | a step later than 5.5 ms (Ts + 10 %) | health counter |
| Control panel | switches, knob, slider, lamps, gauges, scope | no typing true/false; STOP button zeros everything |

---

## 15. Questions likely to come up

### Model

1. **Why Euler–Lagrange and not Newton?** Only two energies and two coordinates; the internal forces between arm and pendulum never appear.
2. **The rubric says torque τ; why is your input voltage?** The mechanical equations do use τ. The motor model in front turns voltage into τ = kU·u − kB·θ̇0, so the controller output goes straight to the driver.
3. **Where is gravity in the arm equation?** Nowhere: the arm turns in a horizontal plane, its height never changes.
4. **Which term lets the motor reach the pendulum?** γ cos θ1·θ̈0 in the pendulum equation: accelerating the arm pushes the pendulum.
5. **Why neglect motor inductance?** L/R is well under 1 ms, much faster than the 5 ms sample.
6. **Why is J0 so much larger than J1?** It includes the rotor through the 56:1 gearbox; reflected inertia scales with 56² ≈ 3100.
7. **How did you get each parameter?** See section 2: steady-speed and stall fits for the motor, step tests for J0, free swings for J1 and the bearing, scale and CAD for geometry.
8. **How did you check the derivation?** Textbook form, energy conservation without friction (0.006 % drift), and the independent Simscape model (within 0.001°).
9. **Why two simulation models?** The Simscape model does not use our equations, so agreement proves them.
10. **What does the back-EMF do in the model?** It acts as viscous damping kB = 0.100 N·m·s/rad, 17× the mechanical friction.

### Validation and stability

11. **Show the hanging point is stable.** Eigenvalues −0.52 ± 11.62j: an oscillation at 1.85 Hz that decays; test A matches the formula.
12. **Show upright is unstable.** Eigenvalue +11.17 rad/s; from 2° it falls past 90° in 0.4 s (test D).
13. **What does +11.17 mean physically?** A lean grows by e every 90 ms (doubles every 62 ms).
14. **Why an eigenvalue at 0?** Nothing pulls the arm to any particular angle; shifting θ0 changes nothing.
15. **Is the system controllable? What does that buy you?** Rank 4: any closed-loop poles can be placed, which pole placement and LQR need.
16. **Is it observable?** Rank 4 from both angles; rank 3 from θ1 alone, so the arm encoder is essential.
17. **How far is the linear model valid?** Within 5 % up to about 80°; controllers need only a few degrees.
18. **What is the zero at +11.15 and why does it matter?** A right-half-plane zero of u → θ0: the arm must first move the wrong way, so arm positioning must be slow. It is why the arm poles are slow.
19. **Why can't a controller on θ1 alone work?** u → θ1 has a zero at 0; the arm drifts at constant speed unseen.

### Requirements

20. **Where do your requirement numbers come from?** The spec names the metrics but no values; we derived them from the falling pole, the RHP zero, the supply and the arm travel (section 5).
21. **Why 5 ms?** 18 samples per 90 ms fall time; the ESP32 holds it.
22. **Why 6 V and not 12?** Half the supply leaves headroom for model error and bigger disturbances.
23. **Why is the arm allowed 4 s to return?** Deliberately slow because of the RHP zero.

### Controllers

24. **Why two loops in the PID?** The θ1/u zero at 0 leaves one pole unstable with a single loop.
25. **Why not Ziegler–Nichols?** It assumes small gains are stable; our plant falls with any small gain.
26. **Kp0 is positive: isn't that positive feedback?** No, it's the non-minimum-phase arm: to bring the arm home it must first tip the pendulum toward home.
27. **How did you choose the pole-placement poles?** Each requirement bounds them (section 8); 270 sets screened, survivors simulated, 25 rad/s ζ 0.95 pendulum pair and −2, −2.6 arm.
28. **What is Bryson's rule?** Weight = 1/(largest acceptable value)²; makes the units comparable and the weights physical.
29. **Why 180° for θ0 in the LQR?** A stiff arm weight brought the arm back too fast and overshot the pendulum (33–35 %).
30. **Why are K1 and K2 negative?** u = −Kx, so the applied terms are +1.1θ0 and +45.8θ1: a forward lean pushes the arm forward, tipping the pendulum back.
31. **Pole placement vs LQR: what's the difference?** Same law u = −Kx. In pole placement you choose the poles; in LQR you choose the costs and the Riccati equation gives the optimal K.
32. **Why design in discrete time?** The sampling delay eats phase margin; designing on Ad, Bd includes it.
33. **What is the delay margin, and why report it?** The extra delay the loop tolerates before going unstable. The rig has delays (filter, sample, gear play), so it is the most relevant margin: PID 28 ms, PP 44, LQR 43.
34. **Why friction compensation?** The arm needs ~1.9 V to break free; without it every law hunts in a limit cycle.
35. **How do you get the velocities without sensors?** Filtered differences of the angles at 30 Hz; possible because the system is observable. A Kalman observer is designed (FP-108) and can be built in with `rigBuild(Observer=true)`.
36. **Why anti-windup?** So the integral doesn't charge up while the pendulum is down or the voltage saturates: clamp ±3 V, reset when \|θ1\| > 30°.

### Results

37. **Justify the closed-loop poles.** All in the left half-plane; a fast pendulum mode to catch the 11.2 rad/s fall; a slow arm mode near the origin because of the RHP zero.
38. **Which controller is best?** In simulation PP settles fastest and holds the arm tightest; LQR has the best error integrals and gain tolerance; PID the largest phase margin. On the rig PP was calmest (97 s).
39. **Why are all overshoots close to 30 %?** Overshoot and release voltage trade through K2; all designs sit at the same corner, under both limits.
40. **How robust are they?** All balance with parameters moved by their measured spread, on the Simscape plant, and from the capture-region corners.
41. **Your rig gains differ from the report. Why?** About 2° of gear play adds delay the design model lacks, so the rig needs gentler gains. That's the Phase 3 simulation-versus-experiment discussion; the play is now in the simulation.

### Beyond Phase 2 (if asked about progress)

42. **How does the swing-up work?** It pumps energy: the arm accelerates against cos θ1·θ̇1 until the energy reaches upright, then the supervisor hands over to the balance law.
43. **When does it switch from swing-up to balancing?** \|θ1\| ≤ 12–20°, pendulum slow (or moving toward upright up to 5 rad/s), arm slow (≤ 6.5 rad/s) and near the middle (≤ 40°).
44. **What happens if the arm runs toward the limit?** Recover mode predicts where the arm would stop; if past 100°, it brakes and brings the arm back, then the swing-up tries again. Past 120° the harness trips, past 150° SafeStop.
45. **Why add an integral to LQR and pole placement on the rig?** The pendulum zero offset changes each power-up (−1.2° to +0.4°); the integral removes whatever offset there is.
46. **Why Stateflow for the supervisor?** It's a state machine; drawn as states it is readable, testable, and the same chart runs on the ESP32.
47. **What safety do you have?** Voltage clamp (start 4 V), safety gate 10 V, trip on arm angle 120°, arm speed, pinned voltage; SafeStop at 150°; STOP button; hand on the 12 V switch.
