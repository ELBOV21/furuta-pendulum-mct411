# Demo video storyboard

The course's demo video: **5 minutes at most**, worth 15 % of the grade. It must show:

- **the working prototype, with the dashboard and the digital twin;**
- **a brief discussion of the controller design and the simulation;**
- **the energy-based swing-up integrated with the hybrid state machine, on the real hardware.**

This plan is built around those three. Each shot gives what is on screen, what is said, and where the material comes from.

## The plan at a glance

| # | Time | Section | Main picture |
|---|---|---|---|
| 1 | 0:00–0:15 | Title | The rig hanging still, then the title |
| 2 | 0:15–0:45 | The problem | Rig close-up and the two angles |
| 3 | 0:45–1:25 | Model and stability | Equations, Simscape animation, the fall from upright |
| 4 | 1:25–2:10 | Three balance controllers | Simulated release from 5°, the three laws overlaid |
| 5 | 2:10–2:40 | The hybrid supervisor | Stateflow chart animating through a simulated swing-up |
| 6 | 2:40–4:00 | **Live on the rig** | Rig and console side by side: swing-up, catch, hold, tap, recovery, STOP |
| 7 | 4:00–4:40 | Results | The comparison table and simulation against experiment |
| 8 | 4:40–5:00 | Close | The rig balancing; the team |

Shot 6 is the longest on purpose: it covers three of the grading points at once.

## Shots

### 1. Title (0:00–0:15)
- **Picture:** the rig, pendulum hanging, from about 45° above. Fade in the title: *Furuta Pendulum: Modelling, Hybrid Control and Real-Time Dashboard*, then the course codes and team name.
- **Say:** nothing, or quiet music.

### 2. The problem (0:15–0:45)
- **Picture:** close-up of the arm turning and the pendulum hanging. Overlay arrows for θ0 (arm) and θ1 (pendulum, 0 upright). Then a hand lifts the pendulum upright and lets go: it falls.
- **Say (about 60 words):** "A motor turns a horizontal arm, and a free pendulum hangs from its tip. The goal is to swing the pendulum up and balance it upright. Upright is unstable: a small lean doubles every 62 milliseconds. One motor controls two angles, so the system is underactuated. We modelled it, designed three balance controllers, and combined them with a swing-up in a hybrid controller."
- **Source:** film it, with 12 V off and the pendulum lifted by hand.

### 3. Model and stability (0:45–1:25)
- **Picture, in order:**
  1. 3 s on the equations from `derivation/deriveFurutaEquations.m`, the grouped form M(q)q̈ + h = Q.
  2. 5 s of the Simscape Mechanics Explorer swinging the CAD pendulum (`fp37-mechanics-explorer.png`, or record it live).
  3. `fp38-fall-from-upright.png`: the analytic and Simscape plants agree within 0.0008°.
  4. `fp41-pole-map.png`, with the +11.17 pole circled.
- **Say (about 85 words):** "We derived the equations with Euler–Lagrange, with the motor model in front, so the input is the voltage the driver gives. Every parameter was identified on our own rig: the motor from speed and stall tests, the arm from step responses, the pendulum from free swings. A second model in Simscape Multibody, built from the CAD and not from our equations, agrees with them to under a thousandth of a degree. Linearised at upright, one pole sits at plus 11 per second: that is the fall the controllers must catch."

### 4. Three balance controllers (1:25–2:10)
- **Picture:** `fp47-pid-disturbance.png`, `fp48-pole-placement-disturbance.png`, `fp49-lqr-disturbance.png`, 4 s each, or one plot with all three overlaid (`out = runScenario("disturbance", Law=...)` for each law). End on the requirements table (8 requirements, all passed).
- **Say (about 95 words):** "All three controllers are designed in discrete time at 5 milliseconds, against the same eight requirements: for example, recover from a 5-degree lean with under 6 volts and under 30 percent overshoot. The PID needs two loops, because a loop on the pendulum alone lets the arm drift away. Pole placement chooses the closed-loop poles, and LQR chooses the costs with Bryson's rule. The arm is non-minimum phase, so all three bring it home slowly. On the nonlinear simulation, with sensor counts, friction and the driver, all three pass every requirement."

### 5. The hybrid supervisor (2:10–2:40)
- **Picture:** the Stateflow chart `FurutaController/Supervisor/ModeLogic`, animating as a simulated swing-up runs. Open the chart, run `out = runScenario("swingUp")` with the model visible, and screen-record. Active states highlight: Idle, then SwingUp, then Stabilize.
- **Say (about 60 words):** "A Stateflow supervisor decides which law drives the motor. From hanging, the energy swing-up pumps the pendulum by accelerating the arm against its swing. When the pendulum is near upright and slow, it hands over to the balance law. If it falls past 30 degrees it swings up again. A Recover mode brings a runaway arm back, and SafeStop latches the motor off."

### 6. Live on the rig (2:40–4:00), the core of the video
- **Picture:** **split screen.** Left: phone video of the rig. Right: screen recording of the rig console with **VIEW = Twin only**, mode badge, plots and the 3D twin. Run this sequence once and cut it together:

| Time | On the rig | On the console |
|---|---|---|
| 2:40 | Pendulum hanging, then MOTOR, ENABLE and SWING-UP on | Mode: IDLE, then SWINGUP |
| 2:45 | The arm pumps, and the pendulum swings higher | The pendulum plot grows; the twin swings with it |
| 2:52 | The catch | Mode: STABILIZE, green |
| 2:55–3:15 | Balancing | Plots settle; the twin upright |
| 3:15 | A light tap on the pendulum | The pendulum plot jumps and recovers |
| 3:25 | A hard tap: it falls | STABILIZE, then SWINGUP, then STABILIZE again by itself |
| 3:40 | Optional, only if it worked in rehearsal: change LAW in the console while balancing (not tested on the rig yet) | The law changes; the pendulum stays up |
| 3:50 | Press STOP | All switches off; the arm stops |

- **Say (about 110 words), over the action:** "Now the same controller on the hardware. The model runs on an ESP32 board, built from Simulink: the Stateflow chart, the three laws and the safety trips. The PC runs our console: the switches, live plots of both angles and the motor voltage, the current mode, and a 3D twin driven by the same sensor signals. The swing-up pumps the pendulum, and the supervisor catches it. The twin follows the rig. A tap, and it recovers. A hard knock, and the supervisor falls back to the swing-up and catches it again, with no one touching the console. STOP switches everything off at once."
- **Source:** see "Recording the rig shot" below. This shot needs the most care.

### 7. Results (4:00–4:40)
- **Picture:** the hold and handover rows of `fp91-comparison.md` as a slide, then `fp92-ladder.png`.
- **Say (about 85 words):** "On the rig, all three laws catch every swing-up, in under a second at the median. The rig is not the simulation: it chatters at 11 hertz with about 3 degrees of pendulum motion, where the model is calm. Adding the effects one at a time shows why. Friction, the sensor counts and the driver change little. The gearbox play, which lets the arm lag behind the motor's encoder, brings the model to the rig's chatter, voltage and frequency."
- **Update this shot** after the same-day runs are in. If the observer comparison holds up, add one sentence: "A Kalman observer cut the voltage from about 7 to 1 volt on the rig."

### 8. Close (4:40–5:00)
- **Picture:** the rig balancing, slowly zooming out. Then a card with the team members and the repository link.
- **Say (about 25 words):** "Modelled, designed, simulated and run on real hardware, with the same controller everywhere. Thank you."

## Recording the rig shot

1. **Rehearse it once without recording.** Note where the arm goes, so the phone frames it.
2. **Phone:** on a tripod, 1080p at 30 or 60 fps, landscape, at the height of the arm, about 60 cm away. Light from the front, not from behind.
3. **Screen:** record the console window. The Windows Game Bar works: Win+Alt+R starts and stops. Close everything else, to keep MATLAB's load low.
4. **Sync:** clap once in front of the phone, with the console visible on the screen. Align the clap in the editor.
5. **Console:** VIEW = **Twin only**. If the stalls line turns orange, the twin is making MATLAB stall: switch VIEW off, film the twin from a **replay** of the same run afterwards (`rigConsole(Replay="<that run>.mat")`), and **label it "replay" on screen**. The rubric asks for the twin running live with the rig, so try live first.
6. **RECORD** in the console during the take, so the run is also saved as data.
7. **Safety:** someone at the 12 V switch, out of the frame. Nobody's hand near the arm while the motor is on, except for the taps.
8. **Before filming:** do the rig checklist (`docs/rig-checklist.md`), and let the pendulum hang still when the board starts, so its zero is right.

## Editing

- **Length:** stay under 5:00. The narration above is about 520 words, about 4 minutes at normal speed, which leaves room for pauses and the action.
- **Captions:** add them for the key numbers (+11.17 1/s, 5 ms, 8 requirements, 11 Hz) and for each mode change in shot 6.
- **Shot 6:** cut out dead time between attempts, but do not speed up the rig footage. Viewers should see it at real speed.
- **Format:** export at 1080p, MP4 (H.264). Check the sound level on a laptop speaker.
- **Before submitting:** check the length, check that the twin is visible with the rig in shot 6, and check that the swing-up and the catch are both on screen.

## Checklist against the grading item

- [ ] Working prototype shown (shot 6)
- [ ] Dashboard shown, with θ0, θ1, u and the mode (shot 6)
- [ ] Digital twin moving with the rig (shot 6)
- [ ] Controller design discussed (shot 4)
- [ ] Simulation discussed (shots 3–5, 7)
- [ ] Energy swing-up with the hybrid state machine, on hardware (shots 5 and 6)
- [ ] Under 5 minutes
