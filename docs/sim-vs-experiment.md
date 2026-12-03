# Simulation against experiment (FP-92)

How far the simulation is from the rig, and which effect causes each difference. The numbers come from [analysis/simVsExperiment.m](../analysis/simVsExperiment.m), which writes `docs/report/tables/fp92-*.csv` and `docs/report/figures/fp92-*.png`. Running it from an empty cache takes about 10 minutes.

**What is compared:**
- **Rig:** the hold and arm-step runs of 2026-11-28, with the rig's gains (`params/rigGains.m`) and the velocity filter.
- **Model:** the analytic plant in `FurutaSimHarness`, with the same gains, the same start and the same test.

All statistics are taken on an even 5 ms time grid; see section 5.

## 1. Open loop: the model of the mechanism

Before any controller, the model reproduces the rig's mechanics:

| Check | Model against rig |
|---|---|
| Pendulum free swing (runs 6–8 of 2026-11-18) | Period fitted to 1.6 % (spread of β over the three runs); the decay from the fitted bearing friction |
| Arm voltage steps (6 runs of 2026-11-01) | 0.82° rms between the measured and simulated arm angle |
| Analytic plant against Simscape Multibody | Within 0.0008° (tests A–F of `openLoopValidation.m`) |

So the large differences below appear only once the loop is closed. They come from effects the design model left out, not from wrong masses or inertias.

## 2. Holding upright: the gap closed one effect at a time

Pole placement, 30 s of holding after a 2° start. Each row adds one effect to the row above. PID and LQR give the same picture (`fp92-hold-ladder.csv`).

| Model | Pendulum spread (std) | Voltage (rms) | Time at 10 V | Chatter | Arm range |
|---|---|---|---|---|---|
| **Rig, 28 Nov (2 runs)** | **2.9°** | **7.3 V** | **31 %** | **11.3 Hz** | **−26° to 40°** |
| A ideal | 0.25° | 0.24 V | 0 % | none | ±2° |
| B + arm stick-slip friction | 0.77° | 0.95 V | 0 % | none | ±18° |
| C + encoder counts | 0.81° | 1.0 V | 0 % | none | −20° to 18° |
| D + driver (supply limit, 0.12 V loss) | 0.85° | 1.2 V | 0 % | none | ±22° |
| E + pendulum zero error (−0.66°) | 0.86° | 1.2 V | 0 % | none | −21° to 28° |
| **F + gear play 4°** | **2.1°** | **6.6 V** | **20 %** | **11.7 Hz** | **−6° to 10°** |

![Ladder](report/figures/fp92-ladder.png)

![Pendulum traces](report/figures/fp92-hold.png)

**How much play:** the amplitude grows with the play.

| Play | Spread | Voltage | Time at 10 V | Chatter |
|---|---|---|---|---|
| 0° | 0.86° | 1.2 V | 0 % | none |
| 2° | 1.0° | 3.6 V | 0 % | 11.7 Hz |
| 3° | 1.6° | 5.5 V | 1 % | 11.7 Hz |
| 4° | 2.1° | 6.6 V | 19 % | 11.7 Hz |
| **5°** | **2.5°** | **7.3 V** | **33 %** | **11.1 Hz** |
| 6° | 3.5° | 7.3 V | 34 % | 10.4 Hz |

**5° fits the rig best:** voltage, time at the limit and frequency all match, and the spread is a little low. The play measured by hand was "about 2°" (`furutaParams.m`); the closed-loop fit says 4–5°. Turning the arm by hand only feels the play at the arm, so the two need not agree.

## 3. Arm step of 20°

| Source | Overshoot past the target | Slow arm swing |
|---|---|---|
| **Rig, 9 runs** | **16–55°** | **0.15–0.8 Hz, mostly 0.3–0.6** |
| Model, no play | 21–25° | 0.15 Hz |
| Model, 4° play | 6–8° | 0.15–0.44 Hz |
| Model, 4° play and +1.2° zero error | 0–4° | 0.15 Hz |
| Model, also ¼ of the gear contact damping | 41–54° | 0.49–0.63 Hz |

![Step](report/figures/fp92-step.png)

- **Nominal gear damping:** the model is **too sluggish**. The arm creeps toward the target and is still short of it after 10 s.
- **¼ of the damping:** the model is **too oscillatory**. It swings ±60° against the rig's ±45°.
- **The rig is between the two.** In each, the arm moves by sliding through the play rather than being held by it.

## 4. Each difference and its cause

| Difference (rig against the design model) | Cause | Shown by |
|---|---|---|
| Pendulum chatters at 2.9° instead of 0.25° | **Gear play.** The arm encoder is on the motor, so the controller acts on the motor angle while the arm lags inside the play. That delay makes a limit cycle | Ladder row F; the play sweep |
| Chatter at 10.5–11.3 Hz | Gear play: the model with 4–5° gives 11.1–11.7 Hz | Play sweep; `fp92-hold.png` |
| Voltage 7.3 V rms and 29–36 % of the time at the 10 V limit, instead of 0.24 V | Gear play: the controller chases the limit cycle | Ladder; 5° gives 7.3 V and 33 % |
| A slow arm limit cycle of ±18–20° with no play in the model | **Arm stick-slip friction** (breakaway near 1.9 V): the arm sticks until the voltage breaks it free | Ladder row B |
| Encoder counts | **Negligible** in the hold (0.77° to 0.81°) | Ladder row C |
| Driver loss and supply limit | **Small**: +0.2 V rms | Ladder row D |
| Pendulum reads 0.6–1.1° off zero while balanced | **Zero error** of the pendulum sensor, set at power-up. It shifts the mean reading and the arm's resting angle, not the spread | Ladder row E (the mean follows) |
| Arm wanders between −32° and +67° while holding (all three laws); the model with play stays within ±10° | **Partly explained.** ¼ of the gear contact damping gives ±46–50°, but then the chatter is 19 Hz and 3.3°. The real gear contact is not a simple spring and damper | `fp92-gear.csv`, damping rows |
| Arm step overshoots 16–55° and swings at 0.3–0.6 Hz | **Partly explained** by the same low contact damping (41–54°, 0.5–0.6 Hz), with the swing too large | Section 3 |
| With the state observer (30 Nov), 0.9–1.0 V and 0.4–0.6° on the rig, against 1.9 V and 2.1° in the model | **Not tested.** On the rig the pendulum often rests, held by its bearing friction near upright; the model's bearing friction may be too weak to hold it | `hold0bs` run; FP-108 |

The ticket asks for friction, quantisation and delay to be added one at a time:
- **Friction** is row B.
- **Quantisation** is row C.
- **Delay** is the gear play, row F. It is the effect that closes the gap.

## 5. A measurement pitfall found on the way

The time at the voltage limit (`metrics.saturation`) had the same flaw and is now weighted by time too: the FP-91 "sim rig" rows went from 57–59 % to 20–23 %.


The solver takes many short steps during the chatter and few elsewhere. A plain average over its samples therefore overweights the chatter. On the even grid, the 4° model's spread is 2.1°, not 2.8° as first computed.

`analysis/+metrics/steadyStateError.m` (used by the FP-91 benchmark) averaged the same way. It is now weighted by time, and the FP-91 table was rebuilt. Rig runs are evenly sampled, so their numbers do not change.

## 6. Limits

- **FP-108's observer table** (`fp108-observer.csv`) averages the pendulum over the solver's samples in the same way, for both the filter and the observer. The two are comparable with each other, but not with the numbers here.

- **One rig day:** the rig numbers are from 28 November; the same day's runs are compared with each other.
- **Contact model:** a single spring-damper with a dead zone. It cannot match both the chatter and the arm's slow motion.
- **Sensor lag:** the model has no lag on the pendulum sensor. The MT6701 filters internally, and that lag was not measured.
- **Arm friction:** fitted on the bench without the chatter. While chattering, the arm may behave differently.
