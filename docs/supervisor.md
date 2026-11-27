# Supervisor

The supervisor decides which law drives the motor: none, the swing-up, a balance law, or the Recover law that brings a runaway arm back. It is the Stateflow chart `FurutaController/Supervisor/ModeLogic`, built from [models/supervisor/buildSupervisorChart.m](../models/supervisor/buildSupervisorChart.m) (edit that file, not the chart). Its inputs are the estimated state `xHat = [θ0, θ1, θ̇0, θ̇1]` and the commands `enable` and `swingUp`; its output is the mode (`ControlMode`). The numbers are in [params/controlRequirements.m](../params/controlRequirements.m) (`R`) and [params/furutaParams.m](../params/furutaParams.m) (`P`).

[tests/tSupervisor.m](../tests/tSupervisor.m) tests every transition (FP-67).

## States

| State | Mode output | Motor |
|---|---|---|
| Idle | Idle (0) | off: not enabled |
| Enabled / Waiting | Idle (0) | off: enabled, but hanging and the swing-up not allowed |
| Enabled / SwingUp | SwingUp (1) | energy-pumping swing-up |
| Enabled / Stabilize | Stabilize (2) | the selected balance law (LQR, pole placement or PID) |
| Enabled / Recover | Recover (4) | brake the arm and bring it back to the middle |
| SafeStop | SafeStop (3) | off, latched until disabled |

## Guards

| Guard | True when | Numbers |
|---|---|---|
| `pastArmLimit` | \|θ0\| > `P.theta0Limit` | 150° |
| `inCapture` | \|θ1\| ≤ `R.captureTheta1`, the pendulum slower than `R.captureDtheta1` (or moving toward upright and slower than `R.captureDtheta1Toward`), \|θ0\| ≤ `R.captureTheta0` and \|θ̇0\| ≤ `R.captureDtheta0` | 20°, 3 rad/s (5 toward), 40°, 6.5 rad/s |
| `fallen` | \|θ1\| > `R.fallTheta1`, whatever the speed | 30° |
| `headingPastLimit` | \|θ0\| > `R.recoverTheta0`, or the arm would stop past it if braked now at `R.recoverBrake`: \|θ0 + θ̇0\|θ̇0\|/(2·brake)\| > `R.recoverTheta0` | 100°, 60 rad/s² |
| `armCentred` | \|θ0\| ≤ `R.recoverDoneTheta0` and \|θ̇0\| ≤ `R.recoverDoneDtheta0` | 10°, 0.5 rad/s |

## Transitions and their tests

The number in brackets is the order in which a state's outgoing transitions are checked; the first true one is taken. The outer transitions of Enabled (S6, S7) are checked before the ones inside it, so disabling and the arm limit win over everything else.

| ID | From → to | Guard | Test |
|---|---|---|---|
| S1 | first step → SafeStop | `enable && pastArmLimit` [1] | `firstStepEnabledPastArmLimitIsSafeStop` |
| S2 | first step → Enabled | `enable` [2], then E1–E3 | `entryInCaptureIsStabilize`, `entryWithSwingUpIsSwingUp`, `entryOtherwiseIsWaiting` |
| S3 | first step → Idle | otherwise [3] | `firstStepDisabledIsIdle` |
| S4 | Idle → SafeStop | `enable && pastArmLimit` [1] | `idleToSafeStopWhenEnabledPastArmLimit` |
| S5 | Idle → Enabled | `enable` [2] | `idleToEnabledOnEnable` |
| S6 | Enabled (any) → Idle | `~enable` [1] | `disablingLeavesEveryEnabledModeForIdle` (×4: from Waiting, SwingUp, Stabilize, Recover) |
| S7 | Enabled (any) → SafeStop | `pastArmLimit` [2] | `armLimitLeavesEveryEnabledModeForSafeStop` (×4) |
| S8 | SafeStop → Idle | `~enable` (latched otherwise) | `safeStopLatchesUntilDisabled` |
| E1 | entering Enabled → Stabilize | `inCapture` [1] | `entryInCaptureIsStabilize`, `entryCaptureWinsOverSwingUp` |
| E2 | entering Enabled → SwingUp | `swingUp` [2] | `entryWithSwingUpIsSwingUp` |
| E3 | entering Enabled → Waiting | otherwise [3] | `entryOtherwiseIsWaiting` |
| T1 | Waiting → Stabilize | `inCapture` [1] | `waitingToStabilizeOnCapture` |
| T2 | Waiting → SwingUp | `swingUp` [2] | `waitingToSwingUpWhenAllowed` |
| T3 | SwingUp → Recover | `headingPastLimit` [1] | `swingUpToRecoverWhenHeadingPastLimit` |
| T4 | SwingUp → Stabilize | `inCapture` [2] | `swingUpToStabilizeOnCapture` |
| T5 | SwingUp → Waiting | `~swingUp` [3] | `swingUpToWaitingWhenSwingUpOff` |
| T6 | Stabilize → Recover | `headingPastLimit` [1] | `stabilizeToRecoverWhenHeadingPastLimit` |
| T7 | Stabilize → SwingUp | `fallen` [2], then `swingUp` | `stabilizeFallsToSwingUp` |
| T8 | Stabilize → Waiting | `fallen` [2], otherwise | `stabilizeFallsToWaiting` |
| T9 | Recover → SwingUp | `armCentred` [1], then `swingUp` | `recoverToSwingUpWhenCentred` |
| T10 | Recover → Waiting | `armCentred` [1], otherwise | `recoverToWaitingWhenCentred` |

### Guard edges and priorities

| What | Test |
|---|---|
| each capture condition, broken alone just past its threshold, blocks the hand-over (×5) | `captureNeedsEveryCondition` |
| a pendulum between 3 and 5 rad/s is caught only when moving toward upright | `captureAcceptsAFasterPendulumMovingTowardUpright` |
| Recover looks at where the arm would stop, not at its angle alone | `recoverLooksAtWhereTheArmWouldStop` |
| Recover ends only with the arm both centred and still | `recoverHoldsUntilTheArmIsCentredAndStill` |
| once balancing, leaving the capture region is not a fall; only 30° is (hysteresis) | `stabilizeHoldsUntilTheFallAngle` |
| the arm limit (outer) wins over Recover (inner) | `armLimitWinsOverRecover` |
| disabling wins over a capture | `disablingWinsOverCapture` |

### Noise at the boundaries

Each test holds the reading around one threshold with random noise (fixed seed) and requires exactly one switch, no chatter:

| Boundary | Noise | Test |
|---|---|---|
| capture angle (SwingUp → Stabilize) | θ1 ±2°, θ̇1 ±0.5 rad/s | `noiseAtTheCaptureEdgeSwitchesOnce` |
| fall angle (Stabilize → SwingUp) | θ1 ±2°, θ̇1 ±0.5 rad/s | `noiseAtTheFallEdgeSwitchesOnce` |
| Recover trigger (SwingUp → Recover) | θ̇0 ±10 % | `noiseAtTheRecoverEdgeSwitchesOnce` |

No chatter comes from the design, not from a filter: the way back from each mode needs a different and stricter condition (capture at 20°, fall only at 30°; Recover starts on the predicted stop point, ends only when centred and still).

## Closed-loop sequence

`fullSequenceWithPushes` (one run per balance law) runs the controller on the analytic plant from hanging, with the swing-up allowed, and pushes the plant (`runScenario` option `Push`, [models/plant/pushTorque.m](../models/plant/pushTorque.m)):

| Time | Push | Expected |
|---|---|---|
| 0 s | — | SwingUp, then a catch (Stabilize) |
| 5 s | pendulum 0.02 N·m for 50 ms | fall (SwingUp within 0.5 s), then a catch again before 12 s |
| 12 s | arm 4 N·m for 60 ms | Recover within 0.3 s; the arm stays inside 150° (it peaks at 93–139°); back to SwingUp |
| 16 s | arm 6 N·m for 0.1 s | SafeStop, latched to the end, 0 V |

It passes with the designed gains and with the gentler rig gains (FP-62).

## The swing-up stall near upright (FP-67, FP-68)

Found while building the closed-loop test. After a fall or a Recover, the swing-up sometimes settles into a cycle: the pendulum turns back about 10° short of upright, on alternate sides, while the arm swings ±30° and passes those moments at about 6 rad/s, moving outward. The catch rule refuses every one of them, rightly: a catch with the arm moving out at 49° ran to the trip on the rig (FP-66). The energy dips to −0.44 and comes back each cycle. About one restart in four stalls like this in simulation, whichever balance law is selected (it happens in SwingUp).

- FP-67 raised `R.captureDtheta0` from 3 to 4 rad/s: the first pass after a fall is often at 3.1 rad/s. That did not remove the cycle.
- FP-68 found the same cycle on the rig's setup (backlash plant, rig gains, 11 V): the pendulum arrives 6–9° from upright and nearly still, every pass, with the arm at 32–38° and 5–6 rad/s. With 30° / 4 rad/s half of 10 swing-ups from hanging were never caught. The arm limits of the catch are now **40° and 6.5 rad/s**; those catches all held, and Recover brakes one that still runs out.
- With 4° of gear play the pumping at 90 rad/s² left the energy below −0.25: the pendulum never got near upright. `aPump` is now **120 rad/s²**.
- Together: 19 of 20 swing-ups from hanging caught within 10 s on the backlash plant (2–4° of play, pendulum offset −1.4 to +0.4°, start swing up to ±6°), all held, the arm at most 100°. The one miss spun over the top with the arm parked at −50°.
- The proof is on the rig: `analysis/swingUpAttempts.m` counts the attempts of a saved run. Run R (2026-11-22, before FP-66) scored 20 of 30 (67 %).
