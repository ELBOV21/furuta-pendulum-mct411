# Control requirements

The targets every balancing controller (PID, pole placement, LQR) is designed and judged against (FP-44). The numbers live in [params/controlRequirements.m](../params/controlRequirements.m); the sample time is `P.Ts` in [params/furutaParams.m](../params/furutaParams.m). This page gives the reasoning.

**Status: proposed 2026-11-14**, from the open-loop analysis (FP-42, FP-43) and the rig limits. To be agreed by roles C and D before the controller designs are final. If a number changes, change it in both places.

The course spec (sections 4.3 and 4.7) names the metrics but gives no values, so the team sets them here.

## What limits the design

| Fact | Value | Source |
|---|---|---|
| Unstable upright pole | +11.2 1/s: a lean grows by e every 90 ms, doubles every 62 ms | `analysis/stabilityAnalysis.m` |
| Zero of the arm | +11.15 1/s: the arm is non-minimum phase, so arm position control must be slow | `analysis/controllabilityObservability.m` |
| Supply | 12.1 V at the motor at duty 1 | `P.Vmax` |
| Arm travel | the cable allows ±180°; the rig software trips at ±150° | rig test, `hardware/wiring.md` |
| ESP32 loop | 5 ms with both sensors and the motor, worst gap 5.01 ms | rig test R3 |
| Sensor resolution | arm 0.146° per count, pendulum 0.022° per count | `P.countsArm`, `P.countsPendulum` |
| Linear model | follows the nonlinear plant within 5 % until about 80° | `analysis/stabilityAnalysis.m` |

## Requirements

| Requirement | Value | Why |
|---|---|---|
| Sample time `Ts` | **5 ms** | 18 samples per e-folding time of the falling mode (rule of thumb: at least 10). The ESP32 already holds 5 ms |
| Standard disturbance | release from **θ1 = 5°**, at rest, arm at 0 | Repeatable in simulation and on the rig (hold the pendulum against a 5° gauge and let go), and well inside the linear range |
| Largest \|θ1\| after release | **≤ 8°** | 5° start plus margin for the arm moving the wrong way first |
| θ1 settling time (into ±1°) | **≤ 1.5 s** | Closed-loop poles a few times faster than the 90 ms falling mode |
| θ1 overshoot past 0 | **≤ 30 %** of the initial tilt | |
| Largest \|θ0\| | **≤ 60°** | Far from the 150° trip and the cable limit |
| Arm return (into ±5°) | **≤ 4 s** | Slow on purpose: the arm zero at +11.15 1/s limits how fast the arm can be positioned |
| Largest \|u\| | **≤ 6 V** | Half the supply: headroom for model error and bigger disturbances |
| θ1 while balancing | **≤ 0.5° rms** | Above the sensor resolution, allows small friction limit cycles |
| θ0 drift while balancing | **≤ 5°** | |
| Capture region (swing-up → balance) | **\|θ1\| ≤ 20° and \|θ̇1\| ≤ 3 rad/s** | Inside the range where the linear model holds. Confirm with the LQR: it must recover from every state in the region without exceeding the voltage limit |

## How each controller is tested

1. Simulate the standard disturbance on the nonlinear plant (`FurutaPlantAnalytic`, with the harness effects of FP-46: sampling, encoder quantisation, velocity filter, saturation, dead band) and check every row above.
2. Repeat on the rig at least twice (spec section 4.7).
3. Report the metrics of section 4.7 in one comparison table: settling time, rise time, overshoot, peak time, steady-state error, IAE/ISE/ITAE, peak and rms u.

## Open points

- The pendulum friction was measured on 2026-11-18 (free swings with the new 609ZZ bearing, FP-61): `b1` = 6.4e-5 N·m·s/rad, 1.3 times the old estimate, plus a dry friction `Tc1` = 4.5e-5 N·m. The earlier worry about 30 times the estimate (unstable pole down to 4.1 1/s) no longer applies; the dry friction is in the analytic plant's stick-slip model, so the harness tests include it.
- The capture region was a first guess until the LQR existed. Measured with the LQR of FP-49 (`analysis/lqrDesign.m`): it recovers from 15° moving away at up to 2.25 rad/s, from 20° only up to 1.0 rad/s, and not from 25°, every edge set by the 10 V gate. 20° and 3 rad/s is not reachable; **proposed: |θ1| ≤ 15° and |θ̇1| ≤ 1.5 rad/s**, to be agreed with FP-44 and FP-65. The supervisor needs hysteresis so that it does not give up at the edge (FP-66).
