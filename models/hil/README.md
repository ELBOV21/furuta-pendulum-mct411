# models/hil

The hardware harness: the same `FurutaController` as the simulation harness, running on the rig's ESP32 between the real sensors and motor.

| File | What it gives |
|---|---|
| `FurutaHardware.slx` | The harness. **Sensors** (encoder and MT6701 drivers, counts to radians) → **Controller** (`FurutaController`, model reference) → **Actuator** (volts to PWM duty and DIR pin). **Commands** (Enable, SwingUp, Law, Theta0Ref) and **Actuator/MotorEnable** are constants to tune in Monitor & Tune; both start at 0, so the motor output is forced to zero. Logs `sensors`, `status`, `u` and `gapUs` (the measured time since the previous step, also passed to the controller as `dt` in SensorBus); displays the angles, the mode, failed reads, the longest step gap and the overruns (steps later than `overrunGapUs` in `params/rigHardware.m`) |
| `buildFurutaHardware.m` | Builds `FurutaHardware.slx` from `params/furutaParams.m` and `params/rigHardware.m`. Run it again after changing them. It also sets the controller models to the ESP32 board: every model in a model-reference hierarchy built for a target must use the same toolchain (in the simulation harness they still run on the PC) |
| `safetyTrip.m` | The software trip in Actuator, between the controller and the driver: clamps the voltage to **MaxVoltage** and cuts it if the arm passes `tripArmLimit`, stays faster than `tripArmSpeed` for `tripSpeedTime`, a sensor read fails, or the voltage stays pinned at MaxVoltage longer than `tripPinnedTime` (`params/rigHardware.m`). The **trip** display gives the reason (1 to 4). It re-arms by itself after `rearmTime` with the arm back inside `rearmArmLimit`, slower than `rearmSpeed` and the controller asking for 0 V (pendulum fallen): lift the pendulum again for the next try, no MotorEnable toggle needed. If the arm stopped past the re-arm limit, push it back by hand. A sensor fault (3) stays until MotorEnable goes to 0, which always cuts the motor. Not the emergency stop of FP-58/FP-60 |
| `countsToAngles.m` | Encoder counts and the MT6701 raw angle to θ0 and θ1 (rad), with the pendulum zero taken from the hanging reading |
| `voltsToPwm.m` | Motor voltage to the PWM duty byte and DIR pin, inverting the measured driver map; `motorEnable` = 0 forces 0 |
| `saveHardwareRun.m` | Saves the latest Monitor & Tune run from the Data Inspector into `data/` as `YYYY-MM-DD_<law>_<test>_runN.mat` (simulation runs made since are skipped). The law comes from Commands/Law, or "none" if the controller stayed Idle; stores the angles, estimated state, voltages, mode, step gaps, health counters, gains, parameters, note and git commit (and whether there were uncommitted changes) |
| `loadHardwareRun.m` | Loads a saved run with the fields of `runScenario`, so `checkRequirements` and the plots work on rig runs unchanged. `Window=[from to]` keeps part of a run |
| `prepareRigBuild.m` | Gets MATLAB ready for a Monitor & Tune build and clears the compiled controller models, so changes in `params/` reach the board |
| `hilSourceFolder.m` | Tells the code generator where the drivers are, wherever the repository is |
| `src/` | C drivers: `pcnt_encoder.c` (arm encoder through the ESP32 pulse counter), `mt6701_i2c.c` (MT6701 over I2C with a 2 ms limit per read, and the step timer). Proven in the rig tests R1 to R4 |

Tests: `tests/tHardwareIO.m` (the conversions).

## Running it

1. Start with the **pendulum hanging still** (its zero is taken at the first sample) and the **arm in the middle of its travel** (its zero is where it stands).
2. In MATLAB: `prepareRigBuild` (or **PREPARE BUILD** on the control panel) — **after any change in `params/`**. The model itself takes care of the rest (`rigSession`, FP-68): when it opens it makes the project root the current folder, sends the build to `rigHardware().buildFolder` and fixes the COM port choice; at every Monitor & Tune build it checks these again and stops with a plain message if `params/` changed since the last PREPARE BUILD. This ends the "File '3' with symbols ... not found" error: it came from a session where this setup was missing (MATLAB restarted, or another current folder). It sets up the build (the build folder must not contain spaces) and clears the compiled controller models, so the build makes them again from the current parameters: they compile their parameters as tunable values, and a changed value alone does not make Simulink rebuild them (a new capture region once never reached the board, FP-62).
3. Open `FurutaHardware.slx`, **Hardware tab → Monitor & Tune**. After `prepareRigBuild` the build takes 2 to 3 minutes.
4. Keep **MotorEnable = 0** until the signs are checked; keep a hand on the 12 V switch (no emergency stop yet).
5. After **Stop**: `saveHardwareRun("<test>", "<what you did>")`. It prints the failed reads, overruns and longest step. Later: `out = loadHardwareRun("<file name>")`, then for example `checkRequirements(out)`.

## First balance (FP-74): the procedure

Motor on. One person at the rig, MATLAB in reach; until the emergency stop exists (FP-58/FP-60), the 12 V switch is the stop: keep a hand near it.

Before: the pendulum hangs still, the arm in the middle of its travel, nothing loose near the arm, `buildtool` passes. In MATLAB, the two setup lines of "Running it", then **Monitor & Tune** with 12 V **off**.

1. Connected, 12 V still off: check the displays (θ1 about 180°, 0 failed reads, mode 0 Idle, trip 0). Lift the pendulum to upright by hand: θ1 reads near 0. Let it hang again.
2. **12 V on.** MotorEnable = 1 (MaxVoltage = 4 V). Enable is still 0, so the controller is Idle: nothing must move.
3. Lift the pendulum to upright and hold it still, θ1 within about 2°. Set **Enable = 1** and **let go at once**: while it is held, the controller pushes against the hand and the trip cuts the motor after 0.5 s with the voltage pinned (trip 4).
4. It balances: leave it 60 s. Then light taps on the pendulum, one at a time, a few seconds apart.
5. To stop: **Enable = 0** (the controller goes Idle and the pendulum falls: catch it), then MotorEnable = 0, then 12 V off. If anything looks wrong, 12 V off first.
6. **Stop**, then `saveHardwareRun("balance", "<what happened>")`.

If it trips: the trip display says why; set MotorEnable = 0, look, then 1 again to retry. If the pendulum falls, the supervisor leaves Stabilize and the voltage goes to 0 by itself (SwingUp stays 0).

## First motor-on try (2026-11-20, FP-74)

Data: `data/2026-11-20_lqr_balance_run1.mat`. MaxVoltage 4 V. The pendulum was lifted with Enable already 1, so the LQR took over near 20° (step 3 of the procedure says: hold it upright first, then Enable). It pushed the arm the way its θ1 reading asked, and the pendulum fell further: the pendulum sign was reversed (see the FP-71 table below). The arm trip (code 1) cut the motor when the arm passed 90°; the controller and the trip otherwise did what they should. Fixed: `encoderSignPendulum` = −1, checked by `armPendulumCoupling` and `tests/tHardwareIO.m`.

## First run (2026-11-20, FP-71)

Monitor & Tune on COM3, motor output forced to zero (MotorEnable = 0, 12 V off). Data: `data/2026-11-20_lqr_motoroff_run1.mat`; numbers and figure from `analysis/hardwareSignCheck.m`.

| Check | Result |
|---|---|
| Link | Connected after the port was set as "Manually Select, COM3" (with "Manually Specify, 3" External mode read the 3 as the symbols file name). 842 s without a drop |
| Sensors | 0 failed reads in 842 s |
| Arm sign | Turned CCW by hand: θ0 0 → +18.4° (as `encoderSignArm` says) |
| Pendulum sign | Held near upright and leaned toward the CCW arm-tip motion: θ1 positive, so `encoderSignPendulum` = +1. **Wrong**: the first motor-on try (FP-74) pushed the wrong way, and `analysis/armPendulumCoupling.m` on this run's arm turns shows the hanging pendulum accelerating against the model's sign (ratio −0.72, model +1.06). Corrected to −1 |
| Supervisor | Idle when hanging, Stabilize near upright with Enable = 1 (34 s in total), gate open |
| Controller sign | (Consistent with the θ1 reading, so it could not see that the reading itself was mirrored.) In Stabilize the LQR voltage follows the lean: correlation +0.90, the same sign in 98 % (θ1 > 3°) and 92 % (θ1 < −3°) of the samples, slope 55 V/rad against −K2 = 46 V/rad |
| Timing | Longest step gap 6.38 ms against Ts = 5 ms. The display holds only the worst gap, so this run cannot say how often; FP-72 counted them: every other step (below) |

## Velocity filter and step timing runs (2026-11-20, FP-72 and FP-107)

Motor output forced to zero, 12 V off. Data: `data/2026-11-20_none_rest_run1.mat` (A), `2026-11-20_none_swing_run1.mat` (B), `2026-11-20_none_gaponly_run1.mat` (C), `2026-11-20_none_swing_run2.mat` (D); analysis in `analysis/velocityFilter.m`.

| Check | Result |
|---|---|
| Sensors at rest | 60 s untouched: both angles read one value throughout, so no sensor noise at rest. 0 failed reads |
| Step timing | The average period is exactly 5.00 ms, but the steps alternate: 6.37 ms, 3.63 ms, 6.37 ms... (about half the steps count as overruns). Every other sample is taken 1.37 ms late. The FP-71 reading of "6.38 ms three times" was the maximum rising three times. It cost the velocity estimate up to ±27 % every other step |
| Cause (run C) | With only `gapUs` logged the steps stay at 4.93 to 5.38 ms, 0 overruns: the logging is the cause. The generated main loop runs External mode's background work (sending the logs over serial) before the model step in each tick, and the target does not let that change. FP-74 needs the full log, so the steps stay uneven |
| Fix (run D) | The harness passes the measured gap as `dt` in SensorBus and the estimate divides by it. The board's estimate equals the offline replay over the measured gaps (to 1e-9 rad/s) |
| Velocity filter | FP-72 kept 15 Hz (with the estimate over Ts, 15 to 20 Hz had the smallest error). With the measured interval the error keeps falling with the cutoff: FP-107 raised it to 30 Hz, half the velocity error and lag of 15 Hz, 70° phase margin |
