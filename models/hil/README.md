# models/hil

The hardware harness: the same `FurutaController` as the simulation harness, running on the rig's ESP32 between the real sensors and motor.

| File | What it gives |
|---|---|
| `FurutaHardware.slx` | The harness, run by the board on its own (FP-80). **Sensors** (encoder and MT6701 drivers, counts to radians) → **Controller** (`FurutaController`, model reference) → **Actuator** (safety trip, volts to PWM duty and DIR pin). **Link In** reads the PC's commands (MOTOR, ENABLE, SWING-UP, law, MAX VOLTAGE, arm target) with the heartbeat rule; **Link Out** sends one telemetry frame per step. No External mode |
| `buildFurutaHardware.m` | Builds `FurutaHardware.slx` from `params/furutaParams.m` and `params/rigHardware.m`. Run it again after changing them. It also sets the controller models to the ESP32 board: every model in a model-reference hierarchy built for a target must use the same toolchain (in the simulation harness they still run on the PC) |
| `safetyTrip.m` | The software trip in Actuator, between the controller and the driver: clamps the voltage to **MaxVoltage** and cuts it if the arm passes `tripArmLimit`, stays faster than `tripArmSpeed` for `tripSpeedTime`, the pendulum sensor misses 3 reads in a row or more than 5 in a second (fewer are ridden through with the last good angle, `pendulumReading.m`), or the voltage stays pinned at MaxVoltage longer than `tripPinnedTime` (`params/rigHardware.m`). The **trip** display gives the reason (1 to 4). It re-arms by itself after `rearmTime` with the arm back inside `rearmArmLimit`, slower than `rearmSpeed` and the controller asking for at most `rearmVoltage` (7 V): lift the pendulum again for the next try, no MotorEnable toggle needed. If the arm stopped past the re-arm limit, push it back by hand. A sensor fault (3) stays until MotorEnable goes to 0, which always cuts the motor. Not the emergency stop of FP-58/FP-60 |
| `countsToAngles.m` | Encoder counts and the MT6701 raw angle to θ0 and θ1 (rad), with the pendulum zero taken from the hanging reading |
| `voltsToPwm.m` | Motor voltage to the PWM duty byte and DIR pin, inverting the measured driver map; `motorEnable` = 0 forces 0 |
| `saveHardwareRun.m` | Saves a run into `data/` as `YYYY-MM-DD_<law>_<test>_runN.mat`: one recorded by the rig console (`Run=`), or the latest Monitor & Tune run in the Data Inspector (older runs). The law is the one used most, or "none" if the controller stayed Idle; stores the angles, estimated state, voltages, mode, step gaps, health counters, gains, parameters, note and git commit (and whether there were uncommitted changes) |
| `loadHardwareRun.m` | Loads a saved run with the fields of `runScenario`, so `checkRequirements` and the plots work on rig runs unchanged. `Window=[from to]` keeps part of a run |
| `rigBuild.m` | `rigBuild` builds the model and loads it onto the board in one go (after `prepareRigBuild`) |
| `prepareRigBuild.m` | Gets MATLAB ready for a build and clears the compiled controller models, so changes in `params/` reach the board |
| `rigSession.m` | Run by the model when it loads: build folder, current folder, COM port choice |
| `rigConsole.m` | **The window to run the rig**: STOP, MOTOR, ENABLE, SWING-UP, law, MAX VOLTAGE, arm target, live plots, link health, RECORD |
| `RigLink.m` | The PC end of the link: starts `rigBridge.ps1` and talks to it over TCP, sends the commands every 0.1 s (the heartbeat), decodes the telemetry, records runs (with the missed and repeated sensor reads at each step) |
| `rigBridge.ps1` | Holds the serial port in its own process, so MATLAB cannot hang in the serial driver. While MATLAB is held up it repeats MATLAB's last command, for up to 1 s (FP-83) |
| `rigBridgeHoldTest.m` | Checks on the board, with everything off, that the bridge holds the heartbeat through a MATLAB stall |
| `pendulumReading.m` | Keeps the last good pendulum angle when a read fails or jumps impossibly (FP-74) |
| `rigReplayTransport.m` | Plays a saved run through the console as if the board sent it (`rigConsole(Replay=...)`) |
| `rigLinkFormat.m`, `rigCrc16.m`, `rigCrc16Rows.m` | The frame format and its CRC-16 (bit-by-bit on the board, table-driven and vectorised on the PC) |
| `rigTelemetryPack.m`, `rigCommandParse.m`, `rigLinkWatchdog.m` | The board's side, in its Link blocks: pack a telemetry frame; decode command frames; the heartbeat rule |
| `rigTelemetryParse.m`, `rigCommandPack.m` | The PC's side |
| `rigAuto.m`, `rigAutoRun.m` | The hands-free tests of `docs/test-protocol.md` (catch, hold, arm target step, swing-ups), each saved as a run; `rigAutoRun` runs a list of them from a timer and logs to `tempdir/rigAuto.log`. Someone stays at the rig, hand near the 12 V switch |
| `rigLinkProbe.ps1` | Checks the link without MATLAB (PowerShell): frames per second, lost and bad frames, step timing |
| `hilSourceFolder.m` | Tells the code generator where the drivers are, wherever the repository is |
| `src/` | C drivers: `pcnt_encoder.c` (arm encoder through the ESP32 pulse counter), `mt6701_i2c.c` (MT6701 over I2C with a 2 ms limit per read, up to two retries in the same step, and the step timer), `rig_link.c` (the serial link on UART0, sent in the background). Proven in the rig tests R1 to R4 and the link test of FP-80 |

Tests: `tests/tHardwareIO.m` (the conversions), `tests/tRigLink.m` (frames, parsers, the heartbeat rule, the PC session against a simulated board), `tests/tSafetyTrip.m` (every trip, including the missed reads).

## Running it (FP-80: no Monitor & Tune)

1. **12 V off.** The pendulum hangs still (its zero is taken at the first sample), the arm in the middle of its travel (its zero is where it stands).
2. **Build and load** (only after a change in `params/` or the model): `rigBuild`. The board gets the rig values of `params/rigGains.m`, not the simulation design (see `params/README.md`). Close the rig console first: the download needs the port. 3 to 10 minutes.
3. **`rigConsole`**, then **CONNECT**. Every switch starts OFF. Check: Mode Idle, frames counting, lost 0, bad 0.
4. **12 V on.** Choose the law and MAX VOLTAGE, then MOTOR on, ENABLE on (and SWING-UP for a swing-up). **STOP** switches all three off at once. Keep a hand on the 12 V switch: it is still the emergency stop.
5. **RECORD** to start a run; press it again to save it into `data/`. Later: `out = loadHardwareRun("<file name>")`, `checkRequirements(out)`, `swingUpAttempts(out)`.

**The heartbeat:** the console sends a command every 0.1 s. If MATLAB is held up, the bridge repeats its last command for up to 1 s. If the board hears nothing for 0.5 s (cable out, bridge gone, or MATLAB frozen or closed for over 1 s) it switches MOTOR, ENABLE and SWING-UP off by itself and keeps them off until it receives them off; the console then switches its own controls off and says so. Never kill MATLAB while the link is open: Windows can leave the port stuck until the cable is unplugged.

**The link (2026-11-27):** 117971 frames in 590 s, none lost or bad, every step within 5.02 ms (External mode alternated 3.6 / 6.4 ms). MATLAB with the console open: about a quarter of one core.

## First balance (FP-74): the procedure

*History: this was done with Monitor & Tune, before FP-80. Run the rig with the console now ("Running it" above); the steps carry over: the switches are in the console.*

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
