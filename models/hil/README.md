# models/hil

The hardware harness: the same `FurutaController` as the simulation harness, running on the rig's ESP32 between the real sensors and motor.

| File | What it gives |
|---|---|
| `FurutaHardware.slx` | The harness. **Sensors** (encoder and MT6701 drivers, counts to radians) → **Controller** (`FurutaController`, model reference) → **Actuator** (volts to PWM duty and DIR pin). **Commands** (Enable, SwingUp, Law, Theta0Ref) and **Actuator/MotorEnable** are constants to tune in Monitor & Tune; both start at 0, so the motor output is forced to zero. Logs `sensors`, `status`, `u` and `gapUs` (the measured time since the previous step, also passed to the controller as `dt` in SensorBus); displays the angles, the mode, failed reads, the longest step gap and the overruns (steps later than `overrunGapUs` in `params/rigHardware.m`) |
| `buildFurutaHardware.m` | Builds `FurutaHardware.slx` from `params/furutaParams.m` and `params/rigHardware.m`. Run it again after changing them. It also sets the controller models to the ESP32 board: every model in a model-reference hierarchy built for a target must use the same toolchain (in the simulation harness they still run on the PC) |
| `countsToAngles.m` | Encoder counts and the MT6701 raw angle to θ0 and θ1 (rad), with the pendulum zero taken from the hanging reading |
| `voltsToPwm.m` | Motor voltage to the PWM duty byte and DIR pin, inverting the measured driver map; `motorEnable` = 0 forces 0 |
| `saveHardwareRun.m` | Saves the latest Monitor & Tune run from the Data Inspector into `data/` as `YYYY-MM-DD_<law>_<test>_runN.mat` (simulation runs made since are skipped). The law comes from Commands/Law, or "none" if the controller stayed Idle; stores the angles, estimated state, voltages, mode, step gaps, health counters, gains, parameters, note and git commit (and whether there were uncommitted changes) |
| `loadHardwareRun.m` | Loads a saved run with the fields of `runScenario`, so `checkRequirements` and the plots work on rig runs unchanged. `Window=[from to]` keeps part of a run |
| `hilSourceFolder.m` | Tells the code generator where the drivers are, wherever the repository is |
| `src/` | C drivers: `pcnt_encoder.c` (arm encoder through the ESP32 pulse counter), `mt6701_i2c.c` (MT6701 over I2C with a 2 ms limit per read, and the step timer). Proven in the rig tests R1 to R4 |

Tests: `tests/tHardwareIO.m` (the conversions).

## Running it

1. Start with the **pendulum hanging still** (its zero is taken at the first sample) and the **arm in the middle of its travel** (its zero is where it stands).
2. In MATLAB, once per session: `setenv("NoDefaultCurrentDirectoryInExePath", "")` and `Simulink.fileGenControl("set", CacheFolder=rigHardware().buildFolder, CodeGenFolder=rigHardware().buildFolder, createDir=true)`. The build fails without the first on this PC, and the build folder must not contain spaces.
3. Open `FurutaHardware.slx`, **Hardware tab → Monitor & Tune**. The first build takes a few minutes.
4. Keep **MotorEnable = 0** until the signs are checked; keep a hand on the 12 V switch (no emergency stop yet).
5. After **Stop**: `saveHardwareRun("<test>", "<what you did>")`. It prints the failed reads, overruns and longest step. Later: `out = loadHardwareRun("<file name>")`, then for example `checkRequirements(out)`.

## First run (2026-11-20, FP-71)

Monitor & Tune on COM3, motor output forced to zero (MotorEnable = 0, 12 V off). Data: `data/2026-11-20_lqr_motoroff_run1.mat`; numbers and figure from `analysis/hardwareSignCheck.m`.

| Check | Result |
|---|---|
| Link | Connected after the port was set as "Manually Select, COM3" (with "Manually Specify, 3" External mode read the 3 as the symbols file name). 842 s without a drop |
| Sensors | 0 failed reads in 842 s |
| Arm sign | Turned CCW by hand: θ0 0 → +18.4° (as `encoderSignArm` says) |
| Pendulum sign | Held near upright and leaned toward the CCW arm-tip motion: θ1 positive (`encoderSignPendulum` = +1, now checked) |
| Supervisor | Idle when hanging, Stabilize near upright with Enable = 1 (34 s in total), gate open |
| Controller sign | In Stabilize the LQR voltage follows the lean: correlation +0.90, the same sign in 98 % (θ1 > 3°) and 92 % (θ1 < −3°) of the samples, slope 55 V/rad against −K2 = 46 V/rad |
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
