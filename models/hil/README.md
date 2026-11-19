# models/hil

The hardware harness: the same `FurutaController` as the simulation harness, running on the rig's ESP32 between the real sensors and motor.

| File | What it gives |
|---|---|
| `FurutaHardware.slx` | The harness. **Sensors** (encoder and MT6701 drivers, counts to radians) → **Controller** (`FurutaController`, model reference) → **Actuator** (volts to PWM duty and DIR pin). **Commands** (Enable, SwingUp, Law, Theta0Ref) and **Actuator/MotorEnable** are constants to tune in Monitor & Tune; both start at 0, so the motor output is forced to zero. Logs `sensors`, `status` and `u`; displays the angles, the mode, failed reads and the longest step gap |
| `buildFurutaHardware.m` | Builds `FurutaHardware.slx` from `params/furutaParams.m` and `params/rigHardware.m`. Run it again after changing them. It also sets the controller models to the ESP32 board: every model in a model-reference hierarchy built for a target must use the same toolchain (in the simulation harness they still run on the PC) |
| `countsToAngles.m` | Encoder counts and the MT6701 raw angle to θ0 and θ1 (rad), with the pendulum zero taken from the hanging reading |
| `voltsToPwm.m` | Motor voltage to the PWM duty byte and DIR pin, inverting the measured driver map; `motorEnable` = 0 forces 0 |
| `hilSourceFolder.m` | Tells the code generator where the drivers are, wherever the repository is |
| `src/` | C drivers: `pcnt_encoder.c` (arm encoder through the ESP32 pulse counter), `mt6701_i2c.c` (MT6701 over I2C with a 2 ms limit per read, and the step timer). Proven in the rig tests R1 to R4 |

Tests: `tests/tHardwareIO.m` (the conversions).

## Running it

1. Start with the **pendulum hanging still** (its zero is taken at the first sample) and the **arm in the middle of its travel** (its zero is where it stands).
2. In MATLAB, once per session: `setenv("NoDefaultCurrentDirectoryInExePath", "")` and `Simulink.fileGenControl("set", CacheFolder=rigHardware().buildFolder, CodeGenFolder=rigHardware().buildFolder, createDir=true)`. The build fails without the first on this PC, and the build folder must not contain spaces.
3. Open `FurutaHardware.slx`, **Hardware tab → Monitor & Tune**. The first build takes a few minutes.
4. Keep **MotorEnable = 0** until the signs are checked; keep a hand on the 12 V switch (no emergency stop yet).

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
| Timing | Longest step gap 6.38 ms against Ts = 5 ms: once at start (I2C set-up) and twice later. The model records only the worst gap; FP-72 should count the overruns before the loop is closed on the motor |
