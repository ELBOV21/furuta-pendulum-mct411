# data

Experiment logs. File name: `YYYY-MM-DD_<controller>_<test>_runN.mat`. Each file stores the signals, the sample time, the controller gains and the git commit hash it was recorded with.

Keep files small. Do not commit raw video.

Runs of the hardware harness are saved with `saveHardwareRun` and read back with `loadHardwareRun`, which gives the same fields as a simulation run (`runScenario`); the `run` struct is described in `models/hil/saveHardwareRun.m`. The older tests below have their own structs.

| Files | Test | Used by |
|---|---|---|
| `2026-11-18_none_freeswing_run2.mat` to `run8.mat` | Pendulum free swings with the 609ZZ bearing, motor off, MT6701 at 200 Hz (`swing` struct: raw counts, angle, notes, git commit). Runs 6 to 8 from about 30° give the parameters; runs 2 to 5 are large swings | `analysis/pendulumFreeSwing.m` (FP-61) |
| `2026-10-22_none_motorsteady_run1.mat`, `motorstall_run1`, `motordeadzone_run1` | Motor tests M2 (steady speed), M4 (stall), M3 (dead zone) on the bench (`test` struct: table, procedure, set-up). `ccwDirPin` = 1: the direction-pin level that turned the shaft CCW **on that day**; the motor leads were reversed on 2026-10-31 | `analysis/fitMotorParams.m` (FP-61) |
| `2026-11-01_none_armstep_run1.mat` to `run6.mat` | Arm step test R4, pendulum tied to the arm, 5 ms (`step` struct: arm counts, PWM, direction) | `analysis/fitArmStep.m` (FP-61) |
| `2026-11-20_lqr_motoroff_run1.mat` | First run of `FurutaHardware` on the ESP32, motor output forced to zero: arm turned and pendulum leaned by hand to check the signs (`run` struct: angles, estimated state, LQR voltage, mode, gains, git commit) | `analysis/hardwareSignCheck.m` (FP-71) |
| `2026-11-20_none_rest_run1.mat` | `FurutaHardware`, motor output forced to zero, 60 s untouched: sensor noise at rest (`run` struct from `saveHardwareRun`) | `analysis/velocityFilter.m` (FP-72) |
| `2026-11-20_none_swing_run1.mat` | The same, pendulum swinging freely from about 56°, arm untouched; the first 30 s were disturbed and are not used. With the step gaps (`gapUs`) | `analysis/velocityFilter.m`, `tests/tVelocityFilter.m` (FP-72) |
| `2026-11-20_none_gaponly_run1.mat` | The same, pendulum hanging, only the step gaps logged (`run` struct with t, gapUs and the counters, no angles): the test that the logging delays the steps | `analysis/velocityFilter.m` (FP-107) |
| `2026-11-20_none_swing_run2.mat` | Free swing from about 50° twice (5 to 25 s), with the estimate over the measured interval (cutoff 15 Hz at the time) | `analysis/velocityFilter.m`, `tests/tVelocityFilter.m` (FP-107) |
| `2026-11-20_lqr_balance_run1.mat` | First motor-on try, MaxVoltage 4 V: the LQR pushed the wrong way (pendulum sign reversed, `encoderSignPendulum` was +1) and the arm trip cut the motor at 94° | `models/hil/README.md` (FP-74) |
| `2026-11-20_lqr_balance_run2.mat` | Second motor-on try, `encoderSignPendulum` = −1, MaxVoltage 4 V: balanced 1.6 s with a 5–6 Hz oscillation (θ1 ±3°, voltage ±4 V) while the arm ratcheted to 90° and the arm trip cut the motor. The rig has about 2° of gearbox backlash, which the arm encoder (on the motor) cannot see | `models/hil/README.md` (FP-74) |
| `2026-11-21_lqr_balance_run1.mat` | Third motor-on try, friction compensation off (uc = 0, a rig experiment), MaxVoltage 8 V: 1.3 s of violent balancing; the supervisor kept leaving Stabilize when \|dθ1\| passed 3 rad/s near upright (no hysteresis, fixed in FP-62), and trip 2 (arm speed) cut the motor | `models/hil/README.md` (FP-74, FP-62) |
| `2026-11-21_lqr_balance_run2.mat` | Fourth try: supervisor hysteresis, uc = 0, MaxVoltage 8 V. Four takeovers, each at the edge of the capture region (θ1 ≈ −20°, lifted with Enable = 1): the pendulum was held within −7° to +5° for about 0.8 s while the arm ratcheted CCW at 11.6 Hz to 90° (trips 1 and 2) | `models/hil/README.md` (FP-74, FP-62) |
| `2026-11-21_lqr_balance_run3.mat` | Fifth try: uc = 0, MaxVoltage 8 V, hysteresis. **Balanced 8 s** (θ1 mean −0.5°, shake ±1.5° rms at 14 Hz) while the arm wandered to +60° and swung slowly (0.13 Hz, growing) until trip 1 at −90°. The takeover was still at −20°: the 4° capture region meant for this run never reached the board (fixed: the rig build now always rebuilds the controller) | `models/hil/README.md` (FP-74, FP-62) |
| `2026-11-21_lqr_balance_run4.mat` | Sixth try, the same settings with the 4° capture region now on the board: a gentle takeover at +0.3°, then the first push closed the gear play with a jolt and a violent 9 Hz oscillation (θ1 ±10–13°, requests up to 36 V) ratcheted the arm to 90° in 1.1 s. With run 3, shows the LQR is marginal on the backlash rig | `models/hil/README.md` (FP-74, FP-62) |
| `2026-11-30_poleplacement_hold0bs_run1.mat` | First recorded balance with the state observer built in (FP-108), pole placement, MAX VOLTAGE 11 V: held 48, 30 and 27 s; the falls were hand taps. The name has a zero, not an O | `docs/design-decisions.md` (FP-108) |
| `2026-11-30_poleplacement_retry_run1.mat` | The same with the sensor-read retry (FP-74): first hold 129 s, hard taps from about 129 s; no missed or repeated read, so the retry is untested | FP-74, FP-108 |
| `2026-11-30_poleplacement_trip_run1.mat` | Balanced and at rest, then trip 3 from one missed sensor read at 7.3 s | FP-74 |
| `2026-11-30_poleplacement_tripburst_run1.mat`, `run2` | Missed reads counted at each step. Run 2 trips at 75.9 s on 6 missed reads in 60 ms | FP-74 |
| `2026-11-30_poleplacement_motoron_run1.mat` | 55 s of balancing, 2 missed reads. With tripburst: all 13 missed reads with the motor live came at PWM byte +8 | FP-74 |
| `2026-11-30_none_armsweep_run1.mat`, `none_readA`, `readB`, `readC` | Motor off: arm and pendulum turned by hand, and at rest; no missed read | FP-74 |
| `2026-12-15_<law>_hold_<PID/PP/LQR>_run1.mat` (3 files) | Final session, filter build, MAX VOLTAGE 11 V: runs of 37–74 s, one per law. The PID run falls once; the longest stretch is used | `analysis/finalSession.m` (FP-93) |
| `2026-12-15_<law>_release_<PID/PP/LQR>_<1-3>_run1.mat` (9 files) | Release from a tilt against a gauge, ENABLE switched on at the release; the pendulum read 5–12° at the release | `analysis/finalSession.m` (FP-93) |
| `2026-12-15_pid_Push_PID_run3.mat`, `poleplacement_Push_PP_run2`, `lqr_Push_LQR_run2` | Pushes: 4–5 gentle taps about 5 s apart, no fall | `analysis/finalSession.m` (FP-93) |
| `2026-12-15_pid_PUSH_PID_run1.mat`, `poleplacement_PUSH_PP_run1`, `lqr_PUSH_LQR_run1`, `pid_Push_PID_run2` | **Not used.** First push tries: too short (PID run 1) or taps hard enough to knock the pendulum over | report section 9.5 |
