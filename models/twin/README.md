# models/twin

The 3D digital twin of the rig (FP-82).

`FurutaTwin` draws the rig using its real sizes from `params/furutaParams.m`: the arm box (`armBox`, `armBoxOffset`), the pendulum joint at `L0`, and the pendulum `Lp` long with its end disc. It moves to two angles, using the signs and zero defined in `docs/conventions.md`:

- `theta0`, the arm angle, is positive counter-clockwise seen from above.
- `theta1`, the pendulum angle, is 0 upright and ±π hanging. It is positive when the tip leans the way the arm tip moves for a positive `theta0`.

```matlab
twin = FurutaTwin();              % new window; FurutaTwin(ax) draws into an axes or uiaxes
twin.update(pi/4, 0.6);           % angles in rad
FurutaTwin.play(loadHardwareRun("data/....mat"), Speed=2)   % replay a saved run
ghost = FurutaTwin(ax, Ghost=true);   % a second rig as cyan lines, for the model's prediction (FP-83)
```

Each update changes only two transform matrices, so the twin redraws at well over 20 frames a second. `tests/tFurutaTwin.m` checks the signs and the zero (from the tip position) and the frame rate.

![The twin in three poses](../../docs/report/figures/fp82-twin.png)

## The model ghost (FP-83)

`TwinGhost` runs the plant model (`furutaDynamics`, the parameters from `furutaParams`) next to the rig. It works on telemetry rows (`RigLink.Columns`):

1. **Start:** it starts from the board's state estimate (`xHat`).
2. **Run forward:** it runs one RK4 step per board step (5 ms), driven by the voltage the board put on the motor (`uMotor`). The voltage of frame k acts from step k to k+1, as on the board.
3. **Compare:** each frame, it compares its angles with the measured ones.
4. **Resync:** every `Horizon` seconds (default 0.2 s) it takes the measured state again, so the error shows the model's drift over one horizon. `resync()` does it at once.

It also handles gaps in the data. Lost frames are filled in with the last voltage. A gap of more than 1 s restarts the ghost from the next frame.

```matlab
ghost = TwinGhost(Horizon=0.5);
ghost.advance(link.recent(0.5));   % frames it has already seen are skipped
[theta0, theta1] = ghost.angles();
ghost.LastHorizonPeak              % the largest |model - rig| of the last horizon, [arm pendulum] (rad)
```

### What it shows on the rig's recorded runs

| Run, horizon | Pendulum error |
|---|---|
| Free swing with the motor off, 0.1 s | about 1° (90th percentile) |
| Free swing with the motor off, 1 s | about 25° (90th percentile) |
| Balancing, 0.05 s | about 6° (median) |

While balancing, the pendulum chatters at about 11 Hz. This is the limit cycle of the 4° gearbox backlash, and this model has no backlash, so it can't follow it. The backlash model (`furutaBacklashDynamics`) needs a stiff gear contact that a 5 ms fixed step can't integrate, so the ghost doesn't use it.

## In the rig console

`rigConsole` shows the twin on the right, with the ghost in cyan. It updates 10 times a second, and its median lag behind the newest frame is under 0.1 s (`tests/tRigConsoleTwin.m`).

The **VIEW** selector has three settings: Twin + model, Twin only, or Off. Below the twin are two lines:
- the model error over the last horizon;
- the twin's lag and the heartbeat: the gaps over 0.4 s since CONNECT, and the longest one.

On the rig, VIEW starts **Off**. Drawing the 3D view can hold MATLAB up for 0.4–1 s at a time, and MATLAB sends the heartbeat. The board stops the motor after 0.5 s without one, which is safe but ends the run. Turn VIEW on when you want the twin, and turn it off if the heartbeat line turns orange. In a replay, VIEW starts on.

![The console with the twin, replaying a rig run](../../docs/report/figures/fp83-console-twin.png)
