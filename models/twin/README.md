# models/twin

The 3D digital twin of the rig (FP-82).

`FurutaTwin` draws the rig using its real sizes from `params/furutaParams.m`: the arm box (`armBox`, `armBoxOffset`), the pendulum joint at `L0`, and the pendulum `Lp` long with its end disc. It moves to two angles, using the signs and zero defined in `docs/conventions.md`:

- `theta0`, the arm angle, is positive counter-clockwise seen from above.
- `theta1`, the pendulum angle, is 0 upright and ±π hanging. It is positive when the tip leans the way the arm tip moves for a positive `theta0`.

```matlab
twin = FurutaTwin();              % new window; FurutaTwin(ax) draws into an axes or uiaxes
twin.update(pi/4, 0.6);           % angles in rad
FurutaTwin.play(loadHardwareRun("data/....mat"), Speed=2)   % replay a saved run
ghost = FurutaTwin(ax, Ghost=true);   % a see-through second rig, for a model prediction (FP-83)
```

Each update changes only two transform matrices, so the twin redraws at well over 20 frames a second. `tests/tFurutaTwin.m` checks the signs and the zero (from the tip position) and the frame rate.

![The twin in three poses](../../docs/report/figures/fp82-twin.png)
