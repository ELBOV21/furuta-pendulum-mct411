# models/controllers

One model per control law, so each can be designed on its own branch without touching `FurutaController.slx`. All four have the same interface and are referenced by `models/supervisor/FurutaController.slx`.

| Model | Law | Ticket, owner |
|---|---|---|
| `PidController.slx` | **Designed (FP-47):** PD loop on the pendulum plus PID loop on the arm, built from Simulink blocks; derivatives from the estimated velocities, arm integral clamped and held at 0 while not balancing, friction compensation; gains in `params/pidGains.m`, written by `analysis/pidDesign.m` | FP-47, role C |
| `PolePlacementController.slx` | **Designed (FP-48):** `polePlacementLaw.m`, state feedback with K from `place` (pendulum pair 25 rad/s, ζ 0.95; arm poles −2, −2.6 rad/s) plus arm friction compensation; gains in `params/polePlacementGains.m`, written by `analysis/polePlacementDesign.m` | FP-48, role C |
| `LqrController.slx` | **Designed (FP-49):** `lqrLaw.m`, state feedback with K from `lqrd` (Bryson's rule) plus arm friction compensation; gains in `params/lqrGains.m`, written by `analysis/lqrDesign.m` | FP-49, role D |
| `SwingUpController.slx` | **Designed (FP-64):** `swingUpLaw.m`, energy pumping (the arm accelerates against cos θ1·θ̇1 until the pendulum energy reaches upright) with a centring spring on the arm, turned into a voltage by `armVoltage.m`; knobs in `params/swingUpGains.m`. `recoverLaw.m` is the Recover mode that brakes a runaway arm (FP-66) | FP-64, role D |
| `ControlLaw.m` | The enumeration that picks the balance law: `Pid` (1), `PolePlacement` (2), `Lqr` (3) | FP-45 |

**Interface.** In: `xHat` (4×1: θ0, θ1 in rad, θ̇0, θ̇1 in rad/s) and `theta0Ref` (rad). Out: `u` (V), the voltage the law asks for; the safety gate in `FurutaController` limits it. Sample time `P.Ts` from the model workspace (`P = furutaParams()`).

Gains go in a `.m` file in `params/`, written by the design script.

A law model loads its gains (`G = lqrGains()`) only when the model loads. After a design script rewrites the gains, reinitialize the model workspace (Model Explorer, Reinitialize from Source) or reopen the model; `runScenario(..., Gains=G)` passes gains for one run without either.
