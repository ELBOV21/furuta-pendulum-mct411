# models/controllers

One model per control law, so each can be designed on its own branch without touching `FurutaController.slx`. All four have the same interface and are referenced by `models/supervisor/FurutaController.slx`.

| Model | Law | Ticket, owner |
|---|---|---|
| `PidController.slx` | Two-loop PID | FP-47, role C |
| `PolePlacementController.slx` | State feedback, K from `place` | FP-48, role C |
| `LqrController.slx` | State feedback, K from `lqr` (Bryson's rule) | FP-49, role D |
| `SwingUpController.slx` | Energy-based swing-up | FP-64, role D |
| `ControlLaw.m` | The enumeration that picks the balance law: `Pid` (1), `PolePlacement` (2), `Lqr` (3) | FP-45 |

**Interface.** In: `xHat` (4×1: θ0, θ1 in rad, θ̇0, θ̇1 in rad/s) and `theta0Ref` (rad). Out: `u` (V), the voltage the law asks for; the safety gate in `FurutaController` limits it. Sample time `P.Ts` from the model workspace (`P = furutaParams()`).

Each model is a **placeholder** from FP-45 that returns 0 V: replace the inside of its subsystem with the law, keep the ports. Gains go in a `.m` file in `params/`, written by the design script.
