# docs/report/figures

Screenshots and plots for the report, saved as the work is done. Name: `fpNN-what.png`, with the ticket that produced it.

| File | Shows | Ticket | Made with |
|---|---|---|---|
| `fp61-arm-step-fit.png` | Six arm voltage steps on the rig (pendulum tied to the arm), measured against the fitted model: alpha 5.29e-3 kg·m², b0 5.9e-3 N·m·s/rad, 0.82° rms | FP-61 | Step-test fit script, data of 2026-11-01, `exportgraphics` |
| `fp61-pendulum-mass-properties-model.png` | `analysis/PendulumMassProperties.slx` after a run: printed pendulum from the CAD plus the 8 g coin, Inertia Sensor readings m1 = 15 g, l1 = 61.2 mm, beta = 6.66e-5, J1 = 1.04e-5 | FP-61 | `print -sPendulumMassProperties` |
| `fp58-wiring-diagram.png` | Wiring of the ESP32, MD10C, motor, MT6701, E-stop and XL4015 buck (PNG of `hardware/wiring-diagram.svg`) | FP-58 | SVG rendered at 1800 × 1360 |

Regenerate a figure after the numbers behind it change (for example a new value in `params/furutaParams.m`).
