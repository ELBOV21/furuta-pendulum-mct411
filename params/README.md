# params

Physical and controller parameters as plain-text `.m` files. This is the single source of numbers: models and scripts read from here and never hard-code a value.

- `furutaParams.m` (ticket FP-35): returns a struct with every physical parameter, its unit and where the value came from (CAD, datasheet, identified).
- `controlRequirements.m` (ticket FP-44): returns the performance targets every balancing controller is judged against. Reasoning in [docs/requirements.md](../docs/requirements.md).
- `rigHardware.m` (ticket FP-71): the ESP32 board, COM port, pins and build folder of the rig; wiring facts, not physics.
- `pidGains.m` (ticket FP-47): the five PID gains (Kp1, Kd1 on the pendulum; Kp0, Ki0, Kd0 on the arm), the integral clamp `iLimit` and reset angle `resetTheta1`, and the friction compensation `uc`, `uSmooth`. Written by `analysis/pidDesign.m`; do not edit by hand.
- `polePlacementGains.m` (ticket FP-48): the pole-placement gain K, the friction compensation `uc` and its smoothing `uSmooth`. Written by `analysis/polePlacementDesign.m`; do not edit by hand.
- `lqrGains.m` (ticket FP-49): the LQR gain K, the friction compensation `uc` and its smoothing `uSmooth`. Written by `analysis/lqrDesign.m`; do not edit by hand.
- Names follow [docs/conventions.md](../docs/conventions.md).
