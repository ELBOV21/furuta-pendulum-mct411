# derivation

Symbolic derivation of the equations of motion and the linearization (Symbolic Math Toolbox).

| Live script | What it does | Writes |
|---|---|---|
| `deriveFurutaEquations.m` | Euler-Lagrange equations `M(q)*ddq + h(q, dq) = Q`, grouped form with alpha to delta, energy and frequency checks (FP-32) | `models/plant/furutaEquationTerms.m`, `furutaEnergy.m` |
| `linearizeFuruta.m` | `A` and `B` at upright and hanging from the Jacobian, checked against finite differences and Simulink `linearize` (FP-41) | `models/plant/furutaLinearTerms.m` |

Open a live script and run it section by section (Ctrl+Enter) to follow the derivation. Run the whole script again after changing a modelling assumption: the generated files must never be edited by hand.

Save live scripts in the plain-text Live Code format (`.m`), not `.mlx`, so git can diff them.
