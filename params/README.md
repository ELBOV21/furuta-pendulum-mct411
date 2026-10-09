# params

Physical and controller parameters as plain-text `.m` files. This is the single source of numbers: models and scripts read from here and never hard-code a value.

- `furutaParams.m` (ticket FP-35): returns a struct with every physical parameter, its unit and where the value came from (CAD, datasheet, identified).
- Names follow [docs/conventions.md](../docs/conventions.md).
