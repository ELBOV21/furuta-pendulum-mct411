# FP-91 benchmark comparison

Mean, with the range (smallest to largest) over the runs; n runs or events. Written by `analysis/benchmarkComparison.m` from `data/` and simulations; the protocol is `docs/test-protocol.md`. "sim rig" is the rig's gains on the plant with 4° of gear play, "sim design" the report's gains without it.

## hold

| law | source | n | pendulum rms, last second (deg) | pendulum max (deg) | arm max (deg) | u rms (V) | time at the limit |
|---|---|---|---|---|---|---|---|
| Pid | rig | 1 | 2.9 | 8 | 22 | 7.3 | 29 % |
| Pid | sim design | 1 | 0.15 | 0.37 | 5.2 | 1.4 | 0 % |
| Pid | sim rig | 1 | 2.1 | 4.1 | 6.2 | 6.6 | 20 % |
| PolePlacement | rig | 2 | 2.9 (2.7 to 3.1) | 9.5 (9.2 to 9.8) | 37 (35 to 40) | 7.3 (7.3 to 7.3) | 32 % (31 % to 32 %) |
| PolePlacement | sim design | 1 | 0.14 | 0.48 | 5 | 1.5 | 0 % |
| PolePlacement | sim rig | 1 | 2.1 | 4.1 | 6.5 | 6.6 | 20 % |
| Lqr | rig | 1 | 2.9 | 8.3 | 67 | 7.6 | 36 % |
| Lqr | sim design | 1 | 0.042 | 0.44 | 7.8 | 1.4 | 0 % |
| Lqr | sim rig | 1 | 2.1 | 4 | 6.7 | 6.9 | 23 % |

## step

| law | source | n | max deviation (deg) | rise (s) | overshoot (%) | settling (s) | IAE (deg s) | pendulum max (deg) | held |
|---|---|---|---|---|---|---|---|---|---|
| Pid | rig | 3 | 32 (25 to 43) | 0.39 (0.2 to never below 10 %) | 5.4e+02 (64 to 1.5e+03) | 10 (10 to not settled) | 1e+02 (60 to 1.9e+02) | 7.5 (7 to 7.9) | 100 % |
| Pid | sim design | 1 | 20 | 1.1 | 21 | 0.78 | 36 | 2 | 100 % |
| Pid | sim rig | 1 | 21 | 0.28 | 38 | 9.4 | 26 | 4.7 | 100 % |
| PolePlacement | rig | 3 | 41 (38 to 47) | 0.43 (0.25 to 0.7) | 2.6e+02 (97 to 5.6e+02) | Inf | 1.5e+02 (1.1e+02 to 1.8e+02) | 64 (9 to 1.7e+02) | 67 % (0 % to 100 %) |
| PolePlacement | sim design | 1 | 20 | 1.4 | 25 | 1.1 | 37 | 2 | 100 % |
| PolePlacement | sim rig | 1 | 21 | 0.28 | 32 | 6.2 | 24 | 4.7 | 100 % |
| Lqr | rig | 3 | 42 (30 to 55) | 0.19 (0 to 0.28) | 2.2e+03 (1.3e+02 to 6.4e+03) | 10 (10 to not settled) | 1.1e+02 (96 to 1.2e+02) | 7.9 (7.3 to 8.5) | 100 % |
| Lqr | sim design | 1 | 20 | 2.1 | 32 | 9.8 | 58 | 2 | 100 % |
| Lqr | sim rig | 1 | 21 | 0.28 | 42 | 9.5 | 25 | 4.5 | 100 % |

## release

| law | source | n | max deviation (deg) | rise (s) | peak time (s) | overshoot (%) | settling (s) | pendulum rms, last second (deg) | IAE (deg s) | ISE (deg² s) | ITAE (deg s²) | u peak (V) | u rms (V) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| Pid | sim design | 1 | 5 | 0.086 | 0.29 | 28 | 0.4 | 0.13 | 1.2 | 1.4 | 1.7 | 6 | 1.7 |
| Pid | sim rig | 1 | 5.5 | 0.027 | 0.26 | 1.1e+02 | Inf | 2.1 | 9.2 | 24 | 23 | 10 | 6.6 |
| PolePlacement | sim design | 1 | 5 | 0.053 | 0.19 | 27 | 0.25 | 0.12 | 1 | 1.1 | 1.6 | 5.8 | 1.6 |
| PolePlacement | sim rig | 1 | 5.5 | 0.027 | 0.26 | 1.1e+02 | 5 | 2.1 | 9.2 | 23 | 22 | 10 | 6.6 |
| Lqr | sim design | 1 | 5 | 0.057 | 0.18 | 29 | 0.27 | 0.19 | 1.1 | 1.2 | 2 | 5.8 | 1.8 |
| Lqr | sim rig | 1 | 5.5 | 0.026 | 0.33 | 1e+02 | 5 | 2.1 | 9.2 | 23 | 22 | 10 | 6.8 |

## handover

| law | source | n | max deviation (deg) | pendulum rms, last second (deg) | IAE (deg s) | arm max (deg) | held |
|---|---|---|---|---|---|---|---|
| Pid | rig | 13 | 36 (7.4 to 1.8e+02) | 9.5 (2.6 to 86) | 19 (5.4 to 1.1e+02) | 55 (45 to 88) | 85 % (0 % to 100 %) |
| Pid | sim design | 1 | 16 | 0.14 | 2.8 | 64 | 100 % |
| Pid | sim rig | 1 | 6.5 | 2.1 | 5 | 33 | 100 % |
| PolePlacement | rig | 13 | 37 (7.1 to 1.8e+02) | 9.5 (2.7 to 89) | 20 (5.9 to 1.1e+02) | 65 (58 to 84) | 85 % (0 % to 100 %) |
| PolePlacement | sim design | 1 | 16 | 0.073 | 1.8 | 43 | 100 % |
| PolePlacement | sim rig | 1 | 6.4 | 2.1 | 4.9 | 33 | 100 % |
| Lqr | rig | 12 | 11 (6.1 to 15) | 2.5 (2.4 to 2.7) | 6.9 (5.5 to 8.9) | 66 (55 to 73) | 100 % |
| Lqr | sim design | 1 | 16 | 0.091 | 1.9 | 46 | 100 % |
| Lqr | sim rig | 1 | 6.2 | 2.1 | 4.9 | 34 | 100 % |

## swingUp

| law | source | n | caught | median catch (s) |
|---|---|---|---|---|
| Pid | rig | 1 | 100 % | 0.88 |
| PolePlacement | rig | 1 | 100 % | 0.94 |
| Lqr | rig | 1 | 100 % | 0.88 |
