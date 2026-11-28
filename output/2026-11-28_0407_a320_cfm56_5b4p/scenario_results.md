# Scenario replay

The runs use `build/windows-release/strangetide.exe fly <scenario.json> --optimize`. The climb and descent inputs adapt the standard coordinate-based fixtures, so they can run offline.

| Input | Outcome | Fuel | Maximum crossing-time replay discrepancy |
| --- | --- | ---: | ---: |
| [Climb](climb.json) | `verified_feasible`, climb to FL350, [log](climb.log) | 2,123.65 kg | 0.020 s |
| [Descent](descent.json) | `verified_feasible`, gear down and CONF FULL at the approach gate, [log](descent.log) | 1,349.22 kg | 0.008 s |
| [SGN–HAN](sgn_han_a320.json) | The [first attempt](sgn_han_a320_initial.log) stopped on missing `Waypoints.txt`. The [retry](sgn_han_a320.log) found the waypoint data and stopped on missing `proc/VVNB.txt`. | — | — |

Each of the two completed runs loaded `A320-214-CFM56-5B4P@1.0.0` and finished with all constraints satisfied. Their fuel totals describe the simulator fixtures.
