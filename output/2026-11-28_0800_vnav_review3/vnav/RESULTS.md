# vnav: the 8 scenarios of batch 0515, path and speed

`strangetide fly data/scenarios/<scenario>.json --optimize --descent-mode path|speed --out vnav/<scenario>/<mode>` ([run_batch.ps1](../run_batch.ps1)). Each row pair is the recorded run of [2026-11-28_0515_vnav_path](../../2026-11-28_0515_vnav_path/README.md) (`0515`) and the rerun on `fix/vnav-review3` (`now`). The metrics are those of that batch's compare.py. "prefix" is the RolloutCache line of `run.log`: resumed / from the start / share of simulated time skipped.

| scenario | run | outcome | fuel kg | time min | TOD NM | decel NM | max dev ft | rollouts | prefix resumed/start/skipped | solve s |
|---|---|---|---|---|---|---|---|---|---|---|
| sgn_han_b738 | path 0515 | verified_feasible | 4346.3 | 117.86 | 164.1 | 5.7 | 46 | 71 | 49/21/47 % | 1.97 |
| sgn_han_b738 | path now | verified_feasible | 4346.3 | 117.86 | 164.1 | 5.7 | 46 | 71 | 61/9/59 % | 1.75 |
| sgn_han_b738 | speed 0515 | verified_feasible | 4351.6 | 117.50 | 161.6 | 3.0 | - | 428 | 252/7/80 % | 6.11 |
| sgn_han_b738 | speed now | verified_feasible | 4351.6 | 117.50 | 161.6 | 3.0 | - | 428 | 252/7/80 % | 3.65 |
| partial_descent | path 0515 | verified_feasible | 1296.6 | 47.41 | 75.8 | 9.6 | 46 | 71 | 56/14/45 % | 0.89 |
| partial_descent | path now | verified_feasible | 1295.5 | 47.35 | 75.5 | 9.6 | 46 | 71 | 56/14/45 % | 0.89 |
| partial_descent | speed 0515 | verified_feasible | 1290.9 | 46.11 | 73.2 | 3.0 | - | 337 | 196/7/72 % | 1.51 |
| partial_descent | speed now | verified_feasible | 1290.9 | 46.11 | 73.2 | 3.0 | - | 337 | 196/7/72 % | 1.50 |
| partial_hold | path 0515 | verified_feasible | 1942.8 | 71.20 | 261.9 | 11.6 | 39 | 71 | 56/14/15 % | 1.76 |
| partial_hold | path now | verified_feasible | 1942.8 | 71.20 | 261.9 | 11.6 | 39 | 71 | 56/14/15 % | 1.70 |
| partial_hold | speed 0515 | verified_feasible | 2129.5 | 75.85 | 259.7 | 3.0 | - | 428 | 252/7/52 % | 8.87 |
| partial_hold | speed now | verified_feasible | 2129.5 | 75.85 | 259.7 | 3.0 | - | 428 | 252/7/52 % | 4.63 |
| partial_climb | path 0515 | verified_feasible | 2041.7 | 49.10 | - | - | - | 8 | 0/7/0 % | 0.16 |
| partial_climb | path now | verified_feasible | 2041.7 | 49.10 | - | - | - | 8 | 0/7/0 % | 0.15 |
| partial_climb | speed 0515 | verified_feasible | 2041.7 | 49.10 | - | - | - | 8 | 0/7/0 % | 0.16 |
| partial_climb | speed now | verified_feasible | 2041.7 | 49.10 | - | - | - | 8 | 0/7/0 % | 0.15 |
| partial_two_points | path 0515 | verified_feasible | 1758.8 | 46.45 | - | - | - | 8 | 0/7/0 % | 0.12 |
| partial_two_points | path now | verified_feasible | 1758.8 | 46.45 | - | - | - | 8 | 0/7/0 % | 0.13 |
| partial_two_points | speed 0515 | verified_feasible | 1758.8 | 46.45 | - | - | - | 8 | 0/7/0 % | 0.12 |
| partial_two_points | speed now | verified_feasible | 1758.8 | 46.45 | - | - | - | 8 | 0/7/0 % | 0.11 |
| constraints_forms | path 0515 | verified_feasible | 1459.5 | 62.06 | 185.6 | 7.6 | 37 | 81 | 64/16/23 % | 1.79 |
| constraints_forms | path now | verified_feasible | 1459.5 | 62.06 | 185.6 | 7.6 | 37 | 81 | 72/8/26 % | 1.83 |
| constraints_forms | speed 0515 | verified_feasible | 1515.0 | 60.89 | 175.2 | 3.2 | - | 697 | 464/8/54 % | 14.26 |
| constraints_forms | speed now | verified_feasible | 1515.0 | 60.89 | 175.2 | 3.2 | - | 697 | 464/8/54 % | 6.21 |
| constraints_soft_rta | path 0515 | verified_with_slack | 1259.2 | 55.16 | 117.8 | 9.6 | 49 | 136 | 104/26/42 % | 2.70 |
| constraints_soft_rta | path now | verified_with_slack | 1259.2 | 55.16 | 117.8 | 9.6 | 49 | 144 | 117/13/50 % | 2.69 |
|  | path 0515 | UNABLE RTA SYNB: 183.8 s late |  |  |  |  |  |  |  |  |
|  | path now | UNABLE RTA SYNB: 183.8 s late |  |  |  |  |  |  |  |  |
| constraints_soft_rta | speed 0515 | verified_with_slack | 1280.6 | 52.01 | 102.7 | 3.7 | - | 957 | 795/13/65 % | 15.55 |
| constraints_soft_rta | speed now | verified_with_slack | 1280.6 | 52.01 | 102.7 | 3.7 | - | 957 | 795/13/65 % | 6.50 |
|  | speed 0515 | UNABLE RTA SYNB: 183.8 s late |  |  |  |  |  |  |  |  |
|  | speed now | UNABLE RTA SYNB: 183.8 s late |  |  |  |  |  |  |  |  |
| constraints_soft_altitude | path 0515 | verified_with_slack | 1885.7 | 56.30 | 332.3 | 11.6 | 48 | 102 | 0/100/0 % | 4.22 |
| constraints_soft_altitude | path now | verified_with_slack | 1885.7 | 56.30 | 332.3 | 11.6 | 48 | 102 | 0/100/0 % | 3.31 |
|  | path 0515 | UNABLE ALT XRAY: 2202 ft high (AT OR BELOW FL150) |  |  |  |  |  |  |  |  |
|  | path now | UNABLE ALT XRAY: 2202 ft high (AT OR BELOW FL150) |  |  |  |  |  |  |  |  |
| constraints_soft_altitude | speed 0515 | verified_with_slack | 2148.0 | 74.98 | 332.4 | 3.4 | - | 205 | 0/172/15 % | 8.83 |
| constraints_soft_altitude | speed now | verified_with_slack | 2148.0 | 74.98 | 332.4 | 3.4 | - | 205 | 0/172/15 % | 4.82 |
|  | speed 0515 | UNABLE ALT XRAY: 2862 ft high (AT OR BELOW FL150) |  |  |  |  |  |  |  |  |
|  | speed now | UNABLE ALT XRAY: 2862 ft high (AT OR BELOW FL150) |  |  |  |  |  |  |  |  |

Findings:

- **Speed mode is unchanged:** fuel, time, TOD, deceleration, UNABLE shortfalls and rollout counts are identical on all 8 scenarios. The solve times are lower because of the integration tip's EcoQoS opt-out, not these fixes.
- **Path mode is unchanged on 6 of 8 scenarios**, bit for bit in fuel, time, TOD and deceleration.
- **`partial_descent` path, 1296.6 → 1295.5 kg** (time −3.4 s, TOD 75.8 → 75.5 NM). The cause is §2.6: `config_at` now converts the planned TAS deceleration during flap and gear travel to CAS (× CAS/TAS). With the old line restored, the rerun gives 1296.6 kg and 2844.4 s again. Less CAS is now planned to be lost during the configuration changes. The path is about 80 ft higher at equal stations: 5704 ft instead of 5623 ft at the 8.6 NM deceleration point, 11265 ft instead of 11191 ft at 31.6 NM. The TOD is 0.3 NM later.
- **`constraints_soft_rta` path:** the same answer (1259.2 kg, UNABLE RTA SYNB 183.8 s late) in 144 rollouts instead of 136. The cause is §2.3: the path-mode RTA search now brackets the descent CAS at each Mach and then bisects Mach at the extreme descent CAS. This RTA cannot be met, so the extra probes find nothing better.
- **Prefix cache (§2.5.3):** the path-family key no longer splits on max(climb CAS, descent CAS) when the cruise Mach stays under the climb CAS. More rollouts resume from a shared prefix, with identical results:
  - SGN-HAN: 49 → 61 resumed, 21 → 9 from the start, 47 → 59 % skipped;
  - `constraints_forms`: 64 → 72 resumed, 23 → 26 % skipped;
  - `constraints_soft_rta`: 104 → 117 resumed, 42 → 50 % skipped.
