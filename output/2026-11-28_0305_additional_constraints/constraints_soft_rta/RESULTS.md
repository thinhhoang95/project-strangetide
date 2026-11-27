# constraints_soft_rta

Scenario: [constraints_soft_rta.json](../../../data/scenarios/constraints_soft_rta.json).
- **Constraint:** RTA "at or before 06:20Z" (1200 s) at SYNB, 168 NM from the start against a 40 kt headwind, declared soft (`constraints.soft: ["rta"]`).
- **Why it is unreachable:** even at M0.80 the crossing is at 1383.9 s.

| | Baseline | Optimized |
|---|---|---|
| Profile | FL350 M0.780 | FL350 **M0.800** (the fastest admissible), TOD 96.7 NM |
| SYNB crossing | 1421.3 s (221.3 s late) | 1383.9 s (**183.8 s late**) |
| Fuel | 1378.3 kg | 1300.3 kg |
| Penalty `w(s² + a s)`, w = 1 kg/s², a = 10 s | 51,145 kg | 35,624 kg |

- **Search:** the strict pass (RTA hard) finds no schedule and returns `search_exhausted`. The certified ground-speed bound does not prove unreachability here, because it allows up to MMO TAS plus the largest wind. The relaxed pass then returns `verified_with_slack` with `UNABLE RTA SYNB: 183.8 s late`.
- **Verification:** every hard constraint (envelope, gate, reserve) is met and replay-verified. The replay agrees within 0.039 s at crossings and 0.01 kg in fuel, and reproduces the 183.8 s shortfall.
- **Optimizer:** 955 rollouts in 27.9 s, both passes.
