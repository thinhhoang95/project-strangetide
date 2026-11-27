# constraints_soft_altitude

Scenario: [constraints_soft_altitude.json](../../../data/scenarios/constraints_soft_altitude.json).
- **Constraint:** "at or below FL150" at XRAY, 25 NM after a start at FL350, declared soft (`constraints.soft: ["altitude"]`).
- **Why it cannot be made:** losing 20,000 ft in 25 NM needs 800 ft/NM; idle with speedbrake does about 690 ft/NM here.

| | Baseline | Optimized |
|---|---|---|
| Profile | FL350 M0.780, descent from the start | FL350 M0.800, descent from the start, decel 3.4 NM |
| XRAY crossing | FL179, 283 kt | FL179 (**2862 ft high**) |
| Gate SYNG | 2700 ft, 140.0 kt | 2700 ft, 154.6 kt |
| Fuel | 2314.1 kg | 2148.0 kg |
| Penalty, w = 0.01 kg/ft², a = 100 ft | 84,796 kg | 84,796 kg |

- **Search:** the strict pass returns `search_exhausted`. The relaxed pass returns `verified_with_slack` with `UNABLE ALT XRAY: 2862 ft high (AT OR BELOW FL150)`, also logged as an `alert` event at the crossing.
- **Shortfall:** the descent from the start (with drag management) already gives the smallest possible miss, so the shortfall is the same in both. The optimizer then reduces fuel by 166 kg after XRAY.
- **Optimizer:** 205 rollouts in 12.6 s. The replay agrees within 0.023 s and 0.03 kg.
