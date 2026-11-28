# warm: the 7 re-plans of batch 0541

`strangetide replan BEFORE AFTER --descent-mode path|speed --out warm/<case>` ([run_batch.ps1](../run_batch.ps1)) with the scenarios of [2026-11-28_0541_warm_start](../../2026-11-28_0541_warm_start/README.md) (read from that folder). Each cell gives the recorded value (0541), then the rerun on `fix/vnav-review3` (now). The "previous plan" (the cold SGN-HAN solve before the change) is identical too: 4346.3 kg in path mode, 4351.6 kg in speed mode.

| case | cold fuel kg 0541 / now | warm fuel kg 0541 / now | cold ETA s 0541 / now | warm ETA s 0541 / now | rollouts cold, warm 0541 / now | wall cold, warm s 0541 / now |
|---|---|---|---|---|---|---|
| direct_to_path | 4307.9 / 4307.9 | 4307.9 / 4307.9 | 7008.3 / 7008.3 | 7008.3 / 7008.3 | 71, 15 / 71, 15 | 1.72, 0.65 / 1.83, 0.75 |
| direct_to_speed | 4313.2 / 4313.2 | 4313.2 / 4313.2 | 6986.6 / 6986.6 | 6986.6 / 6986.6 | 428, 70 / 428, 70 | 3.19, 0.91 / 3.61, 0.98 |
| hold_path | 4541.7 / 4541.7 | 4541.7 / 4541.7 | 7442.6 / 7442.6 | 7442.6 / 7442.6 | 71, 15 / 71, 15 | 2.03, 0.77 / 1.94, 0.82 |
| hold_speed | 4544.9 / 4544.9 | 4544.7 / 4544.7 | 7417.1 / 7417.1 | 7387.3 / 7387.3 | 428, 70 / 428, 70 | 3.69, 0.83 / 4.03, 0.91 |
| rta_minus120_path | 4347.1 / 4347.1 | 4346.9 / 4346.9 | 6980.8 / 6980.8 | 6979.2 / 6979.2 | 94, 33 / 94, 33 | 1.62, 0.83 / 1.61, 0.89 |
| rta_minus120_speed | 4352.8 / 4352.8 | 4352.9 / 4352.9 | 6958.4 / 6958.4 | 6957.0 / 6957.0 | 553, 124 / 553, 124 | 3.17, 1.32 / 3.69, 1.50 |
| new_forecast_path | 4293.3 / 4293.3 | 4293.3 / 4293.3 | 6905.3 / 6905.3 | 6905.3 / 6905.3 | 71, 15 / 71, 15 | 2.07, 0.57 / 2.16, 0.64 |

Findings:

- Every plan has the same outcome, fuel, ETA, profile (Mach, descent CAS, T/D, deceleration, sequence) and rollout count as recorded, cold and warm, in both modes. The wall times differ only by run-to-run noise.
- The path-mode RTA re-plan (`rta_minus120_path`) still converges in 94 cold and 33 warm rollouts. The rewritten descent-CAS step of the path-mode RTA search (§2.3) is skipped: the Mach root search already meets the moved RTA (M0.755 at 250 kt).
- The restart case (`direct_to_path`, `--restart-at 1200`) is unchanged. The `skipped_time` fix (§2.5.1) changes only the cache statistics of a restarted problem, and `replan` does not print them.
