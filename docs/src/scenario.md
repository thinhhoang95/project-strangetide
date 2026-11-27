# scenario

- `make_first_build_scenario(headwind_kt)`: the plan's first build target. Two TF legs, a wind-affected fly-by, an RTA, a gate, and a heuristic baseline.
- `default_config_sequences`: four admissible flap/gear/speedbrake orders.
- `parse_scenario_json` / `load_scenario_file` (`strangetide.scenario/1`) read:
  - aircraft (synthetic or file) and column weather
  - route as inline legs or an AIRAC route request; RTAs; compile options
  - initial state, gate, reserve
  - baseline profile and optimizer bounds
- `aircraft` may be `"synthetic"`, `"b737-800-prior"` or a package path. `default_config_sequences` uses the package's `approach_sequences` when present.
- The initial state accepts `vertical_speed`. The profile accepts `climb_cas` and `climb_mach`.
- Examples: [vvts_n500_baom1s.json](../../data/scenarios/vvts_n500_baom1s.json); [sgn_han_b738.json](../../data/scenarios/sgn_han_b738.json), which is SGN-HAN on a 737-800 and is covered by `tests/test_sgn_han.cpp`.
