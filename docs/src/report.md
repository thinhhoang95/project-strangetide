# report

- Text: `trajectory_summary`, `crossing_report` (with the termination offset of CA/FA/VA legs and the drift of heading legs), `margin_report` (violations first), `optimization_report`, `describe_profile`.
  - Path mode: `describe_profile` shows the VNAV PATH descent speed (and the T/D and decel the optimizer reports); `trajectory_summary` adds the path builds, the T/D and decel flown and the largest tracking deviation; `vertical_path_report` lists the flown path's markers, segments (barometric and geometric angle, CAS) and restrictions (pinned or not), in pressure altitude.
- Files: `write_samples_csv` (UTC samples; `path_alt_ft` is the VNAV path at each sample); `trajectory_json` (`strangetide.result/1`: crossings, margins with `informational`, events, versions, work counters, and in path mode `vertical_path`: segments, restrictions, markers, notes, points).
- Leg types: `trajectory_json` crossings carry a `path` object (leg type, true and published course, variation, resolved length, predicted and flown drift, termination offset).
