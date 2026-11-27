# sweep_all: compile every procedure of every airport

```
strangetide sweep --airac D:/project-strangetide/airac/airac --out output/2026-11-28_0509_leg_types/sweep_all
```

Every block of every SID, STAR, approach transition and final in the cycle, at
the AIRAC builder's design speeds (no prediction rollout, so no turn re-sizing),
default `CompileOptions`. Cases are described in [docs/src/leg_sweep.md](../../../docs/src/leg_sweep.md).
Full table: [summary.txt](summary.txt). (`failures.csv`, one row per failed case,
is reproducible with the command and is not committed: it lists licensed
procedure contents.)

- **16,124 airports, 290,284 cases, 282,171 compiled (97.2 %)**; 1,315 cases fail
  in the builder (data: 1,296 approach transitions that do not end where the final starts).
- **Time:** 1,105 s wall, of which 51.6 s compiling (0.18 ms per case); the rest is
  parsing the procedure file again for every case.

| Kind | Cases | Compiled |
|---|---|---|
| SID | 49,652 | 98.0 % |
| STAR | 37,768 | 99.1 % |
| Approach (to the MAPt) | 101,432 | 97.4 % |
| Approach with the missed approach | 101,432 | 95.9 % |

Per path terminator: legs of that type in all cases, the share that sits in a
compiled case, and the failed cases whose first error is at a leg of that type.

| Type | Legs | In compiled cases | First error here |
|---|---|---|---|
| TF | 656,789 | 99.1 % | 469 |
| CF | 319,698 | 94.2 % | 3,144 |
| IF | 295,309 | 97.4 % | 95 |
| DF | 100,647 | 97.6 % | 108 |
| CA | 75,742 | 96.5 % | 102 |
| HM | 74,064 | 96.8 % | 114 |
| AF | 27,888 | 92.4 % | 632 |
| FD | 17,215 | 92.7 % | 76 |
| HF | 17,132 | 98.3 % | 14 |
| CI | 17,099 | 93.2 % | 433 |
| VI | 15,323 | 90.2 % | 560 |
| VM | 12,399 | 98.4 % | 0 |
| VA | 12,051 | 98.0 % | 1 |
| RF | 11,129 | 97.9 % | 62 |
| FA | 9,780 | 89.0 % | 459 |
| FC | 9,070 | 89.4 % | 16 |
| FM | 7,076 | 97.9 % | 10 |
| CD | 4,858 | 96.2 % | 0 |
| PI | 4,860 | 86.9 % | 400 |
| VD | 1,100 | 96.1 % | 2 |
| CR | 1,038 | 84.5 % | 53 |
| VR | 321 | 82.2 % | 48 |
| HA | 150 | 92.7 % | 0 |

Before this change every case containing any of CF, DF, FA, FC, FD, FM, CA, CD,
CI, CR, VA, VD, VI, VM, VR, AF or PI failed with `plan.unsupported_leg`.

## Failure reasons (first error)

| Reason | Cases | What it is |
|---|---|---|
| `plan.transition_fit` | 5,448 (CF 3,064, VI 538, FA 459, PI 398, CI 321, TF 276, ...) | a leg shorter than its turns even at 35 % of the design radius: builder design speeds (210-300 kt + 30 kt wind margin) on very short legs, e.g. a 300 m CF between a turn and the FAF. The scenario loader re-sizes turns from predicted speeds. |
| `airac.approach` | 1,296 | data: the transition's last fix is not the final's first fix |
| `plan.af_radius` | 480 | the published arc radius and the end fix's distance from the station differ by more than 0.3 NM (e.g. 11.0 NM vs 8.8 NM) |
| `plan.af_join` | 260 | no fillet fits onto or off a DME arc, mostly an arc too short for both fillets |
| `plan.rf_tangent` | 229 | an RF (or a course into it) that is not tangent; RF rules are unchanged |
| `plan.hold_fix` | 107 | a missed-approach hold whose fix the route does not reach (e.g. after a CA) |
| `plan.termination_unreachable` | 101 (CR 53, VR 48) | the course never meets the radial: the turn onto it, at design speed, carries the aircraft past it |
| `plan.intercept` | 69 | a CI/VI/PI course that never meets the next leg, also with the 45-degree fallback |
| other | < 50 each | RF radius/centre/direction, geometry gaps at holds, contradictory merged restrictions, polar, degenerate |

Warnings (counts over all cases): `plan.cf_intercept` 26,154 (CF intercepts and
Dubins arrivals), `plan.transition_radius` 19,404 and `plan.af_join_radius` 8,183
(tighter turns on short legs), `plan.manual_termination` 19,438, `airac.join`
3,159, `plan.flyby_turn` 2,846, `plan.intercept_heading` 1,709, `plan.leg_start`
1,315, `plan.pi_limit` 802, `plan.af_start` 792, `plan.direct_turn` 786,
`plan.af_end` 309, `plan.termination_met` 252.
