# sgn_han_b738

Scenario: [sgn_han_b738.json](../../../data/scenarios/sgn_han_b738.json). Command: `strangetide fly data/scenarios/sgn_han_b738.json --optimize --out <this folder>`.

- `outcome: verified_feasible - verified candidate: fuel 4351.61 kg, replayed objective 4351.56`
- `rollouts 428, replays 1, wall 8.44 s; prefix cache: 252 resumed, 168 repeated, 7 from the start, 80 % of simulated time skipped`
- `baseline: infeasible, objective 4475.3`
- `accepted: FL350 M0.740, descent 280 kt, TOD 161.6 NM before gate, decel 3.0 NM before gate, config F1>F5>F15>GEAR`
- `replay: accepted (accepted), max crossing-time error 0.212 s, fuel error 0.04 kg, replay wall 410.3 ms`
- wall time (process): `0m9.641s`

**Comparison:** All four configuration sequences (the test uses two). Same schedule and trip fuel as the test (FL350 M0.740, TOD 161.6 NM, 4351.6 kg). The heuristic baseline itself is infeasible; the verified result comes from the search.

Optimized crossings:

```
fix            t [s]                       UTC    FL/alt   IAS kt    Mach    GS kt   mass kg  flap
TSH              0.0  2026-11-28T01:00:00.000Z      5000    245.0   0.404    267.3     65000  0.00
KADUM          403.4  2026-11-28T01:06:43.401Z     FL250    278.5   0.668    426.3     64259  0.00
PATMA          985.4  2026-11-28T01:16:25.373Z     FL350    249.5   0.740    443.9     63686  0.00
SADAS         1475.7  2026-11-28T01:24:35.662Z     FL350    249.6   0.740    431.3     63380  0.00
DADEN         1815.1  2026-11-28T01:30:15.091Z     FL350    249.5   0.740    430.7     63169  0.00
LATOM         2255.5  2026-11-28T01:37:35.475Z     FL350    249.5   0.740    431.4     62896  0.00
PATNO         2797.1  2026-11-28T01:46:37.134Z     FL350    249.5   0.740    422.6     62562  0.00
BIGBO         3098.6  2026-11-28T01:51:38.610Z     FL350    249.6   0.740    413.7     62376  0.00
TRABE         3333.3  2026-11-28T01:55:33.337Z     FL350    249.6   0.740    413.7     62232  0.00
VIDEN         3405.2  2026-11-28T01:56:45.220Z     FL350    249.6   0.740    413.7     62188  0.00
NIVEN         3905.8  2026-11-28T02:05:05.760Z     FL350    249.6   0.740    413.4     61882  0.00
BUVAN         4294.8  2026-11-28T02:11:34.759Z     FL350    249.6   0.740    413.4     61645  0.00
MIBAM         4497.7  2026-11-28T02:14:57.698Z     FL350    249.6   0.740    413.5     61521  0.00
BIVIM         4845.8  2026-11-28T02:20:45.838Z     FL350    249.6   0.740    413.5     61310  0.00
TOSCA         5011.9  2026-11-28T02:23:31.897Z     FL350    249.6   0.740    395.6     61208  0.00
NB501         5132.7  2026-11-28T02:25:32.679Z     FL323    264.2   0.736    397.0     61169  0.00
NB502         5274.9  2026-11-28T02:27:54.880Z     FL286    248.6   0.646    354.8     61154  0.00
NB503         5422.7  2026-11-28T02:30:22.697Z     FL245    249.1   0.596    357.6     61136  0.00
BISON         5829.4  2026-11-28T02:37:09.369Z     FL150    248.8   0.494    323.1     61074  0.00
HOBIN         6002.4  2026-11-28T02:40:02.393Z     FL130    248.0   0.475    307.3     61012  0.00
MIMON         6118.5  2026-11-28T02:41:58.482Z      9119    245.7   0.437    287.5     60987  0.00
SONTA         6261.1  2026-11-28T02:44:21.097Z      7333    218.2   0.376    246.0     60955  0.00
DONMO         6404.0  2026-11-28T02:46:43.971Z      4966    218.4   0.361    233.8     60923  0.00
NB369         6472.1  2026-11-28T02:47:52.139Z      3948    218.5   0.354    231.4     60906  0.00
NB368         6542.4  2026-11-28T02:49:02.419Z      2947    218.4   0.348    229.7     60888  0.00
NB367         6613.2  2026-11-28T02:50:13.218Z      2048    218.0   0.341    227.8     60868  0.00
NB366         6677.0  2026-11-28T02:51:16.994Z      2000    218.0   0.341    223.8     60835  0.00
NB365         6758.6  2026-11-28T02:52:38.633Z      2000    218.0   0.341    222.8     60791  0.00
NB364         6822.8  2026-11-28T02:53:42.764Z      2000    218.0   0.341    226.5     60756  0.00
NB363         6894.3  2026-11-28T02:54:54.302Z      2000    218.0   0.341    226.5     60718  0.00
NB362         6968.7  2026-11-28T02:56:08.684Z      2000    199.1   0.312    206.9     60687  0.00
NB361         7050.2  2026-11-28T02:57:30.154Z      2000    174.7   0.274    181.5     60648  5.00
```
