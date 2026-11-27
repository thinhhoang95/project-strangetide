# 03: Single-prediction latency

**Held fixed.** First-build route (332 NM, one fly-by, gate), synthetic aircraft,
frozen column weather. RK4 with 4 s cruise and 2 s terminal steps. Release build
(g++ 13.2 -O2), one thread, laptop CPU under normal desktop load. No allocation
or peak-memory profiling yet.

| Unit of work | Result |
|---|---|
| bare dynamics RHS (weather, air data, forces; no guidance or projection) | 0.83 us |
| full rollout: 1,197 steps, 4,936 RHS evaluations, events and margins | p50 25.3 ms, p95 25.9 ms, p99 27.3 ms (30 runs) |
| full independent replay: Dormand-Prince 5(4), 1,115 steps, interior extremum search | 72.7 ms |
| rollout plus replay end to end | 98.1 ms |

**Observations**
- A full stage costs about 5.1 us, roughly 6x the bare RHS. Warm-starting the route projection saved only about 6 %, so the cost is spread across guidance, column weather and the 3-D fuel-flow table.
- "Sub-millisecond" prediction is not met for a whole flight at this step size. Checkpointing the cruise prefix would cut optimizer cost more than per-stage tuning would.
