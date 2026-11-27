# airac

- `Database::load(dir)`: Cycle, Waypoints, Navaids, Airports with runways, ATS airways. Procedures load per airport (`load_procedures`).
- `parse_procedures`: SID/STAR/APPTR/FINAL blocks, terminal points, per-layout leg fields (see [../airac_format.md](../airac_format.md)).
- `build_flight_plan(RouteRequest)` handles:
  - route strings with airway expansion in both directions, and DCT
  - STAR transition, common and runway parts
  - approach transition and final
  - gate truncation and procedure-join merging
- `altitude_window_from_code`: codes 1-4 to windows. FL datum at or above the transition altitude, otherwise QNH.
- Procedure turns get `PlanLeg::design_ground_speed`, as an FMS predicts it:
  - IAS is the most restrictive persisting speed limit, else 250 kt (300 kt above 10,000 ft).
  - TAS is estimated at the restriction altitude, plus `terminal_wind_margin_kt`.
- Marker-beacon `M` records are recognized and skipped.
- Final-approach angle: `Procedure::vertical_angle_deg` is the FINAL header's field 10 (e.g. `3.0`, 0 when none). The builder puts it on the FINAL leg that ends at the runway threshold (`RW...`, the MAPt) as `PlanLeg::vertical_angle`, falling back to the runway's `glidepath_deg` (Airports.txt `R` record).
