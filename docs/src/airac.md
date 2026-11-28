# airac

- `Database::load(dir)`: Cycle, Waypoints, Navaids (with the VOR flag and station declination), Airports with runways, ATS airways. Procedures load per airport (`load_procedures`).
  - `navaid(ident, near)` (a VOR co-located within 1 NM with a closer DME or NDB of the same identifier wins: its declination), `nearest_vor(position)`, `airports()`.
- `parse_procedures`: SID/STAR/APPTR/FINAL blocks, terminal points, per-layout leg fields for every path terminator (course, distance, theta, rho, boundary radial, fix role; see [../airac_format.md](../airac_format.md)).
- `build_flight_plan(RouteRequest)` handles:
  - departures: an IF `DER<rwy>` at the departure end of the runway on its true course (flown over: the first leg turns from it), then the SID's runway part, `ALL` part and enroute transition;
  - route strings with airway expansion in both directions, and DCT; after a SID the route joins its last fix (or direct, `airac.join`);
  - STAR transition, common and runway parts
  - approach transition and final; the final ends at its missed-approach point unless `missed_approach`
  - gate truncation and procedure-join merging; after a conditional leg the next IF is left to the route compiler
- Path terminator data (`PlanLeg::path`): true courses, headings, radials and hold inbound courses = magnetic + variation, with the variation from the request override, else the recommended navaid when it is a VOR, else the VOR nearest the airport (warning `airac.magnetic_variation` when it is over 100 NM away, or there is none). The published value and the variation are kept. Navaid positions for DME, radial and arc legs; FC distance, DME distance, AF radius and boundary radial, PI outbound/45-degree courses, limit and outbound distance.
- `altitude_window_from_code`: codes 1-4 to windows. FL datum at or above the transition altitude, otherwise QNH.
- Procedure turns get `PlanLeg::design_ground_speed`, as an FMS predicts it:
  - IAS is the most restrictive persisting speed limit, else 250 kt (300 kt above 10,000 ft); 210 kt on approach transitions and finals, and on a SID below 3,000 ft above the field.
  - TAS is estimated at the restriction altitude, plus `terminal_wind_margin_kt`.
- Marker-beacon `M` records are recognized and skipped.
- Final-approach angle: `Procedure::vertical_angle_deg` is the FINAL header's field 10 (e.g. `3.0`, 0 when none). The builder puts it on the FINAL leg that ends at the runway threshold (`RW...`, the MAPt) as `PlanLeg::vertical_angle`, falling back to the runway's `glidepath_deg` (Airports.txt `R` record).
