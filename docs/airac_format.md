# AIRAC text format (airac/airac)

The cycle in `airac/airac` (`Cycle.txt`: `2501,23JAN20FEB/25,...`) is a
comma-separated text navdata set. `src/airac.cpp` reads it. The layouts below
were taken from `ATS.explain.txt` and `Airports.explain.txt` where those exist.
The rest, mainly procedure leg fields and restriction codes, were **inferred from
the data**. The evidence is listed here so the inference can be checked against
the vendor's specification.

## Files

| File | Record | Fields used |
|---|---|---|
| `Waypoints.txt` | `IDENT,lat,lon,region` | all |
| `Navaids.txt` | `IDENT,name,freq,vor,dme,range,lat,lon,elev,region,?,?,declination,?` | ident, name, VOR flag (3), lat (6), lon (7), region (9), station declination (12, east +) |
| `Airports.txt` | `A,ICAO,name,lat,lon,elev_ft,...` then `R,rwy,hdg,length_ft,width_ft,ils,freq,ils_crs,lat,lon,elev_ft,glidepath,...` | see `Airport`/`Runway` |
| `ATS.txt` | `A,AIRWAY,n` then `n` x `S,from,lat,lon,to,lat,lon,crs_in,crs_out,dist_nm` | all. One-way airways appear as separate `A` blocks with the same ident. |
| `proc/ICAO.txt` | `A`/`R` copies, `P,ident,lat,lon,...` terminal points, then blocks `SID\|STAR,name,qualifier,type`, `APPTR,name,runway,transition`, `FINAL,name,runway,...` followed by leg lines, blank line ends a block | see below |

The `._*` files are macOS AppleDouble metadata and are ignored.

`Navaids.txt` field 3 is 1 for a VOR (NDBs, e.g. `1D,CHARLOTTETOWN,346.000,0,0,...`,
carry 0), field 4 for a DME. Field 12 is the station declination, east positive
(`AA,AUCKLAND,...,20.0,0.0`; `AKI,AKUREYRI,...,-12.0,0.0`; `TSH,...,-1.0`):
3,609 of 12,771 navaids are VORs, 267 VORs have 0.0.

## Procedure blocks

`SID,name,qualifier,type`: the type is the ARINC route type: 1 runway transition,
2 SID (here often a complete SID per runway, `SID,AC1P,07R,2`), 3 enroute
transition, 4/5/6 the RNAV runway transition, common route and enroute
transition. The qualifier is a runway (`07R`, `RW07R`, `07B` = both parallels),
`ALL` (common route) or a transition name. Counts: 56,450 SID, 42,753 STAR,
68,195 APPTR and 33,237 FINAL blocks in 16,127 airport files.

## Procedure leg layouts (0 = leg type)

| Leg | ident | lat, lon | turn | navaid | theta, rho | course | distance | altitude code, alt1, alt2 | speed code, speed | role | fly-over |
|---|---|---|---|---|---|---|---|---|---|---|---|
| IF | 1 | 2, 3 | - | 4 | 5, 6 | - | - | 7, 8, 9 | 10, 11 | 13 | - |
| TF, CF, FC, FD, PI | 1 | 2, 3 | 4 | 5 | 6, 7 | 8 | 9 | 10, 11, 12 | 13, 14 | 16 | 17 |
| CD, VD | (blank) | (0, 0) | 4 | 5 | 6, 7 | 8 | 9 (DME) | 10, 11, 12 | 13, 14 | - | - |
| DF | 1 | 2, 3 | 4 | 5 | - | - | - | 8, 9, 10 | 11, 12 | - | 15 |
| RF | 1 | 2, 3 | 4 | 5 (arc centre fix) | 7 = radius | - | - | 8, 9, 10 | 11, 12 | 14 | - |
| FA, FM | 1 | 2, 3 | 4 | 5 | 6, 7 | 8 | - | 9, 10, 11 | 12, 13 | - | - |
| AF | 1 (end fix) | 2, 3 | 4 | 5 (DME) | 6 = end radial, 7 = arc radius; 8 = boundary (start) radial | - | - | 9, 10, 11 | 12, 13 | - | - |
| CA, VA | - | - | 1 | - | - | 2 | - | 3, 4, 5 | 6, 7 | - | - |
| CI, VI, CR, VR | - | - | 1 | 2 | 3 = radial (CR/VR) | 4 | - | 5, 6, 7 | 8, 9 | - | - |
| VM | - | 1, 2 = the airport | 3 | - | - | 4 | - | 5, 6, 7 | 8, 9 | - | - |
| HM, HA, HF | 1 | 2, 3 | 4 | 5 | - | 8 = inbound course | 9 = leg distance | 10, 11, 12 | 13, 14 | - | - |

Courses, headings and radials (fields "course", "theta", "boundary") are
**magnetic**; the builder converts them to true (below). Field 16 of TF/CF is a
fix role: 1 = IF/IAF, 2 = FAF, 3 = MAPt (field 14 on RF: 208 of the 1,230 FINAL RF
legs carry one, 3 of them a MAPt; DF, AF, FA and FM records have no role field). Some airports append a trailing RNP
value (`0.1`). The layouts were verified over every procedure file:

| Inference | Evidence |
|---|---|
| Field counts | TF, CF, FC, FD, CD, VD, PI: 19; FA, FM, AF: 18; DF: 17; IF: 16; CI, VI, CR, VR, VM: 14; CA, VA: 12 (every record of each type). |
| theta/rho of a fix leg = magnetic bearing and distance of the fix from the navaid | AF (n = 15,863): theta - true bearing + declination: median 0.001 deg, 94.7 % within 0.5 deg (without the declination: median 5.0 deg); rho - distance: median 0.000 NM, 98.5 % within 0.5 NM. CF (n = 91,095): median 0.03 deg, 70.6 % within 0.5 deg (the rest name ILS or NDB "navaids"). |
| AF field 8 = magnetic boundary radial where the arc starts | n = 10,852 with a previous fix: field 8 + declination - bearing of the previous fix: median 0.011 deg, 86 % within 0.5 deg. |
| AF turn 1 = counter-clockwise, 2 = clockwise | from the boundary radial to theta: (1, ccw) 5,381, (2, cw) 5,421, other 50. |
| FD/CD/VD field 9 = DME distance | FD: field 7 = field 9 in 8,502 of 8,502; CD and VD: field 7 = 0, field 9 the distance (4,042 / 794). An FD's fix is its start (usually the station: theta = 0 in 6,957). |
| FC/FA/FD/FM fix = the start of the course | FC fix = previous fix in 4,171 of 4,540 (the rest start a block). |
| PI: field 8 = outbound course, theta = 45-degree leg course, turn = the 180-degree turn, rho = "remain within", field 9 = outbound distance | field 8 = theta + 45 sigma (sigma = +1 for turn 2) in 2,430 of 2,430; checked against the following CF (K2H0 N32-A: outbound 190 = reciprocal of inbound 010, PT leg 235, turn left). rho 10 NM in 2,231, 15 NM in 136; field 9 is 5.0 in every record. |
| CI/VI field 3 | always 0.0; the navaid (field 2) is blank in 18,716 of 20,638. |
| CR/VR: field 3 = radial, field 4 = course | e.g. EGLL `FD,BIG,...,272,9` then `CR,2,BIG,300.0,91.0`: a right turn onto 091 that meets R300. |
| VM fields 1-2 | the destination airport (KDFW `WILBR9`: 0.0 NM from KDFW) in 1,384 records, 0,0 in 6,852. Not used. |
| CA/VA altitude code | 2 (at or above) in 47,108 of 47,109. |

Counts in all files: TF 335,089, IF 149,588, CF 102,858, DF 51,802, CA 38,037,
HM 24,566, AF 15,863, CI 11,484, HF 9,216, VI 9,154, VA 9,072, FD 8,502, VM 8,236,
FC 4,540, RF 4,418, FA 4,180, CD 4,078, FM 3,734, PI 2,430, VD 794, CR 706, VR 235, HA 147.

## Magnetic variation

true = magnetic + variation (east positive). The builder uses, per leg:

1. `RouteRequest::magnetic_variation_deg` when set (the scenario's `magnetic_variation`);
2. the station declination of the leg's recommended navaid when it is a VOR;
3. else the declination of the VOR nearest the procedure's airport.

Holds use the same rule for their inbound course (the old "magnetic used as
true" shortcut is gone). Evidence: published CF courses against the true
geodesic course from the previous fix, over the 38,491 CF legs whose published
distance matches the fix-to-fix distance within 0.15 NM (so the start is on the
course), residual = published - true + declination:

| Variation used | median abs | within 0.5 / 1 / 2 deg | mean |
|---|---|---|---|
| none | 5.0 deg | 5.7 / 11.2 / 21.3 % | -1.44 |
| recommended VOR (19,280 legs that name one) | 0.16 deg | 76.0 / 88.7 / 94.2 % | +0.31 |
| nearest VOR to the airport | 0.29 deg | 64.1 / 78.8 / 87.4 % | +0.50 |
| nearest VOR to the fix | 0.29 deg | 63.8 / 78.6 / 87.2 % | +0.51 |
| **policy** (recommended VOR, else nearest to the airport) | 0.28 deg | 64.6 / 79.1 / 87.3 % | +0.55 |

The sign is confirmed (the residual is centred on zero only when the east-positive
declination is added). The first leg of 23,187 SIDs (CA/VA on the runway course)
against the runway's true bearing: median 0.39 deg, 77 % within 1 deg. Station
declinations are as old as the stations: the tail (p90 2.7 deg) is mostly stale
values (SFO: 17 E in the file, about 13 E now), which is why a CF whose start lies
within `CompileOptions::course_alignment_deg` (5 deg) of its course is flown fix to
fix. A world magnetic model would remove this tail; its coefficients were not used.

A `FINAL` header is `FINAL,name,runway,type,?,frequency,navaid,course,?,?,angle`:
field 10 is the vertical path (or glidepath) angle in degrees, e.g. `3.0`, and
0 when none (inferred: 2.5-5.5 on ILS, LOC, RNAV and VOR finals of a sample of
4000 airports, 3.0 most often). The builder puts it on the leg ending at the
runway threshold, else the runway's `R` record glidepath.

## Restriction codes (inferred)

| Code | Meaning | Evidence |
|---|---|---|
| alt 0 | none | |
| alt 1 | at | 37k TF uses. Missed-approach "climb to" and MAPt altitudes use it. |
| alt 2 | at or above | Most frequent code (142k TF), which matches ARINC frequency. Used for STAR/approach floors and FAF altitudes; CA/FA/VA terminations. |
| alt 3 | at or below | 11k TF. SID windows pair it with code 2 (e.g. `TS628 3,9000` then `TS632 2,10000`). |
| alt 4 | between, alt1 = upper, alt2 = lower | Only code with alt2 nonzero (11,009 of 11,009), always alt1 > alt2. |
| speed 1 | at or below (IAS, kt) | Only nonzero speed code present, e.g. STAR "MAX 250/220 kt" points. |
| turn 1 / 2 | left / right | Holds, RF and AF legs, PI (the 180-degree turn) |

Altitudes are feet. A restriction is coded as a flight level (pressure
altitude, standard setting) when it is at or above the transition altitude of the
`RouteRequest`. Below that, it is a QNH altitude with the request's QNH. The
original text is kept in `AltitudeWindow::published`.

## Route requests

`airac::build_flight_plan` takes:

- `departure_airport`, `departure_runway`, `sid`, `sid_transition`: the plan
  starts with an IF `DER<rwy>` at the departure end of the runway (the opposite
  threshold, else the threshold plus the runway length) on the runway's true
  course (`PlanLeg::path.course_deg`), then the SID's runway part, `ALL` part and
  enroute transition.
- `route`: `START AIRWAY FIX DCT FIX ...` The first fix is disambiguated by the following airway, then by proximity to the arrival airport (after a SID: to the SID's last fix). Later fixes are resolved by proximity to the previous one.
- `star`, `star_transition`, `runway`: concatenates the enroute transition, the common route (`ALL`) and the runway part (`07L`, or `07B` for parallel runways).
- `approach`, `approach_transition`: an `APPTR` block, then the `FINAL` block. The
  FINAL ends at its missed-approach point (role 3) unless `missed_approach`.
- `gate_fix`: truncates the plan after that fix.
- `magnetic_variation_deg`: overrides the variation of every procedure leg.

Procedures joining at the current fix merge their restrictions into that fix.
A join elsewhere becomes a direct TF with an `airac.join` warning. After a leg
that does not end at a fix (CI, VI, VM, ...) the next block's IF stays an IF and
the route compiler joins it direct. A transition ending with an intercept or a
procedure turn joins the final's course.

## Licensing note

This looks like a commercially licensed navdata cycle. The tests use a small
synthetic copy of the format in `tests/data/airac_mini`. The real-data test
skips when `airac/airac` is absent, so the cycle does not need to be committed.
