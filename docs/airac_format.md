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
| `Navaids.txt` | `IDENT,name,freq,?,?,range,lat,lon,elev,region,...` | ident, name, lat (7), lon (8), region (10) |
| `Airports.txt` | `A,ICAO,name,lat,lon,elev_ft,...` then `R,rwy,hdg,length_ft,width_ft,...,lat,lon,elev_ft,glidepath,...` | see `Airport`/`Runway` |
| `ATS.txt` | `A,AIRWAY,n` then `n` x `S,from,lat,lon,to,lat,lon,crs_in,crs_out,dist_nm` | all. One-way airways appear as separate `A` blocks with the same ident. |
| `proc/ICAO.txt` | `A`/`R` copies, `P,ident,lat,lon,...` terminal points, then blocks `SID\|STAR,name,qualifier,type`, `APPTR,name,runway,transition`, `FINAL,name,runway,...` followed by leg lines, blank line ends a block | see below |

The `._*` files are macOS AppleDouble metadata and are ignored.

## Procedure leg layouts (0 = leg type)

| Leg | ident | lat, lon | turn | navaid / centre | altitude code, alt1, alt2 | speed code, speed | fly-over |
|---|---|---|---|---|---|---|---|
| IF | 1 | 2, 3 | - | 4 | 7, 8, 9 | 10, 11 | - |
| TF, CF | 1 | 2, 3 | 4 | 5 | 10, 11, 12 | 13, 14 | 17 |
| DF | 1 | 2, 3 | 4 | 5 | 8, 9, 10 | 11, 12 | 15 |
| RF | 1 | 2, 3 | 4 | 5 (arc centre fix) | 8, 9, 10 | 11, 12 | - |

Field 16 of TF/CF is a fix role: 1 = IF/IAF, 2 = FAF, 3 = MAPt. Some airports
append a trailing RNP value (`0.1`). Other path terminators keep their type and
fix (where they have one). The route compiler then reports them as unsupported.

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
| alt 2 | at or above | Most frequent code (142k TF), which matches ARINC frequency. Used for STAR/approach floors and FAF altitudes. |
| alt 3 | at or below | 11k TF. SID windows pair it with code 2 (e.g. `TS628 3,9000` then `TS632 2,10000`). |
| alt 4 | between, alt1 = upper, alt2 = lower | Only code with alt2 nonzero (11,009 of 11,009), always alt1 > alt2. |
| speed 1 | at or below (IAS, kt) | Only nonzero speed code present, e.g. STAR "MAX 250/220 kt" points. |
| turn 1 / 2 | left / right | Holds and RF legs |

Altitudes are feet. A restriction is coded as a flight level (pressure
altitude, standard setting) when it is at or above the transition altitude of the
`RouteRequest`. Below that, it is a QNH altitude with the request's QNH. The
original text is kept in `AltitudeWindow::published`.

## Route requests

`airac::build_flight_plan` takes:

- `route`: `START AIRWAY FIX DCT FIX ...` The first fix is disambiguated by the following airway, then by proximity to the arrival airport. Later fixes are resolved by proximity to the previous one.
- `star`, `star_transition`, `runway`: concatenates the enroute transition, the common route (`ALL`) and the runway part (`07L`, or `07B` for parallel runways).
- `approach`, `approach_transition`: an `APPTR` block, then the `FINAL` block.
- `gate_fix`: truncates the plan after that fix.

Procedures joining at the current fix merge their restrictions into that fix.
A join elsewhere becomes a direct TF with an `airac.join` warning.

## Licensing note

This looks like a commercially licensed navdata cycle. The tests use a small
synthetic copy of the format in `tests/data/airac_mini`. The real-data test
skips when `airac/airac` is absent, so the cycle does not need to be committed.
