# vnav

VNAV PATH: the FMS vertical path of a descent (Boeing VNAV PATH, Airbus managed DES). `DescentMode::Path` is the default; `Speed` keeps the idle, speed-on-pitch descent from a scheduled TOD.

- `required_air_gamma(path_angle, tas, wind_along, wind_up)`: the air-relative gamma that flies a ground-referenced path angle, solving `h_dot = V_g,along tan(path)` with `V_g,along = V cos(gamma) + w_along` (plan section 5 fixture).
- `VerticalPath`: points (station, pressure altitude, planned CAS, interval kind, idle thrust or not), segments, restrictions with the path altitude at each fix, markers (`T/D`, `SPD`, `DECEL`, `E/D`), the TOD and deceleration point, builder notes.
  - Queries: `altitude_at`, `gradient_at`, `cas_at`, `kind_at`, `idle_at`, `next_pin_after`.
  - Kinds: `idle`, `decel`, `geometric`, `level`, `final`, `cruise` (before the TOD).
- Vertical reference: pressure altitude H(s), piecewise linear in the station.
  - Each restriction keeps its own datum and is converted at its fix: FL directly, QNH through its own setting (exact: both are functions of static pressure), MSL/ellipsoidal through the predicted weather.
  - A segment spanning the transition altitude is one straight line in pressure altitude; its QNH slope differs by the ratio of ISA temperatures (well under 1 %) and both ends meet their restrictions in their own datums.
  - Angles are barometric (as an FMS shows and a baro-VNAV approach flies); `geometric_angle` is corrected by T / T_ISA. The guidance flies the geometric vertical speed.
- `build_vertical_path(context, reason)`, backward from the end, energy-exact with predicted wind, temperature, mass and idle thrust (1 NM steps, Heun):
  - end: the end window's centre (one-sided: 50 ft inside); an AT end at its value;
  - with a configuration to fly: 15 s level at the approach speed, then the approach deceleration at the planned rate (`GuidanceGains::speed_constraint_decel`, a TAS rate: × CAS/TAS for the CAS lost during an actuator's travel) with the drag of the configuration out at each speed (a step counts once its actuator has arrived); where it meets the clean schedule is the deceleration point;
  - idle segments at the guidance's own clean speed target (CAS/Mach, 250 kt below 10,000 ft with its deceleration ending 1000 ft above, restrictions ahead, caps persisting at each station);
  - deceleration segments where that target drops faster than the planned rate: idle, shallower, level when descending cannot supply the deceleration;
  - a cruise speed above the path's speed at the TOD (a low cruise below the crossover, e.g. 290 kt for a 250 kt descent): a second pass plans that deceleration from the first pass's TOD at the planned rate (the schedule term becomes max(descent schedule, ramp), caps still applying), which gives a shallower start and an earlier TOD;
  - holds are level; `PlanLeg::vertical_angle` fixes its leg's angle; a level step keeps its geometric height unless the isobaric surface moves (`level_height`: one weather sample, then `height_of` across a horizontal pressure gradient);
  - a restriction the idle path misses is pinned (50 ft inside a one-sided bound, an AT at its value, a window narrower than 100 ft at its centre) and the stretch back to the previous pin is re-laid as one geometric line (level holds and final angles keep their shape; a final angle gives way if nothing else can move); a restriction in between that the line misses is pinned first;
  - a geometric interval is flown at idle (`idle`) when it loses energy faster than idle does (drag required), else the autothrust holds the speed;
  - the TOD is where the path reaches the cruise level (once descending, the present altitude); an "at or below" window below it after the top of climb pulls the TOD earlier and leaves a level segment from that fix to the descent below; before the top of climb (3.5 NM per 1000 ft still to climb) such windows are climb constraints;
  - such a window also makes the path when the end has no upper bound below the cruise level: the path then ends level at the lowest such pin (it never climbs back); still climbing (`PathBuildContext::present_altitude` below the cruise level), a window at or above the present altitude stays a climb constraint;
  - an upstream ceiling below the end altitude flattens the path to the end altitude (note), keeping the stations ordered;
  - windows at one fix are intersected with their tolerances: nominally disjoint but overlapping within tolerance, they pin at the centre of the overlap (an AT); disjoint even with tolerance, they are dropped with a note;
  - notes: a restriction the path misses, a climb the path would need, contradictory windows.
- `kPathDeviationReference` (200 ft): `vnav.path_deviation` is this less |deviation| while the path is tracked (informational).
