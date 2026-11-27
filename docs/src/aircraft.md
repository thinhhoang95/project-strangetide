# aircraft

- `AircraftModel` holds:
  - geometry and masses (OEW, MZFW, MLW, MTOW, fuel)
  - per-detent shifted polar, C_Lmax, minimum-speed ratio, structural limit, travel times and IAS calibration
  - gear and speedbrake increments (signed lift)
  - wave drag, buffet-onset table and maneuver reserve
  - per-engine thrust and fuel-flow tables with flat rating and spool lags
  - placards with basis (VMO, MMO, VFE, VLE, VLO extend/retract)
  - bank, response and load limits; actuator rates
- `aero_at(pos)` interpolates aerodynamics between detents. `vfe_for_position` never interpolates placards: the higher detent applies in transit.
- `cas_from_ias` / `ias_from_cas` and `stall_eas`.
- `max_climb_thrust`, `idle_thrust`, and `fuel_flow` (per engine at T/N, summed, sqrt-theta corrected).
- `validate_aircraft` checks physical relationships: mass ordering, decreasing VFE, idle below max climb, positive time constants, invertible calibration.
- `make_synthetic_twinjet()`: an A320-class placeholder, explicitly labelled synthetic.
- `make_b737_800_prior()`: a 737-800/CFM56-7B26 prior from public sources, uncalibrated (see `provenance`). Package: [data/aircraft/b737_800_prior.json](../../data/aircraft/b737_800_prior.json).
  - OpenAP geometry, masses and clean polar.
  - ICAO LTO fuel-flow fit with a Mach factor.
  - Nine flap detents with their placards.
- `approach_sequences`: the admissible flap/gear/speedbrake orders by step name (`"1"`, `"GEAR"`, `"SB+"`, ...). Validated: names exist and flaps extend monotonically. VFE must not increase with extension (equal values allowed).
