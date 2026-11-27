# airdata

- Impact pressure from Mach or CAS and back, subsonic plus Rayleigh supersonic, using `log1p`/`expm1`.
- `cas/mach/tas/eas` conversions and `speed_of_sound`. `dynamic_pressure` is kept distinct from impact pressure.
- `SpeedBasis {IAS, CAS, EAS, TAS, Mach, GroundSpeed}`. `AirDataState` holds every basis at one instant. `speed_in_basis`.
- IAS<->CAS needs the aircraft's per-configuration calibration (see [aircraft](aircraft.md)).
