# atmosphere

- `isa(H)`, `isa_pressure`, `isa_temperature`: USSA-1976 layers up to 84.852 km geopotential.
- `pressure_altitude(p)`: layer inversion with `expm1`.
- `baro_altitude(p, setting)`: the altimeter reading (QNH or standard). `pressure_at_baro_altitude` is its inverse.
- `geopotential_from_geometric` / `geometric_from_geopotential` (r0 = 6,356,766 m).
- `AtmosphereColumn(p_msl, dT)`: `T = T_isa(H) + dT`, closed-form hydrostatic pressure from the stated MSL boundary. Standard ISA is the default.
