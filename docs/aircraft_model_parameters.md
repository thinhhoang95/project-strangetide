# Aircraft performance model: parameter reference

Every value one aircraft performance package must provide. A package is a JSON file with schema `strangetide.aircraft/1`, loaded with `load_aircraft_file` or referenced from a scenario (`"aircraft": "path/to/package.json"`). The C++ structure is `AircraftModel` in [include/strangetide/aircraft.hpp](../include/strangetide/aircraft.hpp); the parser is [src/aircraft_io.cpp](../src/aircraft_io.cpp).

- **Template:** `strangetide aircraft-dump OUT.json --model b737-800-prior` writes a complete package to start from (the default `--model synthetic` writes the synthetic twinjet). The 737-800 prior is checked in as [data/aircraft/b737_800_prior.json](../data/aircraft/b737_800_prior.json).
- **Units:** every dimensional number is `{"value": 250, "unit": "kt"}`; a bare number is an error. Dimensionless coefficients (drag and lift coefficients, ratios, load factors) are plain numbers. Accepted units are listed in [src/quantity.md](src/quantity.md).
- **Validation:** loading runs schema checks, then the physical checks of `validate_aircraft`. Either failure stops the load with a diagnostic naming the field.

**Count:** 52 fields for the aircraft as a whole (8 of them metadata, 4 of them tables), plus 11 per flap detent.
- The 9-detent 737-800 prior therefore has at most 52 + 9 × 11 = 151 entries. The clean detent needs no VFE or travel times, and the calibration table is optional.
- Two fields are parsed and validated but not yet used (see [Parsed but not yet used](#parsed-but-not-yet-used)).

---

## 1. Metadata (top level)

| Key | Type | Required | Meaning |
|---|---|---|---|
| `schema` | string | yes | Must be `"strangetide.aircraft/1"`. |
| `id` | string | yes | Short identifier; appears in every result as the model version (`id@version`). |
| `name` | string | no | Human-readable name. |
| `airframe` | string | no | Airframe variant (e.g. "B737-800, winglets"). |
| `engine_variant` | string | no | Engine type and rating (e.g. "2x CFM56-7B26 (116.99 kN)"). |
| `version` | string | no | Package version; part of every result's model version. |
| `provenance` | string | no | Where each group of numbers comes from, and how far it is validated. Recommended. |
| `synthetic` | bool | no (default `true`) | `true` for invented data; set `false` only for packages built from type data. |

## 2. Geometry (`geometry`)

| Key | Unit | Required | Used for | Check |
|---|---|---|---|---|
| `wing_area` | area (m², ft²) | yes | Reference area for every coefficient: lift, drag, stall speed, buffet. | > 0 |
| `wing_span` | length | yes | Aspect ratio (a plausibility check only). | > 0; warning if the aspect ratio is outside 4–16 |

## 3. Masses (`mass`)

| Key | Unit | Required | Meaning | Check |
|---|---|---|---|---|
| `oew` | mass | yes | Operating empty weight. ZFW = OEW + payload under the dataset's loading convention. | 0 < OEW < MZFW |
| `mzfw` | mass | yes | Maximum zero-fuel weight. | MZFW ≤ MLW |
| `mtow` | mass | yes | Maximum take-off weight; caps the initial mass and planned fuel. | MLW ≤ MTOW |
| `mlw` | mass | yes | Maximum landing weight; checked at an approach gate (`mass.landing` margin). | — |
| `max_fuel` | mass | yes | Usable fuel capacity (volume × density). | > 0 |

## 4. Aerodynamics (`aerodynamics`)

### 4a. Per flap detent (`aerodynamics.flaps`, an array)

One entry per detent, **clean first**, in extension order. Flap position is continuous in detent units (0 = clean, k = detent k). Aerodynamic coefficients interpolate linearly between detents; placards do not (in transit the higher detent's VFE applies).

| Key | Unit | Required | Meaning | Check |
|---|---|---|---|---|
| `name` | string | yes | Detent label as published (`"0"`, `"1"`, … `"FULL"` or `"40"`). Scenarios and approach sequences refer to it. | — |
| `cd_min` | — | yes | Drag coefficient at the minimum of the shifted polar. This is not zero-lift drag. | > 0 |
| `cl_at_cd_min` | — | yes | Lift coefficient at minimum drag (the polar's shift). | — |
| `k_induced` | — | yes | Induced-drag factor of the polar. | > 0 |
| `cl_max` | — | yes | 1 g maximum lift coefficient (sets the stall speed and the lift limit). | > 0; warning if it decreases with extension |
| `min_speed_ratio` | — | yes | Minimum operating speed ÷ 1 g stall speed (e.g. 1.23–1.30). Guidance never targets below it; the `envelope.min_speed` margin checks it. | ≥ 1 |
| `n_struct_max` | — | yes | Positive structural load limit in this configuration (e.g. 2.5 clean, 2.0 flaps). | > 1 |
| `vfe` | placard | for every detent after clean | Flap placard for this detent (see [placards](#6-limits-and-envelope-limits)). | All VFE share one basis and do not increase with extension |
| `extend_time` | time | for every detent after clean | Travel from the previous detent into this one. | > 0 |
| `retract_time` | time | for every detent after clean | Travel from this detent back to the previous one. | > 0 |
| `ias_correction` | 1-D table | no (default: IAS = CAS) | Position-error calibration: CAS − IAS (speed) vs IAS (speed). | CAS must increase with IAS (invertible) |

### 4b. Whole aircraft

| Key | Unit | Required | Meaning | Check |
|---|---|---|---|---|
| `cd_gear` | — | yes | Drag increment with the gear fully down; scales with gear position. | ≥ 0 |
| `cd_speedbrake` | — | yes | Drag increment at full speedbrake; scales with deployment. | ≥ 0 |
| `cl_speedbrake` | — | yes | Lift increment at full speedbrake. Negative: it lowers C_Lmax and buffet onset. | ≤ 0 |
| `speedbrake_max_flap_detent` | detent name | yes | Speedbrake not permitted with flaps beyond this detent (the sequencer retracts it first). | Must name a detent |
| `wave_drag.mcrit_0` | — | no (0.8) | Critical Mach at C_L = 0: M_crit = mcrit_0 − mcrit_cl_slope · C_L. | 0 < x < 1.2 |
| `wave_drag.mcrit_cl_slope` | — | no (0.1) | Reduction of M_crit per unit C_L. | — |
| `wave_drag.factor` | — | no (20) | C_D,wave = factor · max(0, M − M_crit)⁴. | ≥ 0 |
| `buffet_onset_cl` | 1-D table | yes | Raw (no margin) clean 1 g buffet-onset C_L vs Mach. | Ordered axis, positive values |
| `maneuver_reserve_g` | — | yes | Buffet reserve required in cruise (e.g. 1.3 g); the `envelope.buffet_reserve` margin. | ≥ 1 |

**Drag model used by the dynamics:** C_D = cd_min + k_induced (C_L,wing − cl_at_cd_min)² + wave drag + cd_gear · gear + cd_speedbrake · speedbrake. The detent values are interpolated at the actual flap position; C_L,wing excludes the speedbrake lift increment.

## 5. Engines (`engines`)

All tables are **per engine, ISA**; totals are summed over `count` engines. Table format: `{"unit": ..., "axes": [{"name", "unit", "values"}, ...], "values": [...]}`, with values row-major and the last axis fastest. Lookups interpolate multilinearly; leaving the grid is flagged as `model.table_domain`.

| Key | Unit / axes | Required | Meaning | Check |
|---|---|---|---|---|
| `count` | number | yes | Number of engines. | ≥ 1 |
| `max_climb_thrust` | force vs (pressure altitude [length], Mach) | yes | Maximum climb thrust per engine at ISA. | Positive; above idle at every grid point |
| `idle_thrust` | force vs (pressure altitude, Mach) | yes | Flight idle thrust per engine (descent). | ≥ 0 |
| `fuel_flow` | mass flow vs (pressure altitude, Mach, thrust per engine [force]) | yes | Fuel flow per engine at ISA, at the actual thrust per engine. At non-ISA temperatures it is scaled by √(T/T_ISA). | ≥ 0; increasing with thrust |
| `flat_rating_isa_dev` | temperature delta (K) | yes | ISA deviation up to which max climb thrust is flat-rated. | — |
| `thrust_lapse_per_K` | — (fraction per K) | yes | Max-climb-thrust loss per K above the flat rating. | ≥ 0 |
| `spool_tau_up` | time | yes | First-order spool-up time constant. | > 0 |
| `spool_tau_down` | time | yes | First-order spool-down time constant. | > 0 |

- **Grid coverage:** cover the whole envelope you will fly. Pressure altitude should run from below sea level to the ceiling, Mach from 0 to above MMO. Fuel flow needs thrust per engine from 0 to above maximum climb thrust at sea level.

## 6. Limits and envelope (`limits`)

A **placard** is `{"value", "unit", "basis"}` with basis `IAS`, `CAS`, `EAS`, `TAS` or `Mach` (Mach uses `"unit": "mach"`). It is checked in its own basis; IAS placards go through the configuration's `ias_correction`.

| Key | Unit | Required | Meaning | Check |
|---|---|---|---|---|
| `vmo` | placard | yes | Maximum operating speed. | Required, > 0 |
| `mmo` | placard (Mach) | yes | Maximum operating Mach. | Mach basis, 0 < x < 1.2 |
| `vle` | placard | yes | Maximum speed with the gear extended. | Required |
| `vlo_extend` | placard | yes | Maximum speed while the gear is extending. | Required |
| `vlo_retract` | placard | yes | Maximum speed while the gear is retracting. | Required |
| `vspeedbrake` | placard | no | Speedbrake placard. | Parsed only (see below) |
| `max_operating_pressure_altitude` | length | yes | Certified ceiling; the `envelope.ceiling` margin and the top of the automatic cruise level. | > 0 |
| `bank_max_cmd` | angle | yes | Bank limit guidance may command (e.g. 25°). | 0 < cmd ≤ phys |
| `bank_max_phys` | angle | yes | Envelope bank limit (`envelope.bank` margin). | < 80° |
| `roll_rate_max` | angular rate | yes | Maximum roll rate. | > 0 |
| `tau_bank` | time | yes | Bank response time constant. | > 0 |
| `tau_gamma` | time | yes | Flight-path-angle response time constant (also used for thrust anticipation). | > 0 |
| `n_cmd_min` | — | yes | Lowest load factor guidance commands (e.g. 0.8). | < 1 |
| `n_cmd_max` | — | yes | Highest load factor guidance commands (e.g. 1.2). | > 1 |
| `n_struct_min` | — | yes | Negative structural load limit (e.g. −1). | < `n_cmd_min` |

## 7. Actuators (`actuators`)

| Key | Unit | Required | Meaning | Check |
|---|---|---|---|---|
| `gear_extend_time` | time | yes | Full gear extension time. | > 0 |
| `gear_retract_time` | time | yes | Full gear retraction time. | > 0 |
| `speedbrake_extend_rate` | rate (1/s) | yes | Speedbrake travel, fraction of full per second, extending. | > 0 |
| `speedbrake_retract_rate` | rate (1/s) | yes | Same, retracting. | > 0 |

Flap travel times are per detent (section 4a).

## 8. Approach configuration sequences (`approach_sequences`, optional)

An array of admissible orders in which the approach configuration is set; the optimizer chooses among them. Each sequence is an array of steps: a flap detent name, `"GEAR"`, `"SB+"` (speedbrake out) or `"SB-"`. Flap steps must extend monotonically. If absent, defaults are generated from the detent list. The 737-800 prior uses:

```json
[["1","5","GEAR","15"], ["1","5","15","GEAR"], ["1","5","10","15","GEAR"], ["SB+","1","5","GEAR","15"]]
```

---

## Parsed but not yet used

- `limits.vspeedbrake` — read and written, but no margin or guidance uses it yet.
- `limits.n_struct_min` — validated against `n_cmd_min`; no negative-g margin is evaluated yet (commanded load factors stay above `n_cmd_min`).

## What drives accuracy most

For fuel and time, roughly in order of influence:
1. **Clean polar** (`cd_min`, `k_induced`, `cl_at_cd_min`) and **wave drag** at cruise Mach.
2. **`fuel_flow`** over cruise thrust levels (the specific fuel consumption).
3. **`max_climb_thrust`** lapse with altitude and Mach (climb time and fuel, time to top of climb).
4. **`idle_thrust`** and the drag of flaps, gear and speedbrake (descent gradient, deceleration distance).
5. **`cl_max`** and **`min_speed_ratio`** per detent (minimum speeds, deceleration schedule).
6. **`buffet_onset_cl`** (the cruise ceiling at heavy mass).

Typical sources:
- AFM or FCOM limitations: placards, masses, ceiling.
- FPPM or BADA-type performance tables: drag, thrust and fuel flow (check the licence before redistributing).
- Engine-maker or ICAO data: fuel flow.
- Recorded flight data, for calibration.

The checked-in 737-800 prior fills groups 1–3 from public OpenAP and ICAO data and estimates the rest; it is not calibrated (see its `provenance`).
