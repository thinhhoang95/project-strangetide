#pragma once

// Aircraft performance package: geometry, masses, configuration-dependent
// aerodynamics, installed engines (per-engine tables), placards with their
// published speed basis, actuator travel times and guidance/response limits.
//
// Conventions
//  * Flap position is continuous in "detent units": 0 = first detent (clean),
//    k = detent k. Aerodynamic coefficients interpolate between detents (they
//    are physical); placards never do - in transit the more restrictive
//    (higher-detent) placard applies.
//  * Engine tables are per engine at ISA, indexed by pressure altitude, Mach
//    and (for fuel flow) thrust per engine. Totals are summed over engines.
//  * The shifted drag polar is C_D = C_Dmin + k (C_L,wing - C_L,mindrag)^2,
//    where C_Dmin is the baseline at the polar minimum (not zero-lift drag).

#include <optional>
#include <string>
#include <vector>

#include "strangetide/airdata.hpp"
#include "strangetide/diagnostics.hpp"
#include "strangetide/table.hpp"
#include "strangetide/units.hpp"

namespace strangetide {

struct SpeedPlacard {
    double value = kInf;  // m/s, or Mach number when basis == Mach
    airdata::SpeedBasis basis = airdata::SpeedBasis::IAS;

    [[nodiscard]] bool active() const { return value < 1e100; }
    // Signed margin (limit - actual) in the placard's own basis.
    [[nodiscard]] double margin(const airdata::AirDataState& air) const;
};

struct FlapDetent {
    std::string name;
    double cd_min = 0;           // drag coefficient at the minimum of the shifted polar
    double cl_at_cd_min = 0;     // lift coefficient at minimum drag
    double k_induced = 0;        // induced drag factor
    double cl_max = 0;           // 1 g maximum lift coefficient
    double min_speed_ratio = 1;  // minimum operating speed / 1 g stall speed
    SpeedPlacard vfe;            // max speed with flaps beyond the previous detent
    double extend_time = 0;      // s, travel from the previous detent into this one
    double retract_time = 0;     // s, travel from this detent back to the previous one
    double n_struct_max = 2.5;   // structural positive load limit
    Table ias_correction;        // CAS - IAS (m/s) vs IAS (m/s); empty = zero correction
};

struct EngineModel {
    int count = 2;
    Table max_climb_thrust;            // N per engine vs (pressure altitude m, Mach), ISA
    Table idle_thrust;                 // N per engine vs (pressure altitude m, Mach)
    Table fuel_flow;                   // kg/s per engine vs (pressure altitude m, Mach, N per engine), ISA
    double flat_rating_isa_dev = 15;   // K
    double thrust_lapse_per_K = 0.01;  // fraction of max climb thrust lost per K above flat rating
    double spool_tau_up = 4;           // s
    double spool_tau_down = 3;         // s
};

struct AircraftModel {
    // Metadata and provenance
    std::string id;
    std::string name;
    std::string airframe;
    std::string engine_variant;
    std::string version;
    std::string provenance;
    bool synthetic = true;

    // Geometry
    double wing_area = 0;  // m^2
    double wing_span = 0;  // m

    // Masses (kg). Zero-fuel mass = OEW + payload under the dataset's loading convention.
    double oew = 0, mzfw = 0, mtow = 0, mlw = 0, max_fuel = 0;

    // Aerodynamics
    std::vector<FlapDetent> flaps;
    double cd_gear = 0;                  // drag increment with gear fully extended
    double cd_speedbrake = 0;            // drag increment at full speedbrake
    double cl_speedbrake = 0;            // lift increment at full speedbrake (negative)
    int speedbrake_max_flap_detent = 0;  // speedbrake not permitted with flaps beyond this detent
    double mcrit_0 = 0.8;                // wave drag: M_crit = mcrit_0 - mcrit_cl_slope * C_L
    double mcrit_cl_slope = 0.1;
    double wave_drag_factor = 20.0;      // C_Dw = factor * max(0, M - M_crit)^4
    Table buffet_onset_cl;               // raw (no margin) clean buffet-onset C_L vs Mach
    double maneuver_reserve_g = 1.3;     // separately specified buffet reserve for cruise

    EngineModel engines;

    // Placards and envelope
    SpeedPlacard vmo, mmo, vle, vlo_extend, vlo_retract, vspeedbrake;
    double max_operating_pressure_altitude = 0;  // m

    // Guidance and response
    double bank_max_cmd = 25 * units::deg;   // commanded bank limit
    double bank_max_phys = 33 * units::deg;  // envelope bank limit
    double roll_rate_max = 7 * units::deg;   // rad/s
    double tau_bank = 1.5;                   // s
    double tau_gamma = 3.0;                  // s
    double n_cmd_min = 0.8, n_cmd_max = 1.2; // commanded load factor limits
    double n_struct_min = -1.0;

    // Actuators
    double gear_extend_time = 10;           // s
    double gear_retract_time = 8;           // s
    double speedbrake_extend_rate = 0.3;    // fraction per s
    double speedbrake_retract_rate = 0.2;   // fraction per s

    // Admissible approach configuration sequences. Each step is a flap detent
    // name, "GEAR", "SB+" (speedbrake extend) or "SB-". Empty: a default is generated.
    std::vector<std::vector<std::string>> approach_sequences;

    // ---- derived quantities ----
    [[nodiscard]] double aspect_ratio() const { return wing_span * wing_span / wing_area; }
    [[nodiscard]] int detent_count() const { return static_cast<int>(flaps.size()); }
    [[nodiscard]] int detent_index(const std::string& name) const;  // -1 if unknown

    struct AeroCoeffs {
        double cd_min, cl_at_cd_min, k_induced, cl_max, min_speed_ratio, n_struct_max;
    };
    [[nodiscard]] AeroCoeffs aero_at(double flap_position) const;

    // Placard applicable to the actual flap position (no interpolation).
    [[nodiscard]] const SpeedPlacard& vfe_for_position(double flap_position) const;

    // IAS <-> CAS through the position-error calibration of the actual configuration.
    [[nodiscard]] double cas_from_ias(double ias, double flap_position) const;
    [[nodiscard]] double ias_from_cas(double cas, double flap_position) const;

    // 1 g stall speed (EAS) for the configuration and mass at load factor n.
    [[nodiscard]] double stall_eas(double mass, double flap_position, double n = 1.0) const;

    // Total installed thrust/fuel flow. isa_dev in K, ambient_T in K.
    [[nodiscard]] double max_climb_thrust(double pressure_altitude, double mach, double isa_dev,
                                          bool* out_of_domain = nullptr) const;
    [[nodiscard]] double idle_thrust(double pressure_altitude, double mach, bool* out_of_domain = nullptr) const;
    [[nodiscard]] double fuel_flow(double total_thrust, double pressure_altitude, double mach, double ambient_T,
                                   bool* out_of_domain = nullptr) const;

    // Raw buffet-onset load factor available at dynamic pressure q and mass.
    [[nodiscard]] double buffet_load_factor(double q, double mach, double mass, bool* ood = nullptr) const;
};

// Physical validation beyond the parser: ordered axes, matching dimensions,
// positive time constants, decreasing flap placards, consistent ratings.
void validate_aircraft(const AircraftModel& ac, Diagnostics& diags);

// Synthetic A320-class twinjet for fixtures and demos. Clearly labelled as
// synthetic: its coefficients are engineering placeholders, not type data.
AircraftModel make_synthetic_twinjet();

// Boeing 737-800 / CFM56-7B26 prior built only from public sources: OpenAP
// (LGPL-3.0) geometry, masses and clean drag polar; ICAO engine emissions
// databank LTO fuel flows; TCDS-style placards. Flap increments, buffet
// boundary and transient constants are engineering estimates. Uncalibrated:
// suitable for method checks, not for accuracy claims.
AircraftModel make_b737_800_prior();

// JSON package I/O (unit-explicit). Returns nullopt with diagnostics on failure.
std::optional<AircraftModel> load_aircraft_file(const std::string& path, Diagnostics& diags);
std::optional<AircraftModel> parse_aircraft_json(const std::string& text, Diagnostics& diags);
std::string aircraft_to_json(const AircraftModel& ac);

}  // namespace strangetide
