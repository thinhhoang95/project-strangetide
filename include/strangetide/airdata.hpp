#pragma once

// Ideal isentropic pitot air data (kappa = 1.4) for subsonic and, for
// continuity, Rayleigh supersonic flow. Impact pressure qc is kept distinct
// from dynamic pressure q = rho V^2 / 2.
//
// IAS, CAS, EAS, TAS, Mach and ground speed are distinct quantities. IAS is
// related to CAS only through an aircraft- and configuration-specific
// calibration (see AircraftModel::cas_from_ias); this header never treats one
// as the other.

#include <optional>
#include <string_view>

namespace strangetide::airdata {

enum class SpeedBasis { IAS, CAS, EAS, TAS, Mach, GroundSpeed };

std::string_view to_string(SpeedBasis basis);
std::optional<SpeedBasis> parse_speed_basis(std::string_view text);

double speed_of_sound(double T);
double dynamic_pressure(double rho, double tas);

double impact_pressure_from_mach(double mach, double p);
double mach_from_impact_pressure(double qc, double p);

double impact_pressure_from_cas(double cas);
double cas_from_impact_pressure(double qc);

double cas_from_mach(double mach, double p);
double mach_from_cas(double cas, double p);

double tas_from_mach(double mach, double T);
double mach_from_tas(double tas, double T);

double cas_from_tas(double tas, double p, double T);
double tas_from_cas(double cas, double p, double T);

double eas_from_tas(double tas, double rho);
double tas_from_eas(double eas, double rho);

// Every speed basis evaluated at one instant. Speeds in m/s, Mach dimensionless.
struct AirDataState {
    double p = 0, T = 0, rho = 0, a = 0;
    double tas = 0, mach = 0, cas = 0, eas = 0, ias = 0;
    double qc = 0;                 // impact pressure, Pa
    double q = 0;                  // dynamic pressure, Pa
    double pressure_altitude = 0;  // geopotential m (standard atmosphere)
    double h_msl = 0;              // geometric height above MSL, m
    double ground_speed = 0;       // m/s
};

// The instantaneous value of a speed in the requested basis.
double speed_in_basis(const AirDataState& air, SpeedBasis basis);

}  // namespace strangetide::airdata
