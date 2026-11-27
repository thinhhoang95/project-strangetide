#pragma once

// U.S. Standard Atmosphere 1976 (to 84.852 km geopotential) plus a hydrostatic
// non-standard column.
//
// Vertical coordinates are kept distinct:
//  * geometric height z above MSL (orthometric) - what the aircraft integrates
//    after subtracting the geoid undulation from ellipsoidal height;
//  * geopotential altitude H = r0 z / (r0 + z) - the coordinate in which the
//    standard layers are defined;
//  * pressure altitude Hp - the geopotential altitude at which the *standard*
//    atmosphere has the sampled ambient pressure. Flight levels use Hp.
//  * barometric (altimeter) altitude - Hp(p) - Hp(setting). With QNH it is the
//    published "altitude" basis of most terminal restrictions.

namespace strangetide::atmosphere {

double geopotential_from_geometric(double z);
double geometric_from_geopotential(double H);

struct IsaPoint {
    double T;  // K
    double p;  // Pa
};

// Standard atmosphere at geopotential altitude H (m). Extrapolates the first
// layer below MSL and the last layer above 84.852 km.
IsaPoint isa(double H);
double isa_temperature(double H);
double isa_pressure(double H);

// Inverse of isa_pressure: geopotential pressure altitude (m) for pressure p (Pa).
double pressure_altitude(double p);

// Altimeter reading (m) for ambient pressure p with altimeter setting p_set:
// the standard-lapse altitude above the p_set surface, Hp(p * p0 / p_set).
// With p_set = 101325 Pa this is the pressure altitude.
double baro_altitude(double p, double altimeter_setting);

// Ambient pressure (Pa) at which an altimeter set to p_set reads altitude h (m).
double pressure_at_baro_altitude(double h, double altimeter_setting);

struct Ambient {
    double p = 0;    // Pa
    double T = 0;    // K
    double rho = 0;  // kg/m^3
    double a = 0;    // speed of sound, m/s
};

Ambient ambient_from_pT(double p, double T);

// Horizontally uniform hydrostatic column: T(H) = T_isa(H) + dT and
// dp/dH = -p g0 / (R T(H)) integrated in closed form layer by layer from the
// stated MSL boundary pressure. With dT = 0 and p_msl = 101325 Pa this
// reproduces ISA exactly (the explicit standard-atmosphere fallback).
class AtmosphereColumn {
public:
    explicit AtmosphereColumn(double msl_pressure = 101325.0, double isa_deviation = 0.0);

    // Ambient state at geopotential altitude H above MSL.
    [[nodiscard]] Ambient at_geopotential(double H) const;
    // Ambient state at geometric height z above MSL.
    [[nodiscard]] Ambient at_geometric(double z) const { return at_geopotential(geopotential_from_geometric(z)); }

    [[nodiscard]] double msl_pressure() const { return p_msl_; }
    [[nodiscard]] double isa_deviation() const { return dT_; }

private:
    double p_msl_;
    double dT_;
    double base_p_[8]{};  // pressure at the base of each layer in this column
};

}  // namespace strangetide::atmosphere
