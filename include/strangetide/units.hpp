#pragma once

// Physical constants and unit conversions. Everything inside the library is SI
// (m, s, kg, N, Pa, K, rad). Conversions happen only at I/O boundaries.

#include <cmath>
#include <limits>
#include <numbers>

namespace strangetide {

namespace units {
inline constexpr double pi = std::numbers::pi;
inline constexpr double deg = pi / 180.0;        // rad per degree
inline constexpr double ft = 0.3048;             // m per international foot
inline constexpr double nm = 1852.0;             // m per nautical mile
inline constexpr double kt = 1852.0 / 3600.0;    // (m/s) per knot
inline constexpr double fpm = 0.3048 / 60.0;     // (m/s) per ft/min
inline constexpr double lb = 0.45359237;         // kg per pound mass
inline constexpr double lbf = 4.4482216152605;   // N per pound force
inline constexpr double hpa = 100.0;             // Pa per hectopascal
inline constexpr double inhg = 3386.389;         // Pa per inch of mercury
}  // namespace units

namespace phys {
inline constexpr double g0 = 9.80665;            // standard gravity, m/s^2
inline constexpr double R_air = 287.05287;       // specific gas constant of dry air, J/(kg K)
inline constexpr double kappa = 1.4;             // ratio of specific heats
inline constexpr double T0 = 288.15;             // ISA sea-level temperature, K
inline constexpr double p0 = 101325.0;           // ISA sea-level pressure, Pa
inline constexpr double rho0 = p0 / (R_air * T0); // ISA sea-level density, kg/m^3
inline const double a0 = std::sqrt(kappa * R_air * T0);  // ISA sea-level speed of sound, m/s
inline constexpr double r0_geopotential = 6356766.0;     // Earth radius for geopotential conversion, m
}  // namespace phys

inline constexpr double kInf = 1e300;  // finite stand-in for an unbounded limit
inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

}  // namespace strangetide
