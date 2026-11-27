#include "strangetide/airdata.hpp"

#include <cmath>

#include "strangetide/units.hpp"

namespace strangetide::airdata {

namespace {

// Rayleigh pitot formula constant: (qc/p + 1) = K M^7 / (7 M^2 - 1)^2.5 for M >= 1,
// with K = (6/5)^3.5 * (6/7)^2.5 * 7^2.5... written in its usual numeric form.
constexpr double kRayleigh = 166.92158009;
// qc/p at exactly M = 1 (both branches agree): 1.2^3.5 - 1
const double kQcOverPSonic = std::pow(1.2, 3.5) - 1.0;

// Subsonic: qc/p = (1 + 0.2 M^2)^3.5 - 1, with expm1/log1p for small M.
double qc_ratio_subsonic(double mach) { return std::expm1(3.5 * std::log1p(0.2 * mach * mach)); }

double qc_ratio(double mach) {
    if (mach < 1.0) return qc_ratio_subsonic(mach);
    const double m2 = mach * mach;
    return kRayleigh * std::pow(mach, 7.0) / std::pow(7.0 * m2 - 1.0, 2.5) - 1.0;
}

double mach_from_qc_ratio(double r) {
    if (r <= 0.0) return 0.0;
    if (r < kQcOverPSonic) return std::sqrt(5.0 * std::expm1(std::log1p(r) / 3.5));
    // Supersonic: fixed-point iteration M = 0.88128 sqrt((r+1) (1 - 1/(7M^2))^2.5)
    double m = 1.0;
    for (int i = 0; i < 60; ++i) {
        const double next = 0.881284758 * std::sqrt((r + 1.0) * std::pow(1.0 - 1.0 / (7.0 * m * m), 2.5));
        if (std::abs(next - m) < 1e-13) return next;
        m = next;
    }
    return m;
}

}  // namespace

std::string_view to_string(SpeedBasis basis) {
    switch (basis) {
        case SpeedBasis::IAS: return "IAS";
        case SpeedBasis::CAS: return "CAS";
        case SpeedBasis::EAS: return "EAS";
        case SpeedBasis::TAS: return "TAS";
        case SpeedBasis::Mach: return "Mach";
        case SpeedBasis::GroundSpeed: return "GS";
    }
    return "?";
}

std::optional<SpeedBasis> parse_speed_basis(std::string_view text) {
    if (text == "IAS") return SpeedBasis::IAS;
    if (text == "CAS") return SpeedBasis::CAS;
    if (text == "EAS") return SpeedBasis::EAS;
    if (text == "TAS") return SpeedBasis::TAS;
    if (text == "Mach" || text == "MACH" || text == "M") return SpeedBasis::Mach;
    if (text == "GS") return SpeedBasis::GroundSpeed;
    return std::nullopt;
}

double speed_of_sound(double T) { return std::sqrt(phys::kappa * phys::R_air * T); }

double dynamic_pressure(double rho, double tas) { return 0.5 * rho * tas * tas; }

double impact_pressure_from_mach(double mach, double p) { return p * qc_ratio(mach); }

double mach_from_impact_pressure(double qc, double p) { return mach_from_qc_ratio(qc / p); }

double impact_pressure_from_cas(double cas) { return phys::p0 * qc_ratio(cas / phys::a0); }

double cas_from_impact_pressure(double qc) { return phys::a0 * mach_from_qc_ratio(qc / phys::p0); }

double cas_from_mach(double mach, double p) { return cas_from_impact_pressure(impact_pressure_from_mach(mach, p)); }

double mach_from_cas(double cas, double p) { return mach_from_impact_pressure(impact_pressure_from_cas(cas), p); }

double tas_from_mach(double mach, double T) { return mach * speed_of_sound(T); }

double mach_from_tas(double tas, double T) { return tas / speed_of_sound(T); }

double cas_from_tas(double tas, double p, double T) { return cas_from_mach(mach_from_tas(tas, T), p); }

double tas_from_cas(double cas, double p, double T) { return tas_from_mach(mach_from_cas(cas, p), T); }

double eas_from_tas(double tas, double rho) { return tas * std::sqrt(rho / phys::rho0); }

double tas_from_eas(double eas, double rho) { return eas * std::sqrt(phys::rho0 / rho); }

double speed_in_basis(const AirDataState& air, SpeedBasis basis) {
    switch (basis) {
        case SpeedBasis::IAS: return air.ias;
        case SpeedBasis::CAS: return air.cas;
        case SpeedBasis::EAS: return air.eas;
        case SpeedBasis::TAS: return air.tas;
        case SpeedBasis::Mach: return air.mach;
        case SpeedBasis::GroundSpeed: return air.ground_speed;
    }
    return air.cas;
}

}  // namespace strangetide::airdata
