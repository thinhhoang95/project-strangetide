#include "strangetide/atmosphere.hpp"

#include <algorithm>
#include <cmath>

#include "strangetide/units.hpp"

namespace strangetide::atmosphere {

namespace {

constexpr int kLayers = 7;
// Base geopotential altitudes (m), lapse rates (K/m) and base temperatures (K).
constexpr double kBaseH[kLayers + 1] = {0.0, 11000.0, 20000.0, 32000.0, 47000.0, 51000.0, 71000.0, 84852.0};
constexpr double kLapse[kLayers] = {-0.0065, 0.0, 0.0010, 0.0028, 0.0, -0.0028, -0.0020};

constexpr double kBaseT[kLayers + 1] = {
    288.15,
    288.15 - 0.0065 * 11000.0,                      // 216.65
    216.65,                                          // isothermal
    216.65 + 0.0010 * 12000.0,                       // 228.65
    228.65 + 0.0028 * 15000.0,                       // 270.65
    270.65,                                          // isothermal
    270.65 - 0.0028 * 20000.0,                       // 214.65
    214.65 - 0.0020 * 13852.0,                       // 186.946
};

constexpr double kGOverR = phys::g0 / phys::R_air;

int layer_index(double H) {
    int i = 0;
    while (i < kLayers - 1 && H >= kBaseH[i + 1]) ++i;
    return i;
}

// Pressure at H within layer i, given base pressure pb and base temperature Tb.
double layer_pressure(int i, double H, double pb, double Tb) {
    const double dH = H - kBaseH[i];
    const double L = kLapse[i];
    if (L == 0.0) return pb * std::exp(-kGOverR * dH / Tb);
    return pb * std::pow((Tb + L * dH) / Tb, -kGOverR / L);
}

struct StandardBases {
    double p[kLayers + 1];
    StandardBases() {
        p[0] = phys::p0;
        for (int i = 0; i < kLayers; ++i) p[i + 1] = layer_pressure(i, kBaseH[i + 1], p[i], kBaseT[i]);
    }
};

const StandardBases& standard_bases() {
    static const StandardBases bases;
    return bases;
}

}  // namespace

double geopotential_from_geometric(double z) { return phys::r0_geopotential * z / (phys::r0_geopotential + z); }

double geometric_from_geopotential(double H) { return phys::r0_geopotential * H / (phys::r0_geopotential - H); }

IsaPoint isa(double H) {
    const int i = layer_index(H);
    const double T = kBaseT[i] + kLapse[i] * (H - kBaseH[i]);
    return {T, layer_pressure(i, H, standard_bases().p[i], kBaseT[i])};
}

double isa_temperature(double H) { return isa(H).T; }

double isa_pressure(double H) { return isa(H).p; }

double pressure_altitude(double p) {
    const auto& pb = standard_bases().p;
    int i = 0;
    while (i < kLayers - 1 && p <= pb[i + 1]) ++i;
    const double L = kLapse[i];
    const double Tb = kBaseT[i];
    if (L == 0.0) return kBaseH[i] - Tb / kGOverR * std::log(p / pb[i]);
    // (p/pb)^(-L R/g) - 1, evaluated without cancellation near the layer base
    const double ratio = std::expm1(-L / kGOverR * std::log(p / pb[i]));
    return kBaseH[i] + Tb / L * ratio;
}

// An altimeter set to p_set reads the standard-atmosphere altitude of an
// atmosphere whose zero-altitude pressure is p_set: H such that
// p = p_set (T(H)/T0)^(-g0/(R L)), i.e. H = Hp(p * p0 / p_set). This is exact
// for the standard lapse; it is not a constant offset from pressure altitude.
double baro_altitude(double p, double altimeter_setting) { return pressure_altitude(p * phys::p0 / altimeter_setting); }

double pressure_at_baro_altitude(double h, double altimeter_setting) {
    return isa_pressure(h) * altimeter_setting / phys::p0;
}

Ambient ambient_from_pT(double p, double T) {
    Ambient a;
    a.p = p;
    a.T = T;
    a.rho = p / (phys::R_air * T);
    a.a = std::sqrt(phys::kappa * phys::R_air * T);
    return a;
}

AtmosphereColumn::AtmosphereColumn(double msl_pressure, double isa_deviation)
    : p_msl_(msl_pressure), dT_(isa_deviation) {
    base_p_[0] = p_msl_;
    for (int i = 0; i < kLayers; ++i) {
        base_p_[i + 1] = layer_pressure(i, kBaseH[i + 1], base_p_[i], kBaseT[i] + dT_);
    }
}

Ambient AtmosphereColumn::at_geopotential(double H) const {
    const int i = layer_index(H);
    const double Tb = kBaseT[i] + dT_;
    const double T = Tb + kLapse[i] * (H - kBaseH[i]);
    return ambient_from_pT(layer_pressure(i, H, base_p_[i], Tb), T);
}

}  // namespace strangetide::atmosphere
