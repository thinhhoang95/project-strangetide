// Plan section 5, "Air data and source units", and the vertical-coordinate rules.

#include "strangetide/airdata.hpp"
#include "strangetide/atmosphere.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

TEST_CASE("FL350 ISA M0.78 air data fixture", "[airdata][fixture]") {
    const double hp = 35000 * units::ft;  // 10,668 m
    REQUIRE_THAT(hp, WithinAbs(10668.0, 1e-9));
    const auto isa = atmosphere::isa(hp);
    CHECK_THAT(isa.p, WithinAbs(23842.0, 5.0));
    const double tas = airdata::tas_from_mach(0.78, isa.T);
    CHECK_THAT(tas, WithinAbs(231.30, 0.01));
    const double cas = airdata::cas_from_mach(0.78, isa.p);
    CHECK_THAT(cas, WithinAbs(136.03, 0.01));
    CHECK_THAT(cas / units::kt, WithinAbs(264.42, 0.02));
}

TEST_CASE("Inverse air data computed independently", "[airdata]") {
    const double hp = 35000 * units::ft;
    const auto isa = atmosphere::isa(hp);
    // CAS -> impact pressure from (a0, p0) -> Mach at ambient p -> TAS
    const double qc = airdata::impact_pressure_from_cas(136.03);
    const double mach = std::sqrt(5.0 * (std::pow(1.0 + qc / isa.p, 2.0 / 7.0) - 1.0));
    CHECK_THAT(mach, WithinAbs(0.78, 1e-4));
    CHECK_THAT(airdata::mach_from_cas(136.03, isa.p), WithinAbs(mach, 1e-12));
    CHECK_THAT(airdata::tas_from_cas(136.03, isa.p, isa.T), WithinAbs(231.30, 0.02));
    CHECK_THAT(atmosphere::pressure_altitude(isa.p), WithinAbs(hp, 1e-6));
    // Impact pressure is not dynamic pressure.
    const double q = 0.7 * isa.p * 0.78 * 0.78;
    CHECK(airdata::impact_pressure_from_mach(0.78, isa.p) > q * 1.1);
}

TEST_CASE("Standard atmosphere on both sides of the tropopause", "[atmosphere]") {
    const auto trop = atmosphere::isa(11000.0);
    CHECK_THAT(trop.T, WithinAbs(216.65, 1e-9));
    CHECK_THAT(trop.p, WithinRel(22632.06, 1e-6));
    CHECK_THAT(atmosphere::isa(20000.0).p, WithinRel(5474.89, 1e-5));
    // Continuity at the layer boundary.
    CHECK_THAT(atmosphere::isa_pressure(11000.0 - 1e-6), WithinRel(atmosphere::isa_pressure(11000.0 + 1e-6), 1e-9));
    for (double h : {-500.0, 0.0, 3000.0, 9000.0, 10999.0, 11001.0, 12500.0, 19000.0, 25000.0, 40000.0}) {
        CHECK_THAT(atmosphere::pressure_altitude(atmosphere::isa_pressure(h)), WithinAbs(h, 1e-6));
    }
    // Mach/CAS round trip above and below the tropopause.
    for (double h : {9000.0, 12500.0}) {
        const auto s = atmosphere::isa(h);
        const double cas = airdata::cas_from_mach(0.8, s.p);
        CHECK_THAT(airdata::mach_from_cas(cas, s.p), WithinAbs(0.8, 1e-12));
    }
}

TEST_CASE("Altimeter setting and QNH altitude", "[atmosphere]") {
    const double qnh = 1005.0 * units::hpa;
    const double p = atmosphere::pressure_at_baro_altitude(3000 * units::ft, qnh);
    CHECK_THAT(atmosphere::baro_altitude(p, qnh), WithinAbs(3000 * units::ft, 1e-6));
    // With the standard setting the altimeter reads pressure altitude.
    CHECK_THAT(atmosphere::baro_altitude(p, phys::p0), WithinAbs(atmosphere::pressure_altitude(p), 1e-9));
    // Low QNH: the 1013.25 hPa surface lies below MSL, so QNH altitude reads below pressure altitude (~27 ft/hPa).
    CHECK_THAT(atmosphere::baro_altitude(p, qnh) - atmosphere::pressure_altitude(p),
               WithinAbs(-8.25 * 27.0 * units::ft, 30 * units::ft));
}

TEST_CASE("Hydrostatic column with ISA deviation matches numerical integration", "[atmosphere]") {
    const double p_msl = 1010.0 * units::hpa;
    const double dT = 12.0;
    const atmosphere::AtmosphereColumn col(p_msl, dT);
    // Integrate dp/dz = -rho g(z) on geometric height with g = g0 (r0/(r0+z))^2.
    double p = p_msl, z = 0.0;
    const double dz = 0.5;
    while (z < 12000.0 - 1e-9) {
        auto f = [&](double zz, double pp) {
            const double H = atmosphere::geopotential_from_geometric(zz);
            const double T = atmosphere::isa_temperature(H) + dT;
            const double r = phys::r0_geopotential / (phys::r0_geopotential + zz);
            return -pp / (phys::R_air * T) * phys::g0 * r * r;
        };
        const double k1 = f(z, p), k2 = f(z + dz / 2, p + dz / 2 * k1), k3 = f(z + dz / 2, p + dz / 2 * k2),
                     k4 = f(z + dz, p + dz * k3);
        p += dz / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
        z += dz;
    }
    CHECK_THAT(col.at_geometric(12000.0).p, WithinRel(p, 1e-7));
    // Warm column: at a given pressure altitude the geometric height is higher.
    const atmosphere::AtmosphereColumn isa_col;
    CHECK(col.at_geometric(9000.0).p > isa_col.at_geometric(9000.0).p * (p_msl / phys::p0));
    // dT = 0 with standard pressure reproduces ISA exactly.
    CHECK_THAT(isa_col.at_geopotential(10668.0).p, WithinRel(atmosphere::isa_pressure(10668.0), 1e-12));
}

TEST_CASE("IAS/CAS calibration is configuration specific", "[airdata][aircraft]") {
    const AircraftModel ac = make_synthetic_twinjet();
    CHECK_THAT(ac.cas_from_ias(200 * units::kt, 0.0), WithinAbs(200 * units::kt, 1e-12));
    CHECK_THAT(ac.cas_from_ias(200 * units::kt, 1.0) / units::kt, WithinAbs(202.0, 1e-9));
    CHECK_THAT(ac.cas_from_ias(200 * units::kt, 1.5) / units::kt, WithinAbs(202.5, 1e-9));  // aero data interpolate
    const double cas = ac.cas_from_ias(150 * units::kt, 4.0);
    CHECK_THAT(ac.ias_from_cas(cas, 4.0), WithinAbs(150 * units::kt, 1e-9));
    // Placards do not interpolate: in transit the higher detent's VFE applies.
    CHECK(ac.vfe_for_position(1.3).value == ac.flaps[2].vfe.value);
    CHECK(ac.vfe_for_position(1.0).value == ac.flaps[1].vfe.value);
    CHECK_FALSE(ac.vfe_for_position(0.0).active());
}

TEST_CASE("QNH altitude at a far-from-standard setting matches the closed form", "[atmosphere]") {
    // Review 1: the altimeter is the ISA pressure-altitude law referenced to the
    // setting, H = T0/L (1 - (p/QNH)^(R L/g0)), not pressure altitude plus a constant.
    const double L = 0.0065;
    const double n = phys::R_air * L / phys::g0;
    for (double qnh_hpa : {980.0, 1040.0}) {
        const double qnh = qnh_hpa * units::hpa;
        for (double p_hpa : {970.0, 850.0, 700.0}) {
            const double p = p_hpa * units::hpa;
            const double expected = phys::T0 / L * (1.0 - std::pow(p / qnh, n));
            CHECK_THAT(atmosphere::baro_altitude(p, qnh), WithinAbs(expected, 1e-6));
            CHECK_THAT(atmosphere::pressure_at_baro_altitude(expected, qnh), WithinRel(p, 1e-12));
        }
    }
    // The QNH - pressure altitude difference is not constant with height.
    const double q = 980.0 * units::hpa;
    const double d_low = atmosphere::baro_altitude(950 * units::hpa, q) - atmosphere::pressure_altitude(950 * units::hpa);
    const double d_high = atmosphere::baro_altitude(500 * units::hpa, q) - atmosphere::pressure_altitude(500 * units::hpa);
    CHECK(std::abs(d_high - d_low) > 20.0);
}

TEST_CASE("IAS from CAS inverts a steep calibration to well inside the placard margin", "[airdata][aircraft]") {
    // Review 1: a fixed-point inverse understated IAS on steep calibration slopes.
    AircraftModel ac = make_synthetic_twinjet();
    ac.flaps[0].ias_correction = Table("ias_correction.0", "m/s",
                                       {TableAxis{"ias", "m/s", {100 * units::kt, 140 * units::kt, 400 * units::kt}}},
                                       {0.0, 30 * units::kt, 30 * units::kt});  // slope 0.75 below 140 kt
    for (double ias_kt = 90.0; ias_kt <= 300.0; ias_kt += 2.5) {
        for (double flap : {0.0, 0.5}) {
            const double ias = ias_kt * units::kt;
            const double cas = ac.cas_from_ias(ias, flap);
            CHECK_THAT(ac.ias_from_cas(cas, flap) / units::kt, WithinAbs(ias_kt, 1e-6));
        }
    }
}
