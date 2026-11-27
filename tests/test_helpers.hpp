#pragma once

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include <memory>

#include "strangetide/dynamics.hpp"
#include "strangetide/scenario.hpp"
#include "strangetide/units.hpp"

namespace st = strangetide;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace test {

// ISA column with a constant wind (east, north) everywhere.
inline std::shared_ptr<st::ColumnWeather> isa_weather(double wind_east = 0.0, double wind_north = 0.0) {
    return std::make_shared<st::ColumnWeather>(st::atmosphere::AtmosphereColumn(),
                                               std::vector<st::WindLayer>{{0.0, wind_east, wind_north}}, 0.0);
}

// A state vector at sea level on the equator.
inline st::StateVector state(double tas, double gamma, double psi, double bank, double mass = 60000.0,
                             double thrust = 0.0) {
    st::StateVector x{};
    x[st::kLat] = 0.0;
    x[st::kLon] = 0.0;
    x[st::kH] = 0.0;
    x[st::kTas] = tas;
    x[st::kGamma] = gamma;
    x[st::kPsi] = psi;
    x[st::kMass] = mass;
    x[st::kBank] = bank;
    x[st::kThrust] = thrust;
    return x;
}

// Flat local-tangent model with constant gravity, as in the plan's fixtures.
inline st::ModelOptions flat_options() {
    st::ModelOptions o;
    o.earth_frame_terms = false;
    o.gravity_varies_with_height = false;
    return o;
}

// Fast optimizer settings for tests.
inline st::OptimizerSettings quick_optimizer(st::OptimizerSettings s) {
    s.bounds.mach_grid = 3;
    s.bounds.sequences = {0, 1};
    s.station_tolerance = 600.0;
    s.time_budget = 300.0;
    return s;
}

}  // namespace test
