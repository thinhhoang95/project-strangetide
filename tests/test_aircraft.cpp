// Aircraft schema: parsing, units, physical validation, engine lookups.

#include <nlohmann/json.hpp>

#include "strangetide/aircraft.hpp"
#include "strangetide/quantity.hpp"
#include "test_helpers.hpp"

using namespace strangetide;
using nlohmann::json;

TEST_CASE("Synthetic aircraft passes physical validation", "[aircraft]") {
    const AircraftModel ac = make_synthetic_twinjet();
    Diagnostics d;
    validate_aircraft(ac, d);
    CHECK_FALSE(d.has_errors());
    CHECK(ac.synthetic);
    CHECK_THAT(ac.aspect_ratio(), WithinAbs(34.1 * 34.1 / 122.6, 1e-12));
}

TEST_CASE("Aircraft package JSON round trip", "[aircraft]") {
    const AircraftModel ac = make_synthetic_twinjet();
    const std::string text = aircraft_to_json(ac);
    Diagnostics d;
    const auto back = parse_aircraft_json(text, d);
    INFO(d.to_string());
    REQUIRE(back);
    CHECK_THAT(back->wing_area, WithinAbs(ac.wing_area, 1e-9));
    CHECK_THAT(back->flaps[2].vfe.value, WithinAbs(ac.flaps[2].vfe.value, 1e-9));
    CHECK(back->flaps[2].vfe.basis == airdata::SpeedBasis::IAS);
    CHECK(back->mmo.basis == airdata::SpeedBasis::Mach);
    CHECK_THAT(back->bank_max_cmd, WithinAbs(ac.bank_max_cmd, 1e-12));
    CHECK_THAT(back->fuel_flow(40000, 9000, 0.7, 240), WithinRel(ac.fuel_flow(40000, 9000, 0.7, 240), 1e-12));
    CHECK(back->speedbrake_max_flap_detent == ac.speedbrake_max_flap_detent);
}

TEST_CASE("Malformed units produce explicit diagnostics", "[aircraft][units]") {
    const json base = json::parse(aircraft_to_json(make_synthetic_twinjet()));
    auto parse = [](const json& j, Diagnostics& d) { return parse_aircraft_json(j.dump(), d); };
    {
        json j = base;
        j["geometry"]["wing_area"]["unit"] = "parsec";
        Diagnostics d;
        CHECK_FALSE(parse(j, d));
        CHECK(d.contains("units.unknown"));
    }
    {
        json j = base;
        j["limits"]["vmo"]["unit"] = "m2";
        Diagnostics d;
        CHECK_FALSE(parse(j, d));
        CHECK(d.contains("units.wrong_dimension"));
    }
    {
        json j = base;
        j["mass"]["mtow"] = 78000;  // bare number: unit missing
        Diagnostics d;
        CHECK_FALSE(parse(j, d));
        CHECK(d.contains("units.malformed"));
    }
    {
        json j = base;
        j["aerodynamics"]["flaps"][1]["vfe"].erase("basis");
        Diagnostics d;
        CHECK_FALSE(parse(j, d));
        CHECK(d.contains("schema.placard"));
    }
}

TEST_CASE("Physical validation catches inconsistent packages", "[aircraft]") {
    {
        AircraftModel ac = make_synthetic_twinjet();
        ac.flaps[3].vfe.value = ac.flaps[2].vfe.value + 5 * units::kt;  // placards must decrease
        Diagnostics d;
        validate_aircraft(ac, d);
        CHECK(d.contains("aircraft.placard"));
    }
    {
        AircraftModel ac = make_synthetic_twinjet();
        ac.tau_bank = -1.0;
        Diagnostics d;
        validate_aircraft(ac, d);
        CHECK(d.contains("aircraft.limits"));
    }
    {
        AircraftModel ac = make_synthetic_twinjet();
        ac.engines.idle_thrust = ac.engines.max_climb_thrust;  // idle must stay below max climb
        Diagnostics d;
        validate_aircraft(ac, d);
        CHECK(d.contains("aircraft.engines"));
    }
    {
        json j = json::parse(aircraft_to_json(make_synthetic_twinjet()));
        auto& v = j["engines"]["idle_thrust"]["axes"][1]["values"];
        std::swap(v[0], v[1]);  // unordered axis
        Diagnostics d;
        CHECK_FALSE(parse_aircraft_json(j.dump(), d));
        CHECK(d.contains("table.axis_order"));
    }
    {
        json j = json::parse(aircraft_to_json(make_synthetic_twinjet()));
        j["engines"]["fuel_flow"]["values"].erase(0);  // dimension mismatch
        Diagnostics d;
        CHECK_FALSE(parse_aircraft_json(j.dump(), d));
        CHECK(d.contains("table.value_count"));
    }
    {
        AircraftModel ac = make_synthetic_twinjet();
        ac.oew = ac.mzfw + 1;
        Diagnostics d;
        validate_aircraft(ac, d);
        CHECK(d.contains("aircraft.mass"));
    }
}

TEST_CASE("Engine tables: per-engine lookup at actual thrust per engine", "[aircraft][engine]") {
    const AircraftModel ac = make_synthetic_twinjet();
    const double hp = 10000.0, mach = 0.78;
    const double t_isa = atmosphere::isa_temperature(hp);
    const double total = 2 * 20000.0;
    // Summed per-engine flow at T/N, scaled by sqrt(theta) between ISA and actual.
    CHECK_THAT(ac.fuel_flow(total, hp, mach, t_isa), WithinRel(2 * ac.engines.fuel_flow(hp, mach, 20000.0), 1e-12));
    CHECK_THAT(ac.fuel_flow(total, hp, mach, t_isa + 10.0),
               WithinRel(ac.fuel_flow(total, hp, mach, t_isa) * std::sqrt((t_isa + 10.0) / t_isa), 1e-12));
    // Flat rating: no lapse up to ISA+15, 1 %/K beyond.
    const double t0 = ac.max_climb_thrust(hp, mach, 0.0);
    CHECK_THAT(ac.max_climb_thrust(hp, mach, 15.0), WithinRel(t0, 1e-12));
    CHECK_THAT(ac.max_climb_thrust(hp, mach, 25.0), WithinRel(0.9 * t0, 1e-12));
    // Out-of-domain lookups are clamped and flagged, never silently extrapolated.
    bool ood = false;
    (void)ac.max_climb_thrust(20000.0, mach, 0.0, &ood);
    CHECK(ood);
}
