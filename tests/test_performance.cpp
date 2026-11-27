// Performance features must not change results: the prefix cache (resuming a
// rollout from a snapshot taken on a shared climb/cruise prefix, and returning
// exact repeats) reproduces uncached rollouts exactly.

#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

void require_identical(const Trajectory& a, const Trajectory& b) {
    REQUIRE(a.status == b.status);
    CHECK(a.t_end == b.t_end);
    CHECK(a.fuel_used == b.fuel_used);
    CHECK(a.objective == b.objective);
    CHECK(a.steps == b.steps);
    REQUIRE(a.crossings.size() == b.crossings.size());
    for (std::size_t i = 0; i < a.crossings.size(); ++i) {
        CHECK(a.crossings[i].fix == b.crossings[i].fix);
        CHECK(a.crossings[i].t == b.crossings[i].t);
        CHECK(a.crossings[i].pressure_altitude == b.crossings[i].pressure_altitude);
    }
    REQUIRE(a.margins.size() == b.margins.size());
    for (std::size_t i = 0; i < a.margins.size(); ++i) {
        CHECK(a.margins[i].id == b.margins[i].id);
        CHECK(a.margins[i].margin == b.margins[i].margin);
    }
    REQUIRE(a.events.size() == b.events.size());
    for (std::size_t i = 0; i < a.events.size(); ++i) {
        CHECK(a.events[i].t == b.events[i].t);
        CHECK(a.events[i].detail == b.events[i].detail);
    }
}

}  // namespace

TEST_CASE("Prefix cache reproduces uncached rollouts exactly", "[performance][simulator]") {
    const Scenario sc = make_first_build_scenario(40.0);
    const Problem& P = sc.problem;
    const SimSettings S = sc.optimizer.rollout;
    RolloutCache cache(P, S, 10 * units::nm);
    ProfileParams base = sc.baseline;
    base.descent_mode = DescentMode::Speed;  // varies the scheduled TOD / deceleration stations (path mode: test_vnav)
    const double tod0 = base.tod_station, dec0 = base.decel_station;
    int n = 0;
    for (double mach : {0.76, 0.78}) {
        for (double dt : {0.0, -20.0, 8.0, -35.0}) {
            for (double dd : {0.0, 12.0, -6.0}) {
                ProfileParams p = base;
                p.cruise_mach = p.descent_mach = mach;
                p.tod_station = tod0 + dt * units::nm;
                p.decel_station = dec0 + dd * units::nm;
                INFO("M" << mach << " tod " << dt << " decel " << dd);
                const Trajectory cached = cache.simulate(p);
                const Trajectory fresh = simulate(P, p, S);
                require_identical(cached, fresh);
                ++n;
            }
        }
    }
    // A repeat is served from the cache.
    const Trajectory again = cache.simulate(base);
    require_identical(again, simulate(P, base, S));
    const auto& st = cache.stats();
    CHECK(st.exact_hits >= 1);
    CHECK(st.prefix_hits > n / 2);
    CHECK(st.misses <= 2);  // one start per Mach family
    CHECK(st.skipped_time > st.flown_time);
}

TEST_CASE("Prefix cache keeps climb constraints that depend on the TOD apart", "[performance][simulator]") {
    // An "at or below" window is a climb constraint only before the TOD, so
    // schedules with the TOD on either side of it must not share a prefix.
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "cache ceilings",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "route": {"legs": [
         {"fix": "SYNG", "position": "11.4, 104.6"},
         {"fix": "CLB1", "position": "11.6, 105.4", "altitude": "at or below FL150"},
         {"fix": "MIDP", "position": "11.6, 106.6", "altitude": "at or below FL300"},
         {"fix": "SYNB", "position": "11.4, 107.4"},
         {"fix": "SYNA", "position": "13.4, 109.4"}
      ]},
      "initial": {"altitude": "5000 ft", "speed": "240 kt", "vertical_speed": "+2000 fpm", "zero_fuel_mass": "56 t",
                  "fuel": "5 t"},
      "end": {"fix": "SYNA", "altitude": "at or below FL200"}
    })";
    Diagnostics d;
    auto sc = parse_scenario_json(json, ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    const Problem& P = sc->problem;
    const SimSettings S = sc->optimizer.rollout;
    RolloutCache cache(P, S, 5 * units::nm);
    const auto& cr = P.route.crossings();
    const double s_mid = cr[2].station;
    for (double tod : {s_mid + 30 * units::nm, s_mid - 10 * units::nm, s_mid + 45 * units::nm,
                       s_mid - 25 * units::nm, s_mid + 60 * units::nm}) {
        ProfileParams p = sc->baseline;
        p.descent_mode = DescentMode::Speed;  // the scheduled TOD is the varied decision
        p.tod_station = tod;
        INFO("tod " << (tod - s_mid) / units::nm << " NM after MIDP");
        require_identical(cache.simulate(p), simulate(P, p, S));
    }
    CHECK(cache.stats().prefix_hits >= 2);
}
