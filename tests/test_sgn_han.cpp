// SGN-HAN with the 737-800 public-data prior on the real AIRAC cycle:
// VVTS TSH Q2 BIVIM, STAR BISO1A (BIV1A transition) for VVNB runway 11R, gate at
// NB361 (IF of ILS 11R). Starts airborne over TSH at 5,000 ft QNH, climbing.
// Reports the solve time and the values used to judge the trajectory.

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>

#include "strangetide/report.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

TEST_CASE("SGN-HAN B737-800: verified optimized trajectory is operationally plausible", "[sgn-han][real-data][slow]") {
    if (!std::filesystem::exists(std::string(STRANGETIDE_AIRAC_DIR) + "/Waypoints.txt")) {
        SKIP("AIRAC data not present at " STRANGETIDE_AIRAC_DIR);
    }
    Diagnostics d;
    auto sc = load_scenario_file(std::string(STRANGETIDE_SOURCE_DIR) + "/data/scenarios/sgn_han_b738.json", d);
    INFO(d.to_string());
    REQUIRE(sc);
    const Problem& P = sc->problem;
    CHECK(P.aircraft.id == "B738-PRIOR");
    CHECK(P.route.crossings().size() == 32);

    OptimizerSettings os = sc->optimizer;
    os.bounds.sequences = {0, 1};  // keep the test affordable in Debug builds
    const auto t0 = std::chrono::steady_clock::now();
    const OptimizationResult r = optimize(P, sc->baseline, os);
    const double solve_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    REQUIRE(r.replay);
    const Trajectory& t = r.trajectory;

    // Values that characterize the trajectory.
    const auto gate_leg = static_cast<int>(P.route.plan().legs.size()) - 1;
    const double s_gate = P.route.crossing_for_leg(gate_leg)->station;
    double max_alt_ft = 0, max_bank = 0, toc_t = -1, cruise_ff_sum = 0, cruise_n = 0;
    for (const auto& s : t.samples) {
        max_alt_ft = std::max(max_alt_ft, s.pressure_altitude / units::ft);
        max_bank = std::max(max_bank, std::abs(s.bank_deg));
        if (toc_t < 0 && s.mode == VerticalMode::Cruise) toc_t = s.t;
        if (s.mode == VerticalMode::Cruise && s.t > toc_t + 300.0) {
            cruise_ff_sum += s.fuel_flow;
            cruise_n += 1;
        }
    }
    const double cruise_ff_kgh = cruise_n > 0 ? cruise_ff_sum / cruise_n * 3600.0 : 0.0;
    const double tod_nm = (s_gate - r.best.tod_station) / units::nm;
    const CrossingRecord& gate = t.crossings.back();
    const MarginRecord* corridor = t.margin("route.corridor");
    const MarginRecord* vmin = t.margin("envelope.min_speed");
    const MarginRecord* reserve = t.margin("fuel.reserve");
    REQUIRE(corridor);
    REQUIRE(vmin);
    REQUIRE(reserve);

    std::cout << std::fixed << std::setprecision(1) << "\n[SGN-HAN B738] solve " << solve_s << " s wall, "
              << r.rollouts << " rollouts; " << describe_profile(r.best, P) << "\n"
              << "  air time " << t.t_end / 60.0 << " min, trip fuel " << t.fuel_used << " kg, top of climb at "
              << toc_t / 60.0 << " min, max altitude " << max_alt_ft << " ft, cruise fuel flow " << cruise_ff_kgh
              << " kg/h\n  TOD " << tod_nm << " NM before NB361, gate " << gate.qnh_altitude / units::ft << " ft QNH "
              << gate.ias / units::kt << " kt IAS flap " << P.aircraft.flaps[static_cast<std::size_t>(gate.flap)].name
              << " gear " << gate.gear << ", max bank " << max_bank << " deg, min corridor margin "
              << corridor->margin << " NM, min speed margin " << vmin->margin << " kt, reserve margin "
              << reserve->margin << " kg\n  replay: max crossing-time error " << std::setprecision(3)
              << r.replay->max_crossing_time_error << " s, fuel error " << r.replay->fuel_error << " kg\n";

    // Acceptance: verified by independent replay within the plan's release gates.
    CHECK(r.replay->accepted);
    CHECK(r.replay->max_crossing_time_error <= 1.0);
    CHECK(r.replay->fuel_error <= 0.001 * t.fuel_used);
    CHECK(t.feasible());
    CHECK(solve_s < os.time_budget);
    // Operational plausibility for an A321/737-class SGN-HAN sector (754 NM incl. the STAR).
    CHECK_THAT(max_alt_ft, WithinAbs(35000.0, 150.0));
    CHECK(toc_t > 12 * 60.0);
    CHECK(toc_t < 30 * 60.0);
    CHECK(t.t_end > 105 * 60.0);
    CHECK(t.t_end < 130 * 60.0);
    CHECK(t.fuel_used > 3500.0);
    CHECK(t.fuel_used < 5200.0);
    CHECK(cruise_ff_kgh > 1800.0);
    CHECK(cruise_ff_kgh < 2800.0);
    CHECK(tod_nm > 120.0);
    CHECK(tod_nm < 220.0);
    CHECK(max_bank <= 25.0 + 0.05);
    CHECK(corridor->margin > 0.0);
    CHECK(vmin->margin > 0.0);
    CHECK(reserve->margin > 0.0);
    CHECK(gate.flap >= P.aircraft.detent_index("15"));
    CHECK(gate.gear == 1.0);
    CHECK(gate.ias / units::kt >= 150.0);
    CHECK(gate.ias / units::kt <= 185.0);
}
