// Additional constraints (docs/plans/1127_additional_constraints.md):
// RTA, altitude and speed restrictions in the four FMS forms with explicit
// tolerances; CAS below the crossover altitude and Mach above it; the 250 kt
// limit raised to the minimum clean speed; cumulative speed persistence until
// cleared; and hard vs soft constraints with slack and UNABLE reporting.

#include <algorithm>

#include "strangetide/friendly.hpp"
#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;
namespace fr = strangetide::friendly;

namespace {

// A 120 km leg due east along the equator, A -> B.
FlightPlan equator_leg() {
    FlightPlan plan;
    PlanLeg a;
    a.id = "A";
    a.type = LegType::IF;
    a.fix_ident = "A";
    a.fix = {0.0, 100.0};
    PlanLeg b = a;
    b.id = "B";
    b.type = LegType::TF;
    b.fix_ident = "B";
    b.fix = geo::direct(a.fix, 90.0, 120000.0).point;
    plan.legs = {a, b};
    return plan;
}

// Level flight along the leg at pressure altitude H, holding `mach` (no descent).
struct Level {
    Scenario sc;
    ProfileParams prof;
};

Level level_run(const FlightPlan& plan, double H, double mach) {
    Level L{make_first_build_scenario(0.0), {}};
    Problem& p = L.sc.problem;
    p.weather = test::isa_weather();
    Diagnostics d;
    p.route = *compile_plan(plan, CompileOptions{}, d);
    p.gate = GateSpec{};
    p.gate.speedbrake_retracted = false;
    p.initial.position = plan.legs[0].fix;
    p.initial.altitude = H;
    p.initial.altitude_datum = AltitudeDatum::PressureAltitude;
    p.initial.speed = mach;
    p.initial.speed_basis = airdata::SpeedBasis::Mach;
    p.initial.heading_deg = 90.0;
    L.prof = L.sc.baseline;
    L.prof.cruise_pressure_altitude = H;
    L.prof.cruise_mach = mach;
    L.prof.descent_mach = mach;
    L.prof.climb_mach = mach;
    L.prof.tod_station = kInf;
    L.prof.decel_station = kInf;
    return L;
}

// TAS 200 m/s at FL250: the clock fixture, crossing B at about 600.7 s.
Level clock_run(const FlightPlan& plan) {
    const double H = 25000 * units::ft;
    const double a = atmosphere::ambient_from_pT(atmosphere::isa_pressure(H), atmosphere::isa_temperature(H)).a;
    return level_run(plan, H, 200.0 / a);
}

SimSettings fine() {
    SimSettings s;
    s.step_enroute = 1.0;
    s.record_samples = true;
    s.sample_interval = 5.0;
    return s;
}

const EventRecord* event(const Trajectory& t, const std::string& kind, const std::string& detail) {
    for (const auto& e : t.events) {
        if (e.kind == kind && e.detail.find(detail) != std::string::npos) return &e;
    }
    return nullptr;
}

}  // namespace

TEST_CASE("RTA in the four FMS forms with a tolerance", "[constraints][rta]") {
    Diagnostics d;
    const double epoch = parse_utc("2026-11-28T06:00:00Z");
    const auto at = fr::parse_time_window("at 06:30Z", epoch, 30.0, d, "x");
    REQUIRE(at);
    CHECK(at->form() == ConstraintForm::At);
    CHECK_THAT(at->earliest, WithinAbs(1800.0, 1e-9));
    CHECK_THAT(at->latest, WithinAbs(1800.0, 1e-9));
    CHECK_THAT(at->tolerance, WithinAbs(30.0, 1e-12));
    const auto pm = fr::parse_time_window("at 06:30:00Z \xC2\xB1 15 s", epoch, 30.0, d, "x");  // ±
    REQUIRE(pm);
    CHECK_THAT(pm->tolerance, WithinAbs(15.0, 1e-12));
    CHECK_THAT(pm->earliest_met(), WithinAbs(1785.0, 1e-9));
    CHECK_THAT(pm->latest_met(), WithinAbs(1815.0, 1e-9));
    const auto after = fr::parse_time_window("at or after 06:28Z", epoch, 30.0, d, "x");
    REQUIRE(after);
    CHECK(after->form() == ConstraintForm::AtOrAbove);  // AT OR AFTER (not before)
    CHECK_FALSE(after->has_latest());
    const auto before = fr::parse_time_window("not after 06:32Z", epoch, 30.0, d, "x");
    REQUIRE(before);
    CHECK(before->form() == ConstraintForm::AtOrBelow);  // AT OR BEFORE (not after)
    CHECK_THAT(before->latest, WithinAbs(1920.0, 1e-9));
    const auto window = fr::parse_time_window("between 06:28Z and 06:32Z", epoch, 30.0, d, "x");
    REQUIRE(window);
    CHECK(window->form() == ConstraintForm::Between);
    CHECK_THAT(window->target(), WithinAbs(1800.0, 1e-9));
    const auto elapsed = fr::parse_time_window("at 1380 s +/- 6 s", epoch, 30.0, d, "x");
    REQUIRE(elapsed);
    CHECK_THAT(elapsed->earliest, WithinAbs(1380.0, 1e-9));
    CHECK_THAT(elapsed->tolerance, WithinAbs(6.0, 1e-12));
    CHECK_FALSE(d.has_errors());
}

TEST_CASE("An AT RTA is met within its tolerance at the simulated crossing", "[constraints][rta]") {
    FlightPlan plan = equator_leg();
    const Level probe = clock_run(plan);
    const double t_b = simulate(probe.sc.problem, probe.prof, fine()).crossings.back().t;  // ~600.7 s
    auto run = [&](double target, double tol) {
        FlightPlan p2 = plan;
        p2.legs[1].rta = TimeWindow{target, target, tol, "at"};
        const Level L = clock_run(p2);
        return simulate(L.sc.problem, L.prof, fine());
    };
    const Trajectory met = run(t_b - 4.0, 5.0);
    const MarginRecord* m = met.margin("rta.B");
    REQUIRE(m);
    CHECK_THAT(m->margin, WithinAbs(-4.0, 1e-3));  // -|t - t*|
    CHECK_THAT(m->tolerance, WithinAbs(5.0, 1e-12));
    CHECK(m->met());
    CHECK(met.feasible());
    const Trajectory late = run(t_b - 10.0, 5.0);
    const MarginRecord* l = late.margin("rta.B");
    REQUIRE(l);
    CHECK_FALSE(l->met());
    CHECK_THAT(l->slack(), WithinAbs(5.0, 1e-3));
    CHECK_FALSE(late.feasible());  // hard by default
    const EventRecord* alert = event(late, "alert", "UNABLE RTA B: 5.0 s late");
    CHECK(alert);
}

TEST_CASE("An AT altitude is one box value met within +/- 100 ft", "[constraints][altitude]") {
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "at altitude",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "route": {"legs": [
         {"fix": "SYNG", "position": "11.4, 104.6"},
         {"fix": "CLB1", "position": "11.6, 105.4", "altitude": "at FL150"},
         {"fix": "SYNB", "position": "11.4, 107.4"}
      ]},
      "initial": {"altitude": "5000 ft", "speed": "240 kt", "vertical_speed": "+2000 fpm"},
      "end": "SYNB"
    })";
    Diagnostics d;
    auto sc = parse_scenario_json(json, ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    const AltitudeWindow& w = *sc->problem.route.plan().legs[1].altitude;
    CHECK(w.form() == ConstraintForm::At);
    CHECK(w.lower == w.upper);
    const Trajectory t = simulate(sc->problem, sc->baseline, sc->optimizer.rollout);
    REQUIRE(t.reached_gate());
    const MarginRecord* m = t.margin("alt.LEG 1 CLB1");
    REQUIRE(m);
    CHECK_THAT(m->tolerance, WithinAbs(100.0, 1e-9));
    CHECK(m->met());
    const auto clb = std::find_if(t.crossings.begin(), t.crossings.end(), [](const auto& c) { return c.fix == "CLB1"; });
    REQUIRE(clb != t.crossings.end());
    CHECK_THAT(clb->pressure_altitude / units::ft, WithinAbs(15000.0, 100.0));
}

TEST_CASE("Speed restrictions: CAS below the crossover altitude, Mach above", "[constraints][speed]") {
    // 280 kt / M0.76: the crossover is where the two are the same speed.
    const double p_x = crossover_pressure(280 * units::kt, 0.76);
    CHECK_THAT(airdata::cas_from_mach(0.76, p_x) / units::kt, WithinAbs(280.0, 1e-6));
    const double fl_x = atmosphere::pressure_altitude(p_x) / units::ft;
    CHECK(fl_x > 28000.0);
    CHECK(fl_x < 32000.0);
    Diagnostics d;
    const auto w = fr::parse_speed_window("at or below 280 kt/M0.76", d, "x");
    REQUIRE(w);
    CHECK(w->basis == airdata::SpeedBasis::CAS);  // the knots of an FMS CAS/Mach pair are CAS
    CHECK(w->mach_tolerance == 0.0);              // a one-sided bound has no Mach tolerance
    CHECK_THAT(w->upper / units::kt, WithinAbs(280.0, 1e-9));
    CHECK_THAT(w->mach_upper, WithinAbs(0.76, 1e-12));
    CHECK(w->upper_at(p_x * 1.05)->basis == airdata::SpeedBasis::CAS);   // below the crossover
    CHECK(w->upper_at(p_x * 0.95)->basis == airdata::SpeedBasis::Mach);  // above it
    const auto box = fr::parse_speed_window("between 250/.70 and 280/.76", d, "x");
    REQUIRE(box);
    CHECK_THAT(box->mach_lower, WithinAbs(0.70, 1e-12));
    CHECK_THAT(box->lower / units::kt, WithinAbs(250.0, 1e-9));
    CHECK_FALSE(d.has_errors());

    // In flight: the same restriction at B is a Mach limit at FL350 and a CAS
    // limit at FL200, each flown and checked in its own basis.
    auto fly_at = [&](double H, double mach) {
        FlightPlan plan = equator_leg();
        Diagnostics dd;
        plan.legs[1].speed = *fr::parse_speed_window("at or below 300 kt/M0.70", dd, "x");
        const Level L = level_run(plan, H, mach);
        return simulate(L.sc.problem, L.prof, fine());
    };
    const Trajectory high = fly_at(35000 * units::ft, 0.78);
    REQUIRE(high.reached_gate());
    const MarginRecord* mh = high.margin("speed.B");
    REQUIRE(mh);
    CHECK(mh->unit == "Mach");
    CHECK(mh->met());
    CHECK(high.crossings.back().mach <= 0.70 + 1e-4);
    const Trajectory low = fly_at(20000 * units::ft, 0.70);
    REQUIRE(low.reached_gate());
    const MarginRecord* ml = low.margin("speed.B");
    REQUIRE(ml);
    CHECK(ml->unit == "kt");
    CHECK(ml->met());
    CHECK(low.crossings.back().ias <= 300 * units::kt + 0.05 * units::kt);
}

TEST_CASE("The 250 kt limit is raised to the minimum clean speed when that is higher", "[constraints][speed]") {
    FlightPlan plan = equator_leg();
    const double qnh = 1010 * units::hpa;
    const double H = atmosphere::pressure_altitude(atmosphere::pressure_at_baro_altitude(8000 * units::ft, qnh));
    Level L = level_run(plan, H, 0.45);
    Problem& p = L.sc.problem;
    p.qnh = qnh;
    // A heavy aircraft whose clean wing gives a minimum clean speed above 250 kt.
    p.aircraft.flaps[0].cl_max *= 0.55;
    p.initial.zero_fuel_mass = p.aircraft.mzfw;
    p.initial.fuel = 4000;
    const double mass = p.initial.zero_fuel_mass + p.initial.fuel;
    const double vmin_eas = p.aircraft.flaps[0].min_speed_ratio * p.aircraft.stall_eas(mass, 0.0, 1.0);
    REQUIRE(vmin_eas > 255 * units::kt);  // EAS < CAS here: the clean minimum is above 255 kt CAS
    p.initial.speed = vmin_eas + 8 * units::kt;  // inside the raised limit
    p.initial.speed_basis = airdata::SpeedBasis::EAS;
    Diagnostics d;
    REQUIRE(make_initial_state(p, d));
    const Trajectory t = simulate(p, L.prof, fine());
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    const EventRecord* raised = event(t, "speed", "speed limit raised to the minimum clean speed");
    REQUIRE(raised);
    // Flown above 250 kt below 10,000 ft, and legal: the limit is max(250, Vmin clean + 5).
    CHECK(t.crossings.back().ias > 255 * units::kt);
    const MarginRecord* lim = t.margin("envelope.speed_limit");
    REQUIRE(lim);
    CHECK(lim->met());
    // Without the raise the same flight would exceed 250 kt.
    CHECK(t.margin("envelope.min_speed")->met());
}

TEST_CASE("A maximum speed persists until a fix clears it", "[constraints][speed]") {
    // A -> P (at or below 220 kt, persisting) -> Q -> R (clears) -> S, level at 9000 ft.
    FlightPlan plan;
    auto leg = [](const char* id, double lon, LegType type = LegType::TF) {
        PlanLeg l;
        l.id = id;
        l.type = type;
        l.fix_ident = id;
        l.fix = {0.0, lon};
        return l;
    };
    plan.legs = {leg("A", 100.0, LegType::IF), leg("P", 100.25), leg("Q", 100.6), leg("R", 100.9), leg("S", 101.4)};
    Diagnostics d;
    plan.legs[1].speed = *fr::parse_speed_window("at or below 220 kt", d, "x");
    plan.legs[1].speed_persists = true;
    plan.legs[3].clears_speed_limits = true;
    const double qnh = 101325.0;
    const double H = atmosphere::pressure_altitude(atmosphere::pressure_at_baro_altitude(9000 * units::ft, qnh));
    Level L = level_run(plan, H, 0.45);  // M0.45 at 9000 ft is above the 250 kt limit
    L.sc.problem.qnh = qnh;
    L.sc.problem.initial.speed = 240 * units::kt;
    L.sc.problem.initial.speed_basis = airdata::SpeedBasis::IAS;
    const Trajectory t = simulate(L.sc.problem, L.prof, fine());
    INFO(t.status_detail);
    REQUIRE(t.reached_gate());
    const auto& cr = t.crossings;
    auto at = [&](const char* fix) {
        return *std::find_if(cr.begin(), cr.end(), [&](const auto& c) { return c.fix == fix; });
    };
    const double t_p = at("P").t, t_r = at("R").t;
    // Between P and R the cap holds (no re-acceleration to the 250 kt limit) ...
    for (const auto& s : t.samples) {
        if (s.t > t_p + 1.0 && s.t < t_r - 1.0) CHECK(s.ias <= 220 * units::kt + 0.05 * units::kt);
    }
    CHECK(t.margin("procedure.speed_persistence.P")->met());
    // ... and after R it is cleared: back up toward 245 kt (250 kt limit - 5).
    CHECK(event(t, "speed", "persisting speed limits cleared at R"));
    CHECK(at("S").ias > 235 * units::kt);
}

TEST_CASE("Hard vs soft: an unreachable RTA is UNABLE with its exact shortfall", "[constraints][soft][optimizer]") {
    FlightPlan plan = equator_leg();
    Level L = clock_run(plan);
    Problem& p = L.sc.problem;
    // A CAS schedule above the Mach speeds at FL250, so the cruise Mach sets the speed.
    L.prof.climb_cas = L.prof.descent_cas = 345 * units::kt;
    // No envelope speed makes B in 400 s (> 300 m/s needed).
    plan.legs[1].rta = TimeWindow{-kInf, 400.0, 0.0, "at or before 400 s"};
    Diagnostics d;
    p.route = *compile_plan(plan, CompileOptions{}, d);
    OptimizerSettings os = test::quick_optimizer(L.sc.optimizer);
    os.bounds.mach_grid = 3;

    // Hard (default): provably unreachable.
    const OptimizationResult hard = optimize(p, L.prof, os);
    CHECK(hard.outcome == OptimizationOutcome::DemonstrablyUnreachable);

    // Soft: flown with the least lateness, verified, and the shortfall reported.
    p.soft.time = true;
    const OptimizationResult soft = optimize(p, L.prof, os);
    INFO(soft.reason);
    REQUIRE(soft.outcome == OptimizationOutcome::VerifiedWithSlack);
    REQUIRE(soft.replay);
    CHECK(soft.replay->accepted);
    CHECK(soft.trajectory.feasible());   // every hard constraint met
    CHECK_FALSE(soft.trajectory.all_met());
    const MarginRecord* rta = soft.trajectory.margin("rta.B");
    REQUIRE(rta);
    CHECK(rta->soft);
    const double late = soft.trajectory.crossings.back().t - 400.0;
    CHECK_THAT(rta->slack(), WithinAbs(late, 0.06));
    REQUIRE(soft.unable.size() == 1);
    CHECK(soft.unable[0].find("UNABLE RTA B") != std::string::npos);
    CHECK(soft.unable[0].find("s late") != std::string::npos);
    // Least lateness: the fastest admissible Mach.
    CHECK_THAT(soft.best.cruise_mach, WithinAbs(os.bounds.mach_max, 1e-9));
    CHECK(soft.trajectory.penalty > 0);
    CHECK(soft.diagnostics.contains("optimizer.relaxed"));
}

TEST_CASE("Hard vs soft: a reachable plan carries exactly zero slack", "[constraints][soft][optimizer]") {
    FlightPlan plan = equator_leg();
    plan.legs[1].rta = TimeWindow{-kInf, 700.0, 0.0, "at or before 700 s"};
    Level L = clock_run(plan);
    L.sc.problem.soft.time = true;
    L.sc.problem.soft.altitude = true;
    L.sc.problem.soft.speed = true;
    OptimizerSettings os = test::quick_optimizer(L.sc.optimizer);
    const OptimizationResult r = optimize(L.sc.problem, L.prof, os);
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedFeasible);
    CHECK(r.trajectory.all_met());
    CHECK(r.trajectory.penalty == 0.0);
    CHECK(r.unable.empty());
    CHECK_FALSE(r.diagnostics.contains("optimizer.relaxed"));
}

TEST_CASE("Hard vs soft: an altitude that cannot be made is reported in feet", "[constraints][soft][optimizer]") {
    // FL350 at A; "at or below FL250" only 12 NM later at B: about 30 NM are needed.
    FlightPlan plan = equator_leg();
    plan.legs[1].fix = geo::direct(plan.legs[0].fix, 90.0, 12 * units::nm).point;
    Diagnostics d;
    fr::DatumContext c;
    plan.legs[1].altitude = fr::parse_altitude_window("at or below FL250", c, d, "x")->front();
    Level L = level_run(plan, 35000 * units::ft, 0.78);
    Problem& p = L.sc.problem;
    p.gate.altitude = plan.legs[1].altitude;  // the end needs the descent
    L.prof.tod_station = 0;
    OptimizerSettings os = test::quick_optimizer(L.sc.optimizer);
    os.bounds.mach_grid = 1;
    p.soft.altitude = true;
    const OptimizationResult r = optimize(p, L.prof, os);
    INFO(r.reason);
    REQUIRE(r.outcome == OptimizationOutcome::VerifiedWithSlack);
    const MarginRecord* alt = r.trajectory.margin("alt.B");
    REQUIRE(alt);
    CHECK(alt->soft);
    CHECK(alt->slack() > 1000.0);  // thousands of feet high
    REQUIRE_FALSE(r.unable.empty());
    CHECK(r.unable[0].find("ft high") != std::string::npos);
    CHECK(event(r.trajectory, "alert", "UNABLE ALT B"));
}

TEST_CASE("Scenario JSON: constraint forms, tolerances, soft policy and speed rules", "[constraints][scenario]") {
    const char* json = R"({
      "schema": "strangetide.scenario/1",
      "name": "constraints",
      "epoch": "2026-11-27T06:00:00Z",
      "aircraft": "synthetic",
      "qnh": "1010 hPa",
      "rta_tolerance": "10 s",
      "altitude_tolerance": "50 ft",
      "constraints": {"soft": ["rta", "speed"], "weights": {"rta": {"w": 2.0, "a": 5.0}}},
      "speed_persistence": "all",
      "speed_limit": {"ias": "230 kt", "below": "8000 ft"},
      "route": {"legs": [
         {"fix": "SYNA", "position": "13.4, 109.4"},
         {"fix": "SYNB", "position": "11.4, 107.4", "rta": "at 06:23Z", "altitude": "at FL200",
          "speed": "at or below 300 kt/M0.74"},
         {"fix": "SYNC", "position": "11.4, 106.4", "rta": {"at_or_after": "06:30Z"}, "clear_speed": true},
         {"fix": "SYNG", "position": "11.4, 104.6", "rta": {"at": "2700 s", "tolerance": "20 s"}}
      ]},
      "initial": {"position": "SYNA", "altitude": "FL250", "speed": "M0.70"}
    })";
    Diagnostics d;
    auto sc = parse_scenario_json(json, ".", d);
    INFO(d.to_string());
    REQUIRE(sc);
    const Problem& p = sc->problem;
    CHECK(p.soft.time);
    CHECK(p.soft.speed);
    CHECK_FALSE(p.soft.altitude);
    CHECK(p.soft.w_time == 2.0);
    CHECK(p.soft.a_time == 5.0);
    const auto& legs = p.route.plan().legs;
    REQUIRE(legs[1].rta);
    CHECK(legs[1].rta->form() == ConstraintForm::At);
    CHECK_THAT(legs[1].rta->earliest, WithinAbs(23 * 60.0, 1e-9));
    CHECK_THAT(legs[1].rta->tolerance, WithinAbs(10.0, 1e-12));  // the scenario default
    CHECK_THAT(legs[1].altitude->tolerance / units::ft, WithinAbs(50.0, 1e-9));
    CHECK_THAT(legs[1].speed->mach_upper, WithinAbs(0.74, 1e-12));
    CHECK(legs[2].rta->form() == ConstraintForm::AtOrAbove);
    CHECK(legs[2].clears_speed_limits);
    CHECK_THAT(legs[3].rta->tolerance, WithinAbs(20.0, 1e-12));
    CHECK_THAT(legs[3].rta->earliest, WithinAbs(2700.0, 1e-9));
    CHECK(sc->baseline.persist_all_speed_limits);
    CHECK_THAT(sc->baseline.speed_limit_ias / units::kt, WithinAbs(230.0, 1e-9));
    CHECK_THAT(sc->baseline.speed_limit_altitude / units::ft, WithinAbs(8000.0, 1e-9));
    // Soft margins are flagged in the rollout; altitude stays hard.
    const Trajectory t = simulate(p, sc->baseline, sc->optimizer.rollout);
    REQUIRE(t.margin("rta.LEG 1 SYNB"));
    CHECK(t.margin("rta.LEG 1 SYNB")->soft);
    REQUIRE(t.margin("alt.LEG 1 SYNB"));
    CHECK_FALSE(t.margin("alt.LEG 1 SYNB")->soft);
    Diagnostics bad;
    std::string s = json;
    s.replace(s.find("\"speed\"]"), 8, "\"fuel\"]");
    CHECK_FALSE(parse_scenario_json(s, ".", bad));
    CHECK(bad.contains("schema.constraints"));
}
