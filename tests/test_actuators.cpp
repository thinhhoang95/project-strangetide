// Plan section 5, "Transit and event resolution", and the IAS placard
// calibration fixture from "Air data and source units".

#include <algorithm>

#include "test_helpers.hpp"

using namespace strangetide;

namespace {

// A decelerating descent at 10,000 ft QNH, 260 kt IAS, with the deceleration
// schedule active from t = 0 and a CAS target below every flap placard.
struct DecelSetup {
    Problem problem;
    ProfileParams profile;
};

DecelSetup decel_setup(ConfigSequence sequence) {
    Scenario sc = make_first_build_scenario(0.0);
    DecelSetup s{sc.problem, sc.baseline};
    Problem& p = s.problem;
    p.initial.altitude = 10000 * units::ft;
    p.initial.altitude_datum = AltitudeDatum::Qnh;
    p.initial.speed = 260 * units::kt;
    p.initial.speed_basis = airdata::SpeedBasis::IAS;
    p.initial.zero_fuel_mass = 56000;
    p.initial.fuel = 6000;
    p.gate = GateSpec{};
    p.config_sequences = {std::move(sequence)};
    s.profile.descent_mode = DescentMode::Speed;  // the fixture schedules the deceleration onset explicitly
    s.profile.tod_station = -1e9;
    s.profile.decel_station = -1e9;
    s.profile.descent_cas = 180 * units::kt;
    s.profile.speed_limit_ias = 0;
    s.profile.config_sequence = 0;
    return s;
}

SimSettings fixed_step(double h, double duration) {
    SimSettings s;
    s.integrator = IntegratorKind::RK4;
    s.step_enroute = h;
    s.step_terminal = h;
    s.max_duration = duration;
    s.sample_interval = 0.0;
    return s;
}

const EventRecord* find_event(const Trajectory& t, const std::string& kind, const std::string& detail) {
    for (const auto& e : t.events) {
        if (e.kind == kind && e.detail.find(detail) != std::string::npos) return &e;
    }
    return nullptr;
}

std::size_t event_index(const Trajectory& t, const EventRecord* e) {
    return e ? static_cast<std::size_t>(e - t.events.data()) : t.events.size();
}

}  // namespace

TEST_CASE("Actuator transit is physical, independent of the outer step", "[actuator][fixture]") {
    using K = ConfigStep::Kind;
    for (double h : {1.0, 0.7, 0.25}) {
        DYNAMIC_SECTION("outer step " << h << " s") {
            DecelSetup s = decel_setup({ConfigStep{K::SpeedbrakeExtend, 0}});
            s.problem.aircraft.speedbrake_extend_rate = 0.05;  // 0 -> 1 at 0.05/s
            const Trajectory t = simulate(s.problem, s.profile, fixed_step(h, 30.0));
            REQUIRE(t.status == RunStatus::TimeLimit);
            const EventRecord* arrived = find_event(t, "actuator", "speedbrake at 1");
            REQUIRE(arrived);
            CHECK_THAT(arrived->t, WithinAbs(20.0, 1e-9));
            double at10 = -1;
            for (std::size_t i = 0; i < t.samples.size(); ++i) {
                const auto& smp = t.samples[i];
                const double expected = std::min(1.0, 0.05 * smp.t);
                CHECK_THAT(smp.speedbrake, WithinAbs(expected, 1e-9));
                if (i > 0 && t.samples[i - 1].t <= 10.0 && smp.t >= 10.0) {
                    const auto& prev = t.samples[i - 1];
                    at10 = prev.speedbrake + (smp.speedbrake - prev.speedbrake) * (10.0 - prev.t) / (smp.t - prev.t);
                }
            }
            CHECK_THAT(at10, WithinAbs(0.5, 1e-9));
        }
    }
}

TEST_CASE("Speed gate and spoiler/flap conflict resolve inside one outer step", "[actuator][events][fixture]") {
    using K = ConfigStep::Kind;
    auto run = [](double h) {
        DecelSetup s = decel_setup({ConfigStep{K::SpeedbrakeExtend, 0}, ConfigStep{K::Flap, 1}});
        s.problem.aircraft.speedbrake_max_flap_detent = 0;  // no speedbrake with any flap
        return simulate(s.problem, s.profile, fixed_step(h, 150.0));
    };
    // The 4 s outer step contains the speed gate and the conflict; its event logic
    // must hold. Event *times* are compared at steps that resolve the shortest
    // physical lag (tau_gamma = 3 s), since trajectory discretization error moves them.
    const Trajectory outer = run(4.0);
    const Trajectory coarse = run(1.0);
    const Trajectory fine = run(0.25);
    for (const Trajectory* t : {&outer, &coarse, &fine}) {
        const EventRecord* sb_out = find_event(*t, "config", "speedbrake extend selected");
        const EventRecord* gate = find_event(*t, "config", "speedbrake retract before flap 1");
        const EventRecord* sb_in = find_event(*t, "actuator", "speedbrake at 0");
        const EventRecord* flap_sel = find_event(*t, "config", "flap 1 selected");
        CHECK(find_event(*t, "config", "speedbrake retracted; flap step re-evaluated"));
        const EventRecord* flap_in = find_event(*t, "actuator", "flap at 1");
        REQUIRE(sb_out);
        REQUIRE(gate);
        REQUIRE(sb_in);
        REQUIRE(flap_sel);
        REQUIRE(flap_in);
        // Event order: speed gate -> speedbrake retraction -> delayed flap -> flap arrival.
        CHECK(event_index(*t, sb_out) < event_index(*t, gate));
        CHECK(event_index(*t, gate) < event_index(*t, sb_in));
        CHECK(event_index(*t, sb_in) <= event_index(*t, flap_sel));
        CHECK(event_index(*t, flap_sel) < event_index(*t, flap_in));
        // Physical travel: 1.0 / 0.2 per s = 5 s retraction, then 8 s flap travel.
        CHECK_THAT(sb_in->t - gate->t, WithinAbs(5.0, 1e-6));
        CHECK_THAT(flap_in->t - sb_in->t, WithinAbs(8.0, 1e-6));
        // The gate fired at the permission speed: VFE1 230 kt - (5 kt margin - 1 kt).
        const auto it = std::find_if(t->samples.begin(), t->samples.end(),
                                     [&](const TrajectorySample& s) { return std::abs(s.t - gate->t) < 1e-9; });
        REQUIRE(it != t->samples.end());
        CHECK_THAT(it->ias / units::kt, WithinAbs(226.0, 0.05));
        // Signed margins: no overlap, no VFE exceedance while the flap moves.
        const MarginRecord* overlap = t->margin("config.speedbrake_flap");
        REQUIRE(overlap);
        CHECK(overlap->satisfied());
        const MarginRecord* vfe = t->margin("envelope.vfe");
        REQUIRE(vfe);
        CHECK(vfe->margin > 0.0);
    }
    // Repeatable regardless of the outer step.
    CHECK_THAT(find_event(coarse, "config", "speedbrake retract")->t,
               WithinAbs(find_event(fine, "config", "speedbrake retract")->t, 0.05));
    CHECK_THAT(find_event(coarse, "actuator", "flap at 1")->t,
               WithinAbs(find_event(fine, "actuator", "flap at 1")->t, 0.05));
}

TEST_CASE("IAS placard with nonzero calibration moves the extension event", "[airdata][events][fixture]") {
    using K = ConfigStep::Kind;
    DecelSetup a = decel_setup({ConfigStep{K::Flap, 1}});
    DecelSetup b = decel_setup({ConfigStep{K::Flap, 1}});
    // Start both runs from the same physical state (CAS), so only the placard's
    // IAS-to-CAS conversion differs between them.
    for (DecelSetup* s : {&a, &b}) {
        s->problem.initial.speed = 260 * units::kt;
        s->problem.initial.speed_basis = airdata::SpeedBasis::CAS;
    }
    // Synthetic clean-configuration position error: CAS = IAS + 3 kt.
    b.problem.aircraft.flaps[0].ias_correction =
        Table("ias_correction.0", "m/s", {TableAxis{"ias", "m/s", {50 * units::kt, 400 * units::kt}}},
              {3 * units::kt, 3 * units::kt});
    const Trajectory ta = simulate(a.problem, a.profile, fixed_step(0.25, 150.0));
    const Trajectory tb = simulate(b.problem, b.profile, fixed_step(0.25, 150.0));
    const EventRecord* ea = find_event(ta, "config", "flap 1 selected");
    const EventRecord* eb = find_event(tb, "config", "flap 1 selected");
    REQUIRE(ea);
    REQUIRE(eb);
    // The IAS 226 kt permission is CAS 226 kt in run A and CAS 229 kt in run B. The
    // trajectories coincide before either event, so run A's CAS history predicts B.
    double t_pred = -1;
    for (std::size_t i = 1; i < ta.samples.size(); ++i) {
        const double c0 = ta.samples[i - 1].cas / units::kt, c1 = ta.samples[i].cas / units::kt;
        if (c0 > 229.0 && c1 <= 229.0) {
            t_pred = ta.samples[i - 1].t + (229.0 - c0) / (c1 - c0) * (ta.samples[i].t - ta.samples[i - 1].t);
            break;
        }
    }
    REQUIRE(t_pred > 0);
    CHECK_THAT(eb->t, WithinAbs(t_pred, 0.05));
    CHECK(ea->t - eb->t > 4.0);  // 3 kt earlier at roughly 0.5 kt/s
}

TEST_CASE("Speedbrake commanded and flap selected at the same instant: no wait, no deployment", "[actuator][events]") {
    // Review 1: a flap command must not wait for a spoiler retraction that was
    // never scheduled. Below the flap 1 permission speed from the start, SB+ and
    // F1 execute in the same sequencer pass: the extension is cancelled before
    // any motion and the flap is selected at once.
    using K = ConfigStep::Kind;
    DecelSetup s = decel_setup({ConfigStep{K::SpeedbrakeExtend, 0}, ConfigStep{K::Flap, 1}});
    s.problem.aircraft.speedbrake_max_flap_detent = 0;
    s.problem.initial.speed = 215 * units::kt;
    const Trajectory t = simulate(s.problem, s.profile, fixed_step(0.5, 60.0));
    INFO(t.status_detail);
    const EventRecord* cancelled = find_event(t, "config", "speedbrake extension cancelled for flap 1");
    const EventRecord* flap_sel = find_event(t, "config", "flap 1 selected");
    REQUIRE(cancelled);
    REQUIRE(flap_sel);
    CHECK(cancelled->t == 0.0);
    CHECK(flap_sel->t == 0.0);
    CHECK_FALSE(find_event(t, "config", "speedbrake retract before flap"));
    REQUIRE(find_event(t, "actuator", "flap at 1"));
    for (const auto& smp : t.samples) CHECK(smp.speedbrake == 0.0);
    const MarginRecord* overlap = t.margin("config.speedbrake_flap");
    if (overlap) CHECK(overlap->satisfied());
}
