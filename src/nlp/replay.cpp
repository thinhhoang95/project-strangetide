#include "strangetide/nlp/replay.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <sstream>
#include <unordered_map>

#include "strangetide/atmosphere.hpp"
#include "strangetide/guidance.hpp"
#include "strangetide/nlp/initial_guess.hpp"

namespace strangetide::nlp {

namespace {

constexpr double kKt = units::kt;

double tolerance_for(const std::string& unit) {
    if (unit == "kt") return 0.05;
    if (unit == "Mach") return 1e-4;
    if (unit == "g") return 1e-3;
    if (unit == "deg") return 0.05;
    if (unit == "ft") return 1.0;
    if (unit == "NM") return 1e-4;
    if (unit == "s") return 0.05;
    if (unit == "kg") return 0.1;
    return 1e-6;
}

double placard_value(const SpeedPlacard& p, const airdata::AirDataState& air) {
    const double m = p.margin(air);
    return p.basis == airdata::SpeedBasis::Mach ? m : m / kKt;
}

// The soft-constraint penalty of one missed margin, as the simulator computes it.
double soft_penalty(const MarginRecord& m, const SoftConstraintPolicy& sp) {
    double s = m.slack();
    if (m.id.rfind("rta.", 0) == 0) return sp.w_time * (s * s + sp.a_time * s);
    if (m.kind == "altitude") return sp.w_altitude * (s * s + sp.a_altitude * s);
    if (m.unit == "Mach") s *= 600.0;
    return sp.w_speed * (s * s + sp.a_speed * s);
}

// One control interval of the NLP solution.
struct Seg {
    const PhaseSpec* ph = nullptr;
    std::size_t phase = 0, interval = 0;
    double t0 = 0, h = 0;          // interval start and length
    double phase_t0 = 0, duration = 0;
    NlpU u{};
};

template <class F>
NlpX dopri(F&& f, double t, const NlpX& y, double h, double rtol, double* err) {
    static constexpr double c2 = 1.0 / 5, c3 = 3.0 / 10, c4 = 4.0 / 5, c5 = 8.0 / 9;
    static constexpr double a21 = 1.0 / 5;
    static constexpr double a31 = 3.0 / 40, a32 = 9.0 / 40;
    static constexpr double a41 = 44.0 / 45, a42 = -56.0 / 15, a43 = 32.0 / 9;
    static constexpr double a51 = 19372.0 / 6561, a52 = -25360.0 / 2187, a53 = 64448.0 / 6561, a54 = -212.0 / 729;
    static constexpr double a61 = 9017.0 / 3168, a62 = -355.0 / 33, a63 = 46732.0 / 5247, a64 = 49.0 / 176,
                            a65 = -5103.0 / 18656;
    static constexpr double b1 = 35.0 / 384, b3 = 500.0 / 1113, b4 = 125.0 / 192, b5 = -2187.0 / 6784, b6 = 11.0 / 84;
    static constexpr double e1 = 71.0 / 57600, e3 = -71.0 / 16695, e4 = 71.0 / 1920, e5 = -17253.0 / 339200,
                            e6 = 22.0 / 525, e7 = -1.0 / 40;
    static constexpr double atol[kNx] = {1e-3, 1e-4, 1e-6, 1e-5};
    NlpX k1 = f(t, y), k2, k3, k4, k5, k6, k7, tmp, out;
    for (std::size_t i = 0; i < kNx; ++i) tmp[i] = y[i] + h * a21 * k1[i];
    k2 = f(t + c2 * h, tmp);
    for (std::size_t i = 0; i < kNx; ++i) tmp[i] = y[i] + h * (a31 * k1[i] + a32 * k2[i]);
    k3 = f(t + c3 * h, tmp);
    for (std::size_t i = 0; i < kNx; ++i) tmp[i] = y[i] + h * (a41 * k1[i] + a42 * k2[i] + a43 * k3[i]);
    k4 = f(t + c4 * h, tmp);
    for (std::size_t i = 0; i < kNx; ++i) tmp[i] = y[i] + h * (a51 * k1[i] + a52 * k2[i] + a53 * k3[i] + a54 * k4[i]);
    k5 = f(t + c5 * h, tmp);
    for (std::size_t i = 0; i < kNx; ++i) {
        tmp[i] = y[i] + h * (a61 * k1[i] + a62 * k2[i] + a63 * k3[i] + a64 * k4[i] + a65 * k5[i]);
    }
    k6 = f(t + h, tmp);
    for (std::size_t i = 0; i < kNx; ++i) out[i] = y[i] + h * (b1 * k1[i] + b3 * k3[i] + b4 * k4[i] + b5 * k5[i] + b6 * k6[i]);
    if (err) {
        k7 = f(t + h, out);
        double sum = 0;
        for (std::size_t i = 0; i < kNx; ++i) {
            const double e = h * (e1 * k1[i] + e3 * k3[i] + e4 * k4[i] + e5 * k5[i] + e6 * k6[i] + e7 * k7[i]);
            const double sc = atol[i] + rtol * std::max(std::abs(y[i]), std::abs(out[i]));
            sum += (e / sc) * (e / sc);
        }
        *err = std::sqrt(sum / static_cast<double>(kNx));
    }
    return out;
}

class Replayer {
public:
    Replayer(const Problem& P, const ProfileParams& prof, const ArrivalSpec& spec, const WarmStart& sol,
             const NlpReplayTolerances& tol)
        : P_(P), prof_(prof), spec_(spec), sol_(sol), tol_(tol), ac_(P.aircraft),
          K_(make_model_constants(P.aircraft, P.model)) {}

    NlpReplayReport run();

private:
    // A route crossing (or an NLP station event) along the replay.
    struct Ev {
        double s = 0;
        int rc = -1;  // index into route.crossings(); -1: an NLP phase end with no route crossing (time check only)
        int leg = -1;
        bool gate = false;
        double t_nlp = kNaN;  // the NLP's phase-end time at this event (NaN: no phase ends here)
        std::string label;
    };

    const Problem& P_;
    const ProfileParams& prof_;
    const ArrivalSpec& spec_;
    const WarmStart& sol_;
    const NlpReplayTolerances& tol_;
    const AircraftModel& ac_;
    ModelConstants K_;
    Trajectory tr_;
    std::unordered_map<std::string, std::size_t> index_;
    bool ood_ = false;
    double last_sample_t_ = -kInf;
    // Persisting speed caps in force (the simulator's state, from the route's
    // crossings as the replay passes them; never from the NLP's phases).
    std::vector<GuidanceState::SpeedCap> persist_;
    std::map<std::string, std::string> unable_;

    void config(const Seg& g, double t, double& flap, double& gear) const {
        const double frac = g.ph->config.transit && g.duration > 0
                                ? std::clamp((t - g.phase_t0) / g.duration, 0.0, 1.0)
                                : 0.0;
        flap = g.ph->config.flap_at(frac);
        gear = g.ph->config.gear_at(frac);
    }

    NlpX rhs(const Seg& g, double t, const NlpX& y, NativeStage* keep = nullptr) {
        double flap = 0, gear = 0;
        config(g, t, flap, gear);
        ++tr_.rhs_evaluations;
        if (tol_.smooth_model && !keep) {
            const double frac = g.ph->config.transit && g.duration > 0
                                    ? std::clamp((t - g.phase_t0) / g.duration, 0.0, 1.0)
                                    : 0.0;
            const StageEval<double> e = smooth_stage(*tol_.smooth_model, K_, y, g.u, t, frac, g.ph->config);
            return {e.sdot, e.hdot, e.vdot, e.mdot};
        }
        NativeStage ns;
        native_stage(P_, t, y, g.u, flap, gear, ns);
        // A table exit counts where margins are taken (samples and crossings).
        if (keep) {
            if (ns.out_of_domain) ood_ = true;
            *keep = ns;
        }
        return ns.xdot;
    }

    bool is_soft(const std::string& id) const {
        const SoftConstraintPolicy& sp = P_.soft;
        auto starts = [&](std::string_view p) { return id.rfind(p, 0) == 0; };
        if (starts("rta.")) return sp.time;
        if (starts("alt.") || id == "gate.altitude") return sp.altitude;
        if (starts("speed.") || id == "gate.speed" || starts("procedure.speed_persistence.")) return sp.speed;
        return false;
    }

    void record(const std::string& id, const char* kind, const std::string& unit, double v, double tol, int leg,
                double t) {
        auto it = index_.find(id);
        if (it == index_.end()) {
            MarginRecord r;
            r.id = id;
            r.kind = kind;
            r.unit = unit;
            r.tolerance = tol;
            r.soft = is_soft(id);
            it = index_.emplace(id, tr_.margins.size()).first;
            tr_.margins.push_back(std::move(r));
        }
        MarginRecord& r = tr_.margins[it->second];
        // A non-finite value is a violation, never a silent pass.
        if (!std::isfinite(v)) v = -kInf;
        if (!r.evaluated || v < r.margin) {
            r.margin = v;
            r.t = t;
            r.leg_index = leg;
            const auto& legs = P_.route.plan().legs;
            r.leg_id = leg >= 0 && leg < static_cast<int>(legs.size()) ? legs[static_cast<std::size_t>(leg)].id : "";
            r.evaluated = true;
        }
    }

    void margins(const Seg& g, double t, const NlpX& y) {
        NativeStage ns;
        rhs(g, t, y, &ns);
        const StageContext& c = ns.ctx;
        const airdata::AirDataState& air = c.air;
        const int seg_i = P_.route.segment_at(y[kS]);
        const RouteSegment& seg = P_.route.segments()[static_cast<std::size_t>(seg_i)];
        const int leg = seg.leg_index;
        auto unit_of = [](const SpeedPlacard& p) { return std::string(p.basis == airdata::SpeedBasis::Mach ? "Mach" : "kt"); };
        auto add = [&](const std::string& id, const char* kind, const std::string& unit, double v) {
            record(id, kind, unit, v, tolerance_for(unit), leg, t);
        };
        add("envelope.vmo", "placard", unit_of(ac_.vmo), placard_value(ac_.vmo, air));
        add("envelope.mmo", "placard", "Mach", placard_value(ac_.mmo, air));
        if (c.flap > 1e-9) {
            const SpeedPlacard& vfe = ac_.vfe_for_position(c.flap);
            add("envelope.vfe", "placard", unit_of(vfe), placard_value(vfe, air));
        }
        if (c.gear > 1e-9) add("envelope.vle", "placard", unit_of(ac_.vle), placard_value(ac_.vle, air));
        if (g.ph->config.gear_b > g.ph->config.gear_a) {
            add("envelope.vlo_extend", "placard", unit_of(ac_.vlo_extend), placard_value(ac_.vlo_extend, air));
        }
        add("envelope.min_speed", "envelope", "kt", (air.cas - min_operating_cas(c, ac_)) / kKt);
        // ns.n is the coordinated-turn load on an arc (native_stage banks for the path).
        add("envelope.lift", "envelope", "g", c.n_stall - std::clamp(ns.n, ac_.n_cmd_min, ac_.n_cmd_max));
        if (c.flap < 1e-6) {
            add("envelope.buffet", "envelope", "g", c.n_buffet - ns.n);
            if (g.ph->kind == PhaseKind::Cruise) add("envelope.buffet_reserve", "envelope", "g", c.n_buffet - ac_.maneuver_reserve_g);
        }
        add("envelope.load", "envelope", "g", c.aero.n_struct_max - ns.n);
        add("envelope.bank", "envelope", "deg", (ac_.bank_max_phys - std::abs(c.bank)) / units::deg);
        {
            const double n_avail = std::min({ac_.n_cmd_max, c.n_stall, c.n_buffet});
            const double cg = std::cos(c.gamma);
            const double lim = n_avail > cg ? std::acos(cg / n_avail) : -1.0 * units::deg;
            add("envelope.bank_available", "envelope", "deg", (lim - std::abs(c.bank)) / units::deg);
        }
        add("envelope.ceiling", "envelope", "ft", (ac_.max_operating_pressure_altitude - air.pressure_altitude) / units::ft);
        if (prof_.speed_limit_ias > 0 && atmosphere::baro_altitude(air.p, P_.qnh) < prof_.speed_limit_altitude) {
            add("envelope.speed_limit", "procedure", "kt", (effective_speed_limit_cas(c, ac_, prof_) - air.cas) / kKt);
        }
        if (seg.speed_limit_ias < 1e100) add("procedure.hold_speed", "speed", "kt", (seg.speed_limit_ias - air.ias) / kKt);
        // Persisting limits in their own basis (CAS/IAS below each pair's
        // crossover, Mach above), as the simulator checks them.
        const auto& legs = P_.route.plan().legs;
        for (const GuidanceState::SpeedCap& cap : persist_) {
            const SpeedBound b = cap.at(air.p);
            const bool mach = b.basis == airdata::SpeedBasis::Mach;
            const double v = airdata::speed_in_basis(air, b.basis);
            const std::string id =
                "procedure.speed_persistence." +
                (cap.leg_index >= 0 ? legs[static_cast<std::size_t>(cap.leg_index)].id : std::string());
            add(id, "speed", mach ? "Mach" : "kt", (b.value - v) / (mach ? 1.0 : kKt));
        }
        if (c.spoiler > 1e-6) {
            add("config.speedbrake_flap", "configuration", "detent",
                static_cast<double>(ac_.speedbrake_max_flap_detent) - c.flap);
        }
        if (std::abs(c.bank) > 1e-9) {
            // A fixed-path reduction must still show the turn is flyable: the bank
            // of the coordinated turn that holds the arc at this ground speed
            // against the commanded limit.
            add("turn.bank", "route", "deg", (ac_.bank_max_cmd - std::abs(c.bank)) / units::deg);
        }
        sample(g, t, y, ns);
    }

    void sample(const Seg& g, double t, const NlpX& y, const NativeStage& ns, bool force = false) {
        if (!force && t - last_sample_t_ < tol_.sample_interval - 1e-9) return;
        last_sample_t_ = t;
        const StageContext& c = ns.ctx;
        TrajectorySample s;
        s.t = t;
        s.lat_deg = c.lat / units::deg;
        s.lon_deg = geo::wrap180(c.lon / units::deg);
        s.h_ell = y[kHe];
        s.h_msl = c.air.h_msl;
        s.pressure_altitude = c.air.pressure_altitude;
        s.qnh_altitude = atmosphere::baro_altitude(c.air.p, P_.qnh);
        s.tas = c.air.tas;
        s.cas = c.air.cas;
        s.ias = c.air.ias;
        s.mach = c.air.mach;
        s.ground_speed = c.air.ground_speed;
        s.track_deg = geo::wrap360(c.track / units::deg);
        s.heading_deg = geo::wrap360(c.psi / units::deg);
        s.gamma_deg = g.u[kGammaU] / units::deg;
        s.bank_deg = c.bank / units::deg;
        s.mass = y[kM];
        s.fuel_used = spec_.x0[kM] - y[kM];
        s.thrust = ns.thrust;
        s.fuel_flow = ns.fuel_flow;
        s.flap = c.flap;
        s.speedbrake = c.spoiler;
        s.gear = c.gear;
        s.load_factor = ns.n;
        s.station = y[kS];
        s.cross_track = 0;
        s.mode = g.ph->kind == PhaseKind::Climb  ? VerticalMode::Climb
                 : g.ph->kind == PhaseKind::Cruise ? VerticalMode::Cruise
                 : g.ph->kind == PhaseKind::Hold   ? VerticalMode::AltitudeHold
                                                   : VerticalMode::Descent;
        tr_.samples.push_back(s);
    }

    // Restriction margins at a crossing, as the simulator records them.
    void crossing(const Seg& g, double t, const NlpX& y, const Ev& ev) {
        NativeStage ns;
        rhs(g, t, y, &ns);
        const StageContext& c = ns.ctx;
        const auto& legs = P_.route.plan().legs;
        const int leg_index = ev.leg;
        const PlanLeg& leg = legs[static_cast<std::size_t>(leg_index)];
        const RouteCrossing* rc = ev.rc >= 0 ? &P_.route.crossings()[static_cast<std::size_t>(ev.rc)] : nullptr;
        if (!rc && !ev.gate) {
            tr_.events.push_back({t, y[kS], "phase end", ev.label});
            return;
        }
        CrossingRecord r;
        r.leg_index = leg_index;
        r.fix = leg.fix_ident;
        r.leg_id = leg.id;
        r.t = t;
        r.station = y[kS];
        r.pressure_altitude = c.air.pressure_altitude;
        r.qnh_altitude = atmosphere::baro_altitude(c.air.p, P_.qnh);
        r.h_msl = c.air.h_msl;
        r.ias = c.air.ias;
        r.cas = c.air.cas;
        r.mach = c.air.mach;
        r.ground_speed = c.air.ground_speed;
        r.mass = y[kM];
        r.flap = c.flap;
        r.gear = c.gear;
        r.kind = rc ? rc->kind : CrossingKind::RouteEnd;
        r.lat_deg = c.lat / units::deg;
        r.lon_deg = geo::wrap180(c.lon / units::deg);
        tr_.crossings.push_back(r);
        tr_.events.push_back({t, y[kS], "crossing", leg.fix_ident + " (" + leg.id + ")"});
        sample(g, t, y, ns, true);

        const bool hold = rc && rc->kind == CrossingKind::HoldPassage;
        // An intermediate passage of a hold: no restriction is evaluated there.
        if (hold && rc->hold_lap < rc->hold_laps) return;
        if (hold && leg.hold && leg.hold->exit == HoldSpec::Exit::Time) {
            record("hold.exit_time." + leg.id, "time", "s", t - leg.hold->exit_time, tolerance_for("s"), leg_index, t);
        }

        auto altitude_margin = [&](const AltitudeWindow& w, const std::string& id) {
            const double h = altitude_in_datum(c, w.datum, w.altimeter_setting);
            const double low = w.has_lower() ? h - w.lower : kInf, high = w.has_upper() ? w.upper - h : kInf;
            const double m = std::min(low, high) / units::ft;
            const double tol = std::max(tolerance_for("ft"), w.tolerance / units::ft);
            record(id, "altitude", "ft", m, tol, leg_index, t);
            if (m < -tol) {
                std::ostringstream os;
                os << "UNABLE ALT " << leg.fix_ident << ": " << std::lround(-m - tol) << " ft " << (high < low ? "high" : "low")
                   << " (" << w.published << ")";
                unable_[id] = os.str();
            }
        };
        auto speed_margin = [&](const SpeedWindow& w, const std::string& id) {
            double best = kInf, best_tol = 0;
            std::string best_unit = "kt";
            auto eval = [&](const std::optional<SpeedBound>& b, bool upper) {
                if (!b) return;
                const bool mach = b->basis == airdata::SpeedBasis::Mach;
                const double scale = mach ? 1.0 : kKt;
                const double v = airdata::speed_in_basis(c.air, b->basis);
                const double m = (upper ? b->value - v : v - b->value) / scale;
                const std::string unit = mach ? "Mach" : "kt";
                const double tol = std::max(tolerance_for(unit), w.tolerance_for(b->basis) / scale);
                const double score = (m + tol) * (mach ? 600.0 : 1.0);
                const double best_score = (best + best_tol) * (best_unit == "Mach" ? 600.0 : 1.0);
                if (best == kInf || score < best_score) {
                    best = m;
                    best_tol = tol;
                    best_unit = unit;
                }
            };
            eval(w.lower_at(c.air.p), false);
            eval(w.upper_at(c.air.p), true);
            if (best < kInf) {
                record(id, "speed", best_unit, best, best_tol, leg_index, t);
                if (best < -best_tol) unable_[id] = "UNABLE SPD " + leg.fix_ident + " (" + w.published + ")";
            }
        };
        int n = 0;
        // A CA/FA/VA window is the leg's termination, not a crossing check (as the simulator).
        for (const AltitudeWindow* w : altitude_windows(leg)) {
            if (has_altitude_termination(leg.type)) break;
            altitude_margin(*w, "alt." + leg.id + (n++ ? "#" + std::to_string(n) : std::string()));
        }
        n = 0;
        for (const SpeedWindow* w : speed_windows(leg)) {
            speed_margin(*w, "speed." + leg.id + (n++ ? "#" + std::to_string(n) : std::string()));
        }
        // Cumulative persistence: in force after this crossing until a fix clears it.
        if (!hold) persist_speed_limits(persist_, leg, leg_index, prof_);
        if (leg.rta) {
            const TimeWindow& w = *leg.rta;
            const double m = std::min(w.has_earliest() ? t - w.earliest : kInf, w.has_latest() ? w.latest - t : kInf);
            const double tol = std::max(tolerance_for("s"), w.tolerance);
            record("rta." + leg.id, "time", "s", m, tol, leg_index, t);
            if (m < -tol) {
                std::ostringstream os;
                os.setf(std::ios::fixed);
                os.precision(1);
                os << "UNABLE RTA " << leg.fix_ident << ": " << (-m - tol) << " s "
                   << (w.has_latest() && t > w.latest ? "late" : "early");
                unable_["rta." + leg.id] = os.str();
            }
        }
        if (ev.gate) {
            const GateSpec& gs = P_.gate;
            if (gs.altitude) altitude_margin(*gs.altitude, "gate.altitude");
            if (gs.speed) speed_margin(*gs.speed, "gate.speed");
            if (gs.min_flap_detent >= 0) {
                record("gate.flap", "configuration", "detent", c.flap - gs.min_flap_detent, 1e-9, leg_index, t);
            }
            if (gs.gear_down) record("gate.gear", "configuration", "fraction", c.gear - 1.0, 1e-9, leg_index, t);
            if (gs.speedbrake_retracted) {
                record("gate.speedbrake", "configuration", "fraction", -c.spoiler, 1e-9, leg_index, t);
            }
        }
    }
};

NlpReplayReport Replayer::run() {
    const auto wall0 = std::chrono::steady_clock::now();
    NlpReplayReport rep;
    tr_.epoch_unix = P_.epoch_unix;
    tr_.integrator = "Dormand-Prince 5(4) adaptive (NLP replay, reduced along-path model, native stage functions)";
    tr_.model_version = ac_.id + "@" + ac_.version;
    tr_.weather_version = P_.weather->version();
    tr_.t_start = spec_.t0;
    tr_.mass_start = spec_.x0[kM];

    // The NLP's control intervals.
    std::vector<Seg> segs;
    for (std::size_t k = 0; k < spec_.phases.size() && k < sol_.phases.size(); ++k) {
        const PhaseSpec& ph = spec_.phases[k];
        const PhaseRecord& r = sol_.phases[k];
        for (std::size_t i = 0; i + 1 < r.tau.size(); ++i) {
            Seg g;
            g.ph = &ph;
            g.phase = k;
            g.interval = i;
            g.phase_t0 = r.t0;
            g.duration = r.duration;
            g.t0 = r.t0 + r.tau[i] * r.duration;
            g.h = (r.tau[i + 1] - r.tau[i]) * r.duration;
            g.u = r.u[i];
            g.u[kEta] = std::clamp(g.u[kEta], 0.0, 1.0);
            g.u[kSb] = ph.speedbrake ? std::clamp(g.u[kSb], 0.0, 1.0) : 0.0;
            segs.push_back(g);
        }
    }

    // Events: every route crossing between the start and the gate (independent
    // of the phase sequence), plus the NLP's phase-end times where they lie.
    std::vector<Ev> events;
    const double s_start = spec_.x0[kS];
    const auto& cr = P_.route.crossings();
    const auto& legs = P_.route.plan().legs;
    std::vector<std::size_t> at_start;  // crossings at the start itself (evaluated there)
    for (std::size_t j = 0; j < cr.size(); ++j) {
        const RouteCrossing& c = cr[j];
        if (c.station < s_start - 1.0) {
            // Behind the start: not evaluated, but a persisting limit (or a fix that
            // clears them) is in force from the start, as in the simulator.
            if (c.kind != CrossingKind::HoldPassage) {
                persist_speed_limits(persist_, legs[static_cast<std::size_t>(c.leg_index)], c.leg_index, prof_);
            }
            continue;
        }
        if (c.station > spec_.gate_station + 1.0) break;
        Ev ev;
        ev.s = c.station;
        ev.rc = static_cast<int>(j);
        ev.leg = c.leg_index;
        ev.gate = c.leg_index == spec_.gate_leg && c.kind != CrossingKind::HoldPassage;
        ev.label = c.fix_ident + " (" + c.leg_id + ")";
        if (c.station <= s_start) {
            at_start.push_back(events.size());
        }
        events.push_back(ev);
        if (ev.gate) break;
    }
    if (events.empty() || !events.back().gate) {
        Ev ev;
        ev.s = spec_.gate_station;
        ev.leg = spec_.gate_leg;
        ev.gate = true;
        ev.label = "gate";
        events.push_back(ev);
    }
    for (std::size_t k = 0; k < spec_.phases.size() && k < sol_.phases.size(); ++k) {
        const PhaseSpec& ph = spec_.phases[k];
        if (ph.end != PhaseSpec::End::Station) continue;
        const PhaseRecord& r = sol_.phases[k];
        const int leg = ph.gate ? spec_.gate_leg : ph.end_leg >= 0 ? ph.end_leg : ph.leg_index;
        Ev* hit = nullptr;
        for (Ev& ev : events) {
            if (std::abs(ev.s - ph.end_station) < 1.0 && (ph.gate ? ev.gate : ev.leg == leg)) hit = &ev;
        }
        if (hit) {
            hit->t_nlp = r.t0 + r.duration;
            hit->label = ph.to;
        } else {
            Ev ev;
            ev.s = ph.end_station;
            ev.leg = leg;
            ev.t_nlp = r.t0 + r.duration;
            ev.label = ph.to;
            events.insert(std::upper_bound(events.begin(), events.end() - 1, ev,
                                           [](const Ev& a, const Ev& b) { return a.s < b.s; }),
                          ev);
        }
    }
    const PhaseRecord& last = sol_.phases.back();
    rep.t_gate_nlp = last.t0 + last.duration;
    rep.fuel_nlp = spec_.x0[kM] - last.x.back()[kM];

    NlpX y = spec_.x0;
    double t = spec_.t0;
    std::size_t next_event = 0;
    bool reached = false;
    double h_try = 1.0;
    std::size_t phase_logged = static_cast<std::size_t>(-1);
    rep.node_states.resize(sol_.phases.size());
    for (std::size_t k = 0; k < sol_.phases.size(); ++k) rep.node_states[k].assign(sol_.phases[k].x.size(), NlpX{});
    if (!rep.node_states.empty()) rep.node_states[0][0] = y;
    auto node_defect = [&](const Seg& g, const NlpX& yy) {
        rep.node_states[g.phase][g.interval + 1] = yy;
        if (g.phase + 1 < rep.node_states.size() && g.interval + 2 == sol_.phases[g.phase].x.size()) {
            rep.node_states[g.phase + 1][0] = yy;
        }
        const NlpX& xn = sol_.phases[g.phase].x[g.interval + 1];
        for (std::size_t j = 0; j < kNx; ++j) rep.max_defect[j] = std::max(rep.max_defect[j], std::abs(yy[j] - xn[j]));
    };
    auto on_event = [&](const Seg& g, double tc, const NlpX& yc) {
        const Ev& ev = events[next_event];
        crossing(g, tc, yc, ev);
        if (!std::isnan(ev.t_nlp)) {
            const double err = std::abs(tc - ev.t_nlp);
            if (!(err <= rep.max_crossing_time_error)) {
                rep.max_crossing_time_error = std::isfinite(err) ? err : kInf;
                rep.worst_crossing = ev.label;
            }
        }
        ++next_event;
        margins(g, tc, yc);  // with the persistence now in force
        return ev.gate;
    };

    auto advance = [&](const Seg& g, double t_end) {
        auto f = [&](double tt, const NlpX& yy) { return rhs(g, tt, yy); };
        // Margins at the quarter points of [a, b] inside the step from (t, y).
        auto sample_between = [&](double a, double b) {
            for (double th : {0.25, 0.5, 0.75}) {
                const double tt = a + th * (b - a);
                margins(g, tt, tt - t > 1e-12 ? dopri(f, t, y, tt - t, tol_.rel_tol, nullptr) : y);
            }
        };
        while (t < t_end - 1e-12 && !reached) {
            double h = std::min({h_try, tol_.max_step, t_end - t});
            NlpX yn;
            for (;;) {
                double err = 0;
                yn = dopri(f, t, y, h, tol_.rel_tol, &err);
                const double factor = !std::isfinite(err) ? 0.2 : err > 0 ? std::clamp(0.9 * std::pow(err, -0.2), 0.2, 5.0) : 5.0;
                if (err <= 1.0) {
                    h_try = std::min(h * factor, tol_.max_step);
                    break;
                }
                h *= std::max(factor, 0.2);
                if (h < 1e-6) {
                    rep.reason = "replay integration failed (minimum step)";
                    return false;
                }
            }
            // Events inside the step (localized by bisection on re-integration);
            // the step's margins are sampled per sub-interval between them, so a
            // persisting cap applies from its actual crossing on.
            double ta = t;
            while (next_event < events.size() && yn[kS] >= events[next_event].s && y[kS] < events[next_event].s + 1e-9) {
                double lo = 0, hi = h;
                for (int it = 0; it < 60 && hi - lo > 1e-7; ++it) {
                    const double mid = 0.5 * (lo + hi);
                    const NlpX ym = dopri(f, t, y, mid, tol_.rel_tol, nullptr);
                    if (ym[kS] < events[next_event].s) lo = mid; else hi = mid;
                }
                const double tc = t + hi;
                const NlpX yc = dopri(f, t, y, hi, tol_.rel_tol, nullptr);
                sample_between(ta, tc);
                ta = tc;
                if (on_event(g, tc, yc)) {
                    reached = true;
                    rep.t_gate_replay = tc;
                    t = tc;
                    y = yc;
                    if (!rep.node_states.empty()) rep.node_states.back().back() = yc;  // the gate
                    return true;
                }
            }
            sample_between(ta, t + h);
            t += h;
            y = yn;
            ++tr_.steps;
            margins(g, t, y);
        }
        return true;
    };

    bool started = false;
    for (const Seg& g : segs) {
        if (reached) break;
        if (g.phase != phase_logged) {
            tr_.events.push_back({t, y[kS], "phase", g.ph->id});
            phase_logged = g.phase;
            if (!started) {
                // Crossings at the start position itself.
                for (std::size_t i : at_start) {
                    if (i == next_event) on_event(g, t, y);
                }
                started = true;
            }
            margins(g, t, y);
        }
        if (!advance(g, g.t0 + g.h)) break;
        if (!reached) node_defect(g, y);
    }
    if (!reached && rep.reason.empty() && !segs.empty()) {
        // Continue with the last control until the gate (or the overrun limit).
        const Seg g = segs.back();
        advance(g, t + tol_.gate_overrun);
    }

    tr_.t_end = t;
    tr_.mass_end = y[kM];
    tr_.fuel_used = tr_.mass_start - tr_.mass_end;
    tr_.status = reached ? RunStatus::ReachedGate : RunStatus::TimeLimit;
    if (!reached) tr_.status_detail = "replay did not reach the gate within the NLP's duration plus the overrun";
    const double fuel_left = tr_.mass_end - P_.initial.zero_fuel_mass;
    record("fuel.reserve", "fuel", "kg", fuel_left - P_.reserve.burn_gate_to_landing - P_.reserve.final_reserve, 0.1,
           spec_.gate_leg, t);
    if (P_.gate.landing) {
        record("mass.landing", "mass", "kg", ac_.mlw - (tr_.mass_end - P_.reserve.burn_gate_to_landing), 0.1,
               spec_.gate_leg, t);
    }
    if (!reached) record("gate.reached", "termination", "state", -1.0, 0.0, spec_.gate_leg, t);
    // Soft constraints: penalty and UNABLE list as the simulator reports them.
    tr_.penalty = 0;
    for (const MarginRecord& m : tr_.margins) {
        if (!m.soft || m.met()) continue;
        tr_.penalty += soft_penalty(m, P_.soft);
        const auto it = unable_.find(m.id);
        tr_.unable.push_back(it != unable_.end() ? it->second : "UNABLE " + m.leg_id + ": " + m.id);
    }
    // Objective over the replayed span, from the NLP's start (t0, not 0).
    tr_.objective = tr_.fuel_used + P_.time_cost * (tr_.t_end - tr_.t_start) + tr_.penalty;
    tr_.wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();

    rep.fuel_replay = tr_.fuel_used;
    rep.fuel_error = std::abs(rep.fuel_replay - rep.fuel_nlp);
    rep.out_of_domain = ood_;
    rep.resolution = tol_.max_step / 4.0;
    std::ostringstream note;
    note << "independent Dormand-Prince 5(4) (rel tol " << tol_.rel_tol << ") through the native stage functions; events "
         << "at every route crossing between the start and the gate; margins sampled at accepted steps and quarter steps "
         << "(resolution " << rep.resolution << " s): a sampled check, not an interval bound";
    rep.verification_note = note.str();
    const double fuel_tol = std::max(tol_.fuel_absolute, tol_.fuel_fraction * rep.fuel_nlp);
    // Soft-constraint agreement, matching native verify_replay(): over the union
    // of soft margins and NLP predicted slacks, met vs missed must agree (so an
    // unmodeled miss rejects the iterate) and shortfalls must agree within the
    // slack tolerances.
    std::string slack_disagreement;
    auto check_soft = [&](const std::string& id, const MarginRecord* r, const SoftSlack* c) {
        if (!slack_disagreement.empty()) return;
        const double sc = c ? c->slack : 0.0;
        const double sr = r ? r->slack() : 0.0;
        if (!std::isfinite(sc) || !std::isfinite(sr)) {
            slack_disagreement = id + " (non-finite)";
            return;
        }
        if (sc == 0.0 && sr == 0.0) return;
        const std::string unit = r ? r->unit : (c ? c->unit : std::string());
        if (c && r && !c->unit.empty() && c->unit != r->unit) {
            slack_disagreement = id + " (unit " + c->unit + " vs " + r->unit + ")";
            return;
        }
        const double tol_s = id.rfind("rta.", 0) == 0                     ? tol_.slack_time
                             : (r && r->kind == "altitude") || unit == "ft" ? tol_.slack_altitude
                             : unit == "Mach"                              ? tol_.slack_speed / 600.0
                                                                           : tol_.slack_speed;
        if ((sc > 0.0) != (sr > 0.0) || !(std::abs(sr - sc) <= tol_s)) {
            std::ostringstream os;
            if (sc == 0.0 && sr > 0.0) {
                os << "replay missed soft constraint " << id << " (penalty " << tr_.penalty
                   << " kg); NLP predicted zero slack";
            } else {
                os << "replay disagrees on the shortfall of " << id << " (nlp " << sc << " vs replay " << sr << " "
                   << unit << ")";
            }
            slack_disagreement = os.str();
        }
    };
    for (const MarginRecord& m : tr_.margins) {
        if (!m.soft) continue;
        const auto it = sol_.soft_slacks.find(m.id);
        check_soft(m.id, &m, it != sol_.soft_slacks.end() ? &it->second : nullptr);
    }
    for (const auto& [id, s] : sol_.soft_slacks) {
        if (s.slack <= 0.0) continue;
        const MarginRecord* r = tr_.margin(id);
        if (!r || !r->soft) check_soft(id, r, &s);
    }
    // Every comparison is written so that a NaN fails it.
    if (!rep.reason.empty()) {
        // integration failure, already set
    } else if (tol_.smooth_model) {
        rep.reason = "diagnostic replay on the smooth model (not an acceptance)";
    } else if (!reached) {
        rep.reason = "replay did not reach the gate";
    } else if (ood_) {
        rep.reason = "replay evaluated an aircraft table outside its declared domain";
    } else if (!tr_.feasible()) {
        const auto v = tr_.violations();
        rep.reason = "replay found " + std::to_string(v.size()) + " violated constraint(s), first " +
                     (v.empty() ? std::string() : v.front()->id);
    } else if (!slack_disagreement.empty()) {
        rep.reason = slack_disagreement;
    } else if (!(rep.max_crossing_time_error <= tol_.crossing_time)) {
        rep.reason = "crossing-time disagreement exceeds tolerance (" + rep.worst_crossing + ")";
    } else if (!(rep.fuel_error <= fuel_tol) || !std::isfinite(rep.fuel_replay)) {
        rep.reason = "fuel disagreement exceeds tolerance";
    } else {
        rep.accepted = true;
        rep.reason = "accepted";
    }
    rep.trajectory = std::move(tr_);
    return rep;
}

}  // namespace

NlpReplayReport replay_nlp(const Problem& problem, const ProfileParams& profile, const ArrivalSpec& spec,
                           const WarmStart& solution, const NlpReplayTolerances& tolerances) {
    NlpReplayReport rep;
    std::string why;
    if (!compatible(solution, spec, &why)) {
        rep.reason = "solution does not match the phase structure: " + why;
        rep.trajectory.status = RunStatus::InvalidInitialState;
        rep.trajectory.status_detail = rep.reason;
        return rep;
    }
    Replayer r(problem, profile, spec, solution, tolerances);
    return r.run();
}

FallbackComparison compare_with_fallback(const Problem& problem, const ArrivalSpec& spec, const Trajectory& replayed,
                                         const Trajectory& fallback, const NlpReplayTolerances& tol) {
    FallbackComparison c;
    c.tie_tolerance = std::max(tol.fuel_absolute, tol.fuel_fraction * replayed.fuel_used) +
                      problem.time_cost * tol.crossing_time;
    c.fallback_objective = fallback.objective;
    std::ostringstream os;
    const double t0 = spec.t0;
    if (std::abs(fallback.t_start - t0) <= 1e-6) {
        // The same span: same start mass required.
        if (std::abs(fallback.mass_start - spec.x0[kM]) > 2.0) {
            os << "the fallback starts at the NLP's time with another mass (" << fallback.mass_start << " vs "
               << spec.x0[kM] << " kg): not comparable, the fallback is kept";
            c.reason = os.str();
            return c;
        }
        c.comparable = true;
        c.trajectory = replayed;
    } else if (fallback.t_start < t0 && fallback.t_end > t0 && !fallback.samples.empty()) {
        // The fallback was flown from earlier: the NLP trajectory continues it
        // from t0 only if the fallback passes through the NLP's initial state.
        const TrajectorySample s = sample_at(fallback, t0);
        // Tolerances for samples interpolated linearly (a 30 s output spacing
        // across a level-off): another schedule differs by far more.
        const bool same = std::abs(s.station - spec.x0[kS]) <= 200.0 && std::abs(s.h_ell - spec.x0[kHe]) <= 50.0 &&
                          std::abs(s.tas - spec.x0[kV]) <= 3.0 && std::abs(s.mass - spec.x0[kM]) <= 2.0;
        if (!same) {
            os << "the fallback does not pass through the NLP's initial state at t = " << t0
               << " s: not comparable, the fallback is kept";
            c.reason = os.str();
            return c;
        }
        c.comparable = true;
        c.spliced = true;
        c.trajectory = splice_trajectory(fallback, replayed, t0, problem.time_cost, problem.soft);
    } else {
        os << "the fallback (t " << fallback.t_start << " .. " << fallback.t_end << " s) does not cover the NLP start t = "
           << t0 << " s: not comparable, the fallback is kept";
        c.reason = os.str();
        return c;
    }
    c.candidate_objective = c.trajectory.objective;
    const int cand_class = c.trajectory.all_met() ? 0 : 1;
    const int fb_class = fallback.all_met() ? 0 : 1;
    c.improved = cand_class < fb_class ||
                 (cand_class == fb_class && c.candidate_objective < fallback.objective - c.tie_tolerance);
    if (!c.improved) {
        if (cand_class > fb_class) {
            os << "the replayed trajectory carries soft-constraint slack (penalty " << c.trajectory.penalty
               << " kg) and cannot displace a zero-slack fallback";
        } else {
            os << "the replayed objective " << c.candidate_objective << " kg"
               << (c.spliced ? " (spliced behind the fallback's prefix)" : "")
               << " does not beat the verified fallback's " << fallback.objective << " kg by the tie tolerance "
               << c.tie_tolerance << " kg";
        }
        c.reason = os.str();
    }
    return c;
}

std::vector<std::vector<double>> interval_errors(const Problem& problem, const Surrogates& sg, const ArrivalSpec& spec,
                                                 const WarmStart& sol, const NlpX& tolerance) {
    const ModelConstants K = make_model_constants(problem.aircraft, problem.model);
    std::vector<std::vector<double>> out(spec.phases.size());
    for (std::size_t k = 0; k < spec.phases.size() && k < sol.phases.size(); ++k) {
        const PhaseSpec& ph = spec.phases[k];
        const PhaseRecord& r = sol.phases[k];
        for (std::size_t i = 0; i + 1 < r.tau.size(); ++i) {
            const double t0 = r.t0 + r.tau[i] * r.duration;
            const double h = (r.tau[i + 1] - r.tau[i]) * r.duration;
            const double f0 = ph.config.transit ? r.tau[i] : 0.0;
            const double f1 = ph.config.transit ? r.tau[i + 1] : 0.0;
            auto f = [&](double t, const NlpX& x) {
                const double frac = h > 0 ? f0 + (f1 - f0) * (t - t0) / h : f0;
                const StageEval<double> e = smooth_stage(sg, K, x, r.u[i], t, frac, ph.config);
                return NlpX{e.sdot, e.hdot, e.vdot, e.mdot};
            };
            // Accurate reference: 32 RK4 steps.
            NlpX x = r.x[i];
            const int m = 32;
            const double dh = h / m;
            for (int j = 0; j < m; ++j) {
                const double t = t0 + j * dh;
                const NlpX k1 = f(t, x);
                NlpX tmp;
                for (std::size_t q = 0; q < kNx; ++q) tmp[q] = x[q] + 0.5 * dh * k1[q];
                const NlpX k2 = f(t + 0.5 * dh, tmp);
                for (std::size_t q = 0; q < kNx; ++q) tmp[q] = x[q] + 0.5 * dh * k2[q];
                const NlpX k3 = f(t + 0.5 * dh, tmp);
                for (std::size_t q = 0; q < kNx; ++q) tmp[q] = x[q] + dh * k3[q];
                const NlpX k4 = f(t + dh, tmp);
                for (std::size_t q = 0; q < kNx; ++q) x[q] += dh / 6.0 * (k1[q] + 2 * k2[q] + 2 * k3[q] + k4[q]);
            }
            double e = 0;
            for (std::size_t q = 0; q < kNx; ++q) {
                const double v = std::abs(x[q] - r.x[i + 1][q]) / tolerance[q];
                e = std::isfinite(v) ? std::max(e, v) : kInf;
            }
            out[k].push_back(e);
        }
    }
    return out;
}

int refine_mesh(ArrivalSpec& spec, const std::vector<std::vector<double>>& errors, int max_intervals,
                const WarmStart* solution) {
    int split = 0;
    for (std::size_t k = 0; k < spec.phases.size() && k < errors.size(); ++k) {
        PhaseSpec& ph = spec.phases[k];
        if (ph.kind == PhaseKind::Transit) continue;
        const double duration = solution && k < solution->phases.size() ? solution->phases[k].duration : kNaN;
        std::vector<double> tau{ph.tau.front()};
        int added = 0;
        for (std::size_t i = 0; i + 1 < ph.tau.size(); ++i) {
            const double len = (ph.tau[i + 1] - ph.tau[i]) * duration;
            const bool too_long = std::isfinite(len) && len > ph.max_interval;
            if (((i < errors[k].size() && !(errors[k][i] <= 1.0)) || too_long) && ph.intervals() + added < max_intervals) {
                tau.push_back(0.5 * (ph.tau[i] + ph.tau[i + 1]));
                ++added;
            }
            tau.push_back(ph.tau[i + 1]);
        }
        split += added;
        ph.tau = std::move(tau);
    }
    return split;
}

}  // namespace strangetide::nlp
