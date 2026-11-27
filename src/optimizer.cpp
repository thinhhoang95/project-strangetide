#include "strangetide/optimizer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

#include "strangetide/atmosphere.hpp"

namespace strangetide {

std::string_view to_string(OptimizationOutcome outcome) {
    switch (outcome) {
        case OptimizationOutcome::VerifiedFeasible: return "verified_feasible";
        case OptimizationOutcome::InvalidInput: return "invalid_input";
        case OptimizationOutcome::DemonstrablyUnreachable: return "demonstrably_unreachable";
        case OptimizationOutcome::SearchExhausted: return "search_exhausted";
    }
    return "?";
}

double earliest_arrival_bound(double distance, double gs_max) { return distance / gs_max; }

double ground_speed_bound(const Problem& P) {
    const AircraftModel& ac = P.aircraft;
    double tas_max = 0, wind_max = 0;
    WeatherSample s;
    const double lat = P.initial.position.lat_deg * units::deg;
    const double lon = P.initial.position.lon_deg * units::deg;
    const double top = atmosphere::geometric_from_geopotential(ac.max_operating_pressure_altitude) + 3000.0;
    for (double z = -500.0; z <= top; z += 250.0) {
        P.weather->sample(P.epoch_unix, lat, lon, z, s);
        const double cas_vmo = ac.vmo.basis == airdata::SpeedBasis::IAS ? ac.cas_from_ias(ac.vmo.value, 0.0)
                                                                        : ac.vmo.value;
        const double tas_vmo = airdata::tas_from_cas(cas_vmo, s.ambient.p, s.ambient.T);
        const double tas_mmo = ac.mmo.value * s.ambient.a;
        tas_max = std::max(tas_max, std::min(tas_vmo, tas_mmo));
        wind_max = std::max(wind_max, std::hypot(s.wind[0], s.wind[1]));
    }
    return tas_max + wind_max;
}

std::optional<UnreachableProof> prove_rta_unreachable(const Problem& P, double gs_max) {
    const double s0 = P.route.project(P.initial.position, 0).station;
    const auto& legs = P.route.plan().legs;
    for (const RouteCrossing& c : P.route.crossings()) {
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (!leg.rta || !leg.rta->has_latest()) continue;
        const double dist = c.station - s0;
        if (dist <= 0) continue;
        const double t_min = earliest_arrival_bound(dist, gs_max);
        if (t_min > leg.rta->latest) {
            std::ostringstream os;
            os.setf(std::ios::fixed);
            os.precision(2);
            os << "RTA at " << c.fix_ident << " is unreachable: " << dist / units::nm << " NM at the ground-speed bound "
               << gs_max / units::kt << " kt needs at least " << t_min << " s, but the window closes at "
               << leg.rta->latest << " s";
            return UnreachableProof{"rta." + leg.id, os.str()};
        }
    }
    return std::nullopt;
}

double estimate_tod_station(const Problem& P, const ProfileParams& params) {
    const auto& legs = P.route.plan().legs;
    const int gate_leg = P.gate.leg_index >= 0 ? P.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* gc = P.route.crossing_for_leg(gate_leg);
    const double s_gate = gc ? gc->station : P.route.length();
    double gate_alt = 3000 * units::ft;
    if (P.gate.altitude && P.gate.altitude->has_lower()) gate_alt = P.gate.altitude->lower;

    // Backward distance needed to get from cruise down to `h` at station `s`:
    // idle descent at about 3 NM per 1000 ft, scaled by the along-track wind at
    // mid-descent altitude on the local course.
    auto needed_tod = [&](double s, double h, double extra) {
        const double dh_ft = std::max(0.0, (params.cruise_pressure_altitude - h) / units::ft);
        double dist = (dh_ft / 1000.0 * 3.0) * units::nm + extra;
        const PathPoint pp = P.route.point_at(std::max(0.0, s - 1.0));
        WeatherSample smp;
        const double z_mid = atmosphere::geometric_from_geopotential(0.5 * (params.cruise_pressure_altitude + h));
        P.weather->sample(P.epoch_unix, pp.position.lat_deg * units::deg, pp.position.lon_deg * units::deg, z_mid,
                          smp);
        const double az = pp.azimuth_deg * units::deg;
        const double w_along = smp.wind[0] * std::sin(az) + smp.wind[1] * std::cos(az);
        const double v_avg = 140.0;  // m/s, representative descent TAS
        dist *= std::max(0.5, (v_avg + w_along) / v_avg);
        return s - dist;
    };
    // The gate plus a deceleration allowance ...
    double tod = needed_tod(s_gate, gate_alt, 12.0 * units::nm);
    // ... and every "at or below" restriction before it (the most restrictive wins).
    for (const RouteCrossing& c : P.route.crossings()) {
        if (c.station >= s_gate) break;
        const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
        if (leg.altitude && leg.altitude->has_upper() && leg.altitude->upper < params.cruise_pressure_altitude) {
            tod = std::min(tod, needed_tod(c.station, leg.altitude->upper, 4.0 * units::nm));
        }
    }
    return tod;
}

namespace {

using Clock = std::chrono::steady_clock;

struct Eval {
    ProfileParams params;
    Trajectory traj;
};

bool satisfied_except(const Trajectory& t, bool skip_altitude, bool skip_time) {
    if (!t.reached_gate()) return false;
    for (const MarginRecord& m : t.margins) {
        if (skip_altitude && m.kind == "altitude") continue;
        if (skip_time && m.kind == "time") continue;
        if (!m.satisfied()) return false;
    }
    return true;
}

bool inner_ok(const Trajectory& t) { return satisfied_except(t, true, true); }
bool descent_ok(const Trajectory& t) { return satisfied_except(t, false, true); }
bool rta_ok(const Trajectory& t) {
    for (const MarginRecord& m : t.margins) {
        if (m.kind == "time" && !m.satisfied()) return false;
    }
    return true;
}

double rta_margin(const Trajectory& t) {
    double worst = kInf;
    for (const MarginRecord& m : t.margins) {
        if (m.kind == "time" && m.evaluated) worst = std::min(worst, m.margin);
    }
    return worst;
}

double closeness(const Trajectory& t) {
    const MarginRecord* w = t.worst_margin();
    if (!t.reached_gate()) return -1e9;
    return w ? w->margin + w->tolerance : 0.0;
}

class Search {
public:
    Search(const Problem& P, const OptimizerSettings& S, OptimizationResult& R, Clock::time_point start)
        : P_(P), S_(S), R_(R), start_(start) {
        const auto& legs = P_.route.plan().legs;
        const int gate_leg = P_.gate.leg_index >= 0 ? P_.gate.leg_index : static_cast<int>(legs.size()) - 1;
        const RouteCrossing* gc = P_.route.crossing_for_leg(gate_leg);
        s_gate_ = gc ? gc->station : P_.route.length();
        s_start_ = P_.route.project(P_.initial.position, 0).station;
    }

    bool out_of_time() const {
        return std::chrono::duration<double>(Clock::now() - start_).count() > S_.time_budget;
    }

    Trajectory run(const ProfileParams& p) {
        ++R_.rollouts;
        return simulate(P_, p, S_.rollout);
    }

    // Latest deceleration onset meeting the gate speed/configuration and envelope.
    std::optional<Eval> solve_decel(ProfileParams p, double lo, double hi) {
        p.decel_station = hi;
        Trajectory t_hi = run(p);
        if (inner_ok(t_hi)) return Eval{p, std::move(t_hi)};
        p.decel_station = lo;
        Trajectory t_lo = run(p);
        if (!inner_ok(t_lo)) {
            note_closest(p, t_lo);
            return std::nullopt;
        }
        Eval best{p, std::move(t_lo)};
        while (hi - lo > S_.station_tolerance && !out_of_time()) {
            const double mid = 0.5 * (lo + hi);
            p.decel_station = mid;
            Trajectory t = run(p);
            if (inner_ok(t)) {
                lo = mid;
                best = Eval{p, std::move(t)};
            } else {
                hi = mid;
            }
        }
        return best;
    }

    // Latest top of descent (with its latest feasible deceleration) meeting every
    // constraint except RTA windows.
    std::optional<Eval> solve_descent(ProfileParams p) {
        const double decel_lo = std::max(s_start_, s_gate_ - S_.bounds.decel_max_distance);
        const double decel_hi = s_gate_ - S_.bounds.decel_min_distance;
        const double est = estimate_tod_station(P_, p);
        double tod_lo = std::max(s_start_ + 1000.0, est - S_.bounds.tod_window);
        double tod_hi = std::min(est + 0.5 * S_.bounds.tod_window, decel_hi - 2 * units::nm);
        if (tod_hi <= tod_lo) tod_hi = tod_lo + S_.station_tolerance;

        // Deceleration onset at the estimated top of descent.
        p.tod_station = std::clamp(est, tod_lo, tod_hi);
        auto d = solve_decel(p, decel_lo, std::max(decel_lo, decel_hi));
        if (!d) {
            p.tod_station = tod_lo;
            d = solve_decel(p, decel_lo, decel_hi);
            if (!d) return std::nullopt;
        }
        p.decel_station = d->params.decel_station;

        // Top-of-descent bisection with that deceleration onset.
        p.tod_station = std::min(tod_hi, p.decel_station - 2 * units::nm);
        Trajectory t_hi = run(p);
        std::optional<Eval> best;
        if (descent_ok(t_hi)) {
            best = Eval{p, std::move(t_hi)};
        } else {
            double hi = p.tod_station;
            double lo = tod_lo;
            p.tod_station = lo;
            Trajectory t_lo = run(p);
            if (!descent_ok(t_lo)) {
                note_closest(p, t_lo);
                return std::nullopt;
            }
            best = Eval{p, std::move(t_lo)};
            while (hi - lo > S_.station_tolerance && !out_of_time()) {
                const double mid = 0.5 * (lo + hi);
                p.tod_station = mid;
                Trajectory t = run(p);
                if (descent_ok(t)) {
                    lo = mid;
                    best = Eval{p, std::move(t)};
                } else {
                    hi = mid;
                }
            }
        }

        // The latest feasible top of descent is the fuel optimum only for a clean
        // idle descent. With drag management a later TOD can stay feasible by
        // dumping energy, so search the objective (golden section) below it.
        {
            const double t_star = best->params.tod_station;
            double a = std::max(tod_lo, t_star - S_.bounds.tod_refine_window);
            double b = t_star;
            const double phi = 0.5 * (std::sqrt(5.0) - 1.0);
            auto eval_at = [&](double tod) {
                ProfileParams q = best->params;
                q.tod_station = tod;
                Trajectory t = run(q);
                const double J = descent_ok(t) ? t.objective : kInf;
                if (J < best->traj.objective) best = Eval{q, std::move(t)};
                return J;
            };
            double x1 = b - phi * (b - a), x2 = a + phi * (b - a);
            double f1 = eval_at(x1), f2 = eval_at(x2);
            while (b - a > 2.0 * S_.station_tolerance && !out_of_time()) {
                if (f1 <= f2) {
                    b = x2;
                    x2 = x1;
                    f2 = f1;
                    x1 = b - phi * (b - a);
                    f1 = eval_at(x1);
                } else {
                    a = x1;
                    x1 = x2;
                    f1 = f2;
                    x2 = a + phi * (b - a);
                    f2 = eval_at(x2);
                }
            }
        }

        // Refine the deceleration onset at the chosen top of descent.
        ProfileParams q = best->params;
        const double around = 6 * units::nm;
        const double r_lo = std::max(decel_lo, q.decel_station - around);
        const double r_hi = std::min(decel_hi, q.decel_station + around);
        if (auto refined = solve_decel(q, r_lo, r_hi); refined && descent_ok(refined->traj)) {
            if (refined->traj.objective < best->traj.objective) best = std::move(refined);
        }
        return best;
    }

    void note_closest(const ProfileParams& p, const Trajectory& t) {
        const double c = closeness(t);
        if (!closest_ || c > closest_score_) {
            closest_ = Eval{p, t};
            closest_score_ = c;
        }
    }

    std::optional<Eval>& closest() { return closest_; }
    double s_start() const { return s_start_; }

private:
    const Problem& P_;
    const OptimizerSettings& S_;
    OptimizationResult& R_;
    Clock::time_point start_;
    double s_gate_ = 0, s_start_ = 0;
    std::optional<Eval> closest_;
    double closest_score_ = -kInf;
};

void add_candidate(OptimizationResult& R, const Eval& e, const std::string& note) {
    CandidateSummary c;
    c.params = e.params;
    c.feasible = e.traj.feasible();
    c.objective = e.traj.objective;
    c.rta_time = rta_margin(e.traj);
    c.note = note;
    R.candidates.push_back(std::move(c));
}

}  // namespace

OptimizationResult optimize(const Problem& P, const ProfileParams& baseline, const OptimizerSettings& S) {
    const auto start = Clock::now();
    OptimizationResult R;
    auto finish = [&]() -> OptimizationResult {
        R.wall_time = std::chrono::duration<double>(Clock::now() - start).count();
        return std::move(R);
    };

    if (!make_initial_state(P, R.diagnostics)) {
        R.outcome = OptimizationOutcome::InvalidInput;
        R.reason = R.diagnostics.first_error() ? R.diagnostics.first_error()->message : "invalid initial state";
        return finish();
    }
    if (P.config_sequences.empty()) {
        R.diagnostics.error("problem.sequences", "no admissible configuration sequence", "problem");
        R.outcome = OptimizationOutcome::InvalidInput;
        R.reason = "no admissible configuration sequence";
        return finish();
    }

    // Baseline (always computed: it is the fallback and the reference objective).
    R.baseline = simulate(P, baseline, S.rollout);
    ++R.rollouts;
    std::optional<ReplayReport> baseline_replay;
    if (R.baseline.feasible()) {
        baseline_replay = replay(P, baseline, R.baseline, S.replay);
        R.baseline_verified = baseline_replay->accepted;
    }

    const double gs_max = S.ground_speed_bound > 0 ? S.ground_speed_bound : ground_speed_bound(P);
    if (const auto proof = prove_rta_unreachable(P, gs_max)) {
        R.outcome = OptimizationOutcome::DemonstrablyUnreachable;
        R.reason = proof->message;
        R.diagnostics.error("rta.unreachable", proof->message, proof->constraint_id);
        R.best = baseline;
        R.trajectory = R.baseline;
        return finish();
    }

    Search search(P, S, R, start);
    std::vector<Eval> evals;
    auto record = [&](std::optional<Eval> e, const std::string& note) {
        if (!e) {
            CandidateSummary c;
            c.note = note + ": no feasible descent found";
            R.candidates.push_back(std::move(c));
            return;
        }
        add_candidate(R, *e, note);
        evals.push_back(std::move(*e));
    };

    // Phase A: Mach grid with the baseline sequence.
    const int seq0 = std::clamp(baseline.config_sequence, 0, static_cast<int>(P.config_sequences.size()) - 1);
    const DecisionBounds& B = S.bounds;
    std::vector<double> machs;
    const int n = std::max(1, B.mach_grid);
    for (int i = 0; i < n; ++i) {
        machs.push_back(n == 1 ? 0.5 * (B.mach_min + B.mach_max)
                               : B.mach_min + (B.mach_max - B.mach_min) * i / static_cast<double>(n - 1));
    }
    auto params_for = [&](double mach, int seq) {
        ProfileParams p = baseline;
        p.cruise_mach = mach;
        p.climb_mach = std::min(p.climb_mach, mach);
        p.descent_mach = mach;
        p.config_sequence = seq;
        return p;
    };
    for (double m : machs) {
        if (search.out_of_time()) break;
        std::ostringstream note;
        note << "M" << m << " seq " << seq0;
        record(search.solve_descent(params_for(m, seq0)), note.str());
    }

    // RTA root search on Mach between adjacent grid points that bracket the window.
    auto best_feasible = [&]() -> const Eval* {
        const Eval* b = nullptr;
        for (const Eval& e : evals) {
            if (e.traj.feasible() && (!b || e.traj.objective < b->traj.objective)) b = &e;
        }
        return b;
    };
    if (!best_feasible() && !search.out_of_time()) {
        // Sort descent-feasible candidates by Mach and look for a sign change of the RTA margin.
        std::vector<const Eval*> ok;
        for (const Eval& e : evals) {
            if (descent_ok(e.traj)) ok.push_back(&e);
        }
        std::sort(ok.begin(), ok.end(),
                  [](const Eval* a, const Eval* b) { return a->params.cruise_mach < b->params.cruise_mach; });
        for (std::size_t i = 0; i + 1 < ok.size() && !search.out_of_time(); ++i) {
            const bool a_ok = rta_ok(ok[i]->traj), b_ok = rta_ok(ok[i + 1]->traj);
            if (a_ok == b_ok) continue;
            // Bisection on Mach with the descent stations of the nearer feasible end held fixed.
            ProfileParams lo = ok[i]->params, hi = ok[i + 1]->params;
            ProfileParams fixed = a_ok ? lo : hi;
            for (int it = 0; it < 8; ++it) {
                ProfileParams mid = fixed;
                mid.cruise_mach = mid.descent_mach = 0.5 * (lo.cruise_mach + hi.cruise_mach);
                const Trajectory t = search.run(mid);
                if (rta_ok(t) == a_ok) lo = mid; else hi = mid;
            }
            const double m_rta = a_ok ? lo.cruise_mach : hi.cruise_mach;
            std::ostringstream note;
            note << "RTA root M" << m_rta;
            record(search.solve_descent(params_for(m_rta, seq0)), note.str());
            break;
        }
    }

    // Golden-section refinement around the best Mach (unconstrained interior optimum).
    if (const Eval* b = best_feasible(); b && n > 1 && !search.out_of_time()) {
        const double step = (B.mach_max - B.mach_min) / (n - 1);
        const double m0 = b->params.cruise_mach;
        for (double m : {m0 - 0.5 * step, m0 + 0.5 * step}) {
            if (m < B.mach_min - 1e-9 || m > B.mach_max + 1e-9 || search.out_of_time()) continue;
            std::ostringstream note;
            note << "refine M" << m;
            record(search.solve_descent(params_for(m, seq0)), note.str());
        }
    }

    // Phase B: other configuration sequences at the best Mach.
    {
        const Eval* b = best_feasible();
        const double m_best = b ? b->params.cruise_mach : baseline.cruise_mach;
        std::vector<int> seqs = B.sequences;
        if (seqs.empty()) {
            for (int i = 0; i < static_cast<int>(P.config_sequences.size()); ++i) seqs.push_back(i);
        }
        for (int q : seqs) {
            if (q == seq0 || q < 0 || q >= static_cast<int>(P.config_sequences.size()) || search.out_of_time()) continue;
            std::ostringstream note;
            note << "M" << m_best << " seq " << q;
            record(search.solve_descent(params_for(m_best, q)), note.str());
        }
    }

    // Acceptance by replay, best objective first; the baseline competes too.
    std::vector<const Eval*> ranked;
    for (const Eval& e : evals) {
        if (e.traj.feasible()) ranked.push_back(&e);
    }
    std::sort(ranked.begin(), ranked.end(),
              [](const Eval* a, const Eval* b) { return a->traj.objective < b->traj.objective; });
    for (const Eval* e : ranked) {
        if (R.baseline_verified && R.baseline.objective <= e->traj.objective) break;
        ReplayReport rep = replay(P, e->params, e->traj, S.replay);
        if (rep.accepted) {
            R.outcome = OptimizationOutcome::VerifiedFeasible;
            R.best = e->params;
            SimSettings detailed = S.rollout;
            detailed.record_samples = true;
            R.trajectory = simulate(P, e->params, detailed);
            R.replay = std::move(rep);
            std::ostringstream os;
            os << "verified candidate: fuel " << e->traj.fuel_used << " kg, objective " << e->traj.objective;
            if (R.baseline_verified) os << " (baseline " << R.baseline.objective << ")";
            R.reason = os.str();
            return finish();
        }
        CandidateSummary c;
        c.params = e->params;
        c.objective = e->traj.objective;
        c.note = "rejected by replay: " + rep.reason;
        R.candidates.push_back(std::move(c));
    }
    if (R.baseline_verified) {
        R.outcome = OptimizationOutcome::VerifiedFeasible;
        R.best = baseline;
        SimSettings detailed = S.rollout;
        detailed.record_samples = true;
        R.trajectory = simulate(P, baseline, detailed);
        R.replay = std::move(baseline_replay);
        R.reason = "no verified improvement; returning the verified baseline";
        return finish();
    }

    // Nothing verified: report the closest diagnostic result as unaccepted.
    R.outcome = OptimizationOutcome::SearchExhausted;
    R.reason = search.out_of_time() ? "time budget exhausted without a verified solution"
                                    : "search exhausted without a verified solution";
    const Eval* closest = nullptr;
    double best_score = -kInf;
    for (const Eval& e : evals) {
        const double c = closeness(e.traj);
        if (!closest || c > best_score) {
            closest = &e;
            best_score = c;
        }
    }
    if (search.closest() && (!closest || closeness(search.closest()->traj) > best_score)) {
        R.best = search.closest()->params;
        R.trajectory = search.closest()->traj;
    } else if (closest) {
        R.best = closest->params;
        R.trajectory = closest->traj;
    } else {
        R.best = baseline;
        R.trajectory = R.baseline;
    }
    return finish();
}

}  // namespace strangetide
