#include "strangetide/report.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <sstream>

namespace strangetide {

namespace {

std::string fixed(double v, int prec) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(prec);
    os << v;
    return os.str();
}

int precision_for(const std::string& unit) {
    if (unit == "Mach") return 4;
    if (unit == "g" || unit == "NM" || unit == "detent" || unit == "fraction") return 3;
    if (unit == "s" || unit == "kt" || unit == "deg") return 2;
    return 1;
}

}  // namespace

std::string describe_profile(const ProfileParams& p, const Problem& problem) {
    const auto& legs = problem.route.plan().legs;
    const int g = problem.gate.leg_index >= 0 ? problem.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* gc = problem.route.crossing_for_leg(g);
    const double s_gate = gc ? gc->station : problem.route.length();
    std::ostringstream os;
    auto before_gate = [&](double station) {
        return station >= 1e100 ? std::string("none") : fixed((s_gate - station) / units::nm, 1) + " NM before gate";
    };
    os << "FL" << std::lround(p.cruise_pressure_altitude / units::ft / 100.0) << " M" << fixed(p.cruise_mach, 3)
       << ", descent " << fixed(p.descent_cas / units::kt, 0) << " kt, TOD " << before_gate(p.tod_station) << ", decel "
       << before_gate(p.decel_station) << ", config ";
    if (p.config_sequence >= 0 && p.config_sequence < static_cast<int>(problem.config_sequences.size())) {
        os << describe(problem.config_sequences[static_cast<std::size_t>(p.config_sequence)], problem.aircraft);
    } else {
        os << "#" << p.config_sequence;
    }
    return os.str();
}

std::string trajectory_summary(const Trajectory& t) {
    std::ostringstream os;
    os << "status " << to_string(t.status);
    if (!t.status_detail.empty() && t.status != RunStatus::ReachedGate) os << " (" << t.status_detail << ")";
    os << ", "
       << (t.all_met()      ? std::string("all constraints satisfied")
           : t.feasible() ? "hard constraints satisfied, " + std::to_string(t.unable.size()) + " soft miss(es)"
                          : std::to_string(t.violations().size()) + " violation(s)")
       << "\n  ETA " << format_utc(t.epoch_unix + t.t_end) << " (+" << fixed(t.t_end, 1) << " s), fuel "
       << fixed(t.fuel_used, 1) << " kg, objective " << fixed(t.objective, 1) << "\n  " << t.integrator << ": "
       << t.steps << " steps, " << t.rhs_evaluations << " RHS evaluations, " << t.event_localizations
       << " event localizations, " << fixed(t.wall_time * 1000.0, 1) << " ms wall\n  model " << t.model_version
       << ", weather " << t.weather_version << "\n";
    return os.str();
}

std::string margin_report(const Trajectory& t, bool only_violations) {
    std::vector<const MarginRecord*> rows;
    for (const auto& m : t.margins) {
        if (!m.evaluated) continue;
        if (only_violations && m.met()) continue;
        rows.push_back(&m);
    }
    std::stable_sort(rows.begin(), rows.end(), [](const MarginRecord* a, const MarginRecord* b) {
        return a->met() < b->met();
    });
    std::ostringstream os;
    os << std::left << std::setw(34) << "constraint" << std::right << std::setw(12) << "margin" << "  "
       << std::left << std::setw(8) << "unit" << std::right << std::setw(10) << "t [s]" << "  " << std::left << "leg\n";
    for (const MarginRecord* m : rows) {
        os << std::left << std::setw(34) << m->id << std::right << std::setw(12)
           << fixed(m->margin, precision_for(m->unit)) << "  " << std::left << std::setw(8) << m->unit << std::right
           << std::setw(10) << fixed(m->t, 1) << "  " << std::left << m->leg_id
           << (m->met() ? "" : m->soft ? "   <-- UNABLE (soft)" : "   <-- VIOLATED") << "\n";
    }
    return os.str();
}

std::string crossing_report(const Trajectory& t) {
    std::ostringstream os;
    os << std::left << std::setw(12) << "fix" << std::right << std::setw(10) << "t [s]" << std::setw(26) << "UTC"
       << std::setw(10) << "FL/alt" << std::setw(9) << "IAS kt" << std::setw(8) << "Mach" << std::setw(9) << "GS kt"
       << std::setw(10) << "mass kg" << std::setw(6) << "flap" << "\n";
    for (const auto& c : t.crossings) {
        const bool fl = c.pressure_altitude > 10000 * units::ft;
        const std::string alt = fl ? "FL" + std::to_string(std::lround(c.pressure_altitude / units::ft / 100.0))
                                   : std::to_string(std::lround(c.qnh_altitude / units::ft));
        os << std::left << std::setw(12) << c.fix << std::right << std::setw(10) << fixed(c.t, 1) << std::setw(26)
           << format_utc(t.epoch_unix + c.t) << std::setw(10) << alt << std::setw(9) << fixed(c.ias / units::kt, 1)
           << std::setw(8) << fixed(c.mach, 3) << std::setw(9) << fixed(c.ground_speed / units::kt, 1) << std::setw(10)
           << fixed(c.mass, 0) << std::setw(6) << fixed(c.flap, 2);
        // Conditional terminations: where the altitude was reached relative to
        // the compiled turn, and the drift a heading leg was flown with.
        if (std::isfinite(c.termination_offset)) os << "  term " << fixed(c.termination_offset / units::nm, 2) << " NM";
        if (std::isfinite(c.mean_drift_deg)) os << "  drift " << fixed(c.mean_drift_deg, 1) << " deg";
        os << "\n";
    }
    return os.str();
}

std::string optimization_report(const OptimizationResult& r, const Problem& problem) {
    std::ostringstream os;
    os << "outcome: " << to_string(r.outcome) << " - " << r.reason << "\n";
    os << "rollouts " << r.rollouts << ", replays " << r.replays << ", wall " << fixed(r.wall_time, 2)
       << " s; prefix cache: " << r.cache.prefix_hits << " resumed, " << r.cache.exact_hits << " repeated, "
       << r.cache.misses << " from the start, "
       << fixed(r.cache.skipped_time / std::max(1.0, r.cache.skipped_time + r.cache.flown_time) * 100.0, 0)
       << " % of simulated time skipped\n";
    os << "baseline: " << (r.baseline.feasible() ? "feasible" : "infeasible")
       << (r.baseline_verified ? " (replay-verified)" : "") << ", objective " << fixed(r.baseline.objective, 1) << "\n";
    const bool verified = r.outcome == OptimizationOutcome::VerifiedFeasible ||
                          r.outcome == OptimizationOutcome::VerifiedWithSlack;
    if (verified || r.outcome == OptimizationOutcome::SearchExhausted) {
        os << (verified ? "accepted: " : "closest (unaccepted): ") << describe_profile(r.best, problem) << "\n";
    }
    for (const std::string& u : r.unable) os << "  " << u << "\n";
    if (r.trajectory.penalty > 0) os << "soft-constraint penalty " << fixed(r.trajectory.penalty, 1) << " kg\n";
    if (r.replay) {
        os << "replay: " << (r.replay->accepted ? "accepted" : "rejected") << " (" << r.replay->reason
           << "), max crossing-time error " << fixed(r.replay->max_crossing_time_error, 3) << " s, fuel error "
           << fixed(r.replay->fuel_error, 2) << " kg, replay wall " << fixed(r.replay->replay.wall_time * 1000.0, 1)
           << " ms\n";
    }
    os << "candidates:\n";
    for (const auto& c : r.candidates) {
        os << "  " << std::left << std::setw(26) << c.note << " " << (c.feasible ? "feasible  " : "infeasible");
        if (c.objective > 0) os << " J=" << fixed(c.objective, 1);
        if (c.rta_time < 1e100 && c.objective > 0) os << " rta margin " << fixed(c.rta_time, 1) << " s";
        os << "\n";
    }
    if (!r.diagnostics.empty()) os << r.diagnostics.to_string();
    return os.str();
}

bool write_samples_csv(const Trajectory& t, const std::string& path) {
    std::ofstream out(path);
    if (!out) return false;
    out << "t_s,utc,lat_deg,lon_deg,h_ell_m,h_msl_m,pressure_alt_ft,qnh_alt_ft,tas_kt,cas_kt,ias_kt,mach,gs_kt,"
           "track_deg,heading_deg,gamma_deg,bank_deg,mass_kg,fuel_used_kg,thrust_N,fuel_flow_kgps,flap,speedbrake,"
           "gear,load_factor,station_nm,cross_track_m,mode\n";
    out.setf(std::ios::fixed);
    for (const auto& s : t.samples) {
        out << std::setprecision(3) << s.t << ',' << format_utc(t.epoch_unix + s.t) << ',' << std::setprecision(7)
            << s.lat_deg << ',' << s.lon_deg << ',' << std::setprecision(2) << s.h_ell << ',' << s.h_msl << ','
            << s.pressure_altitude / units::ft << ',' << s.qnh_altitude / units::ft << ',' << s.tas / units::kt << ','
            << s.cas / units::kt << ',' << s.ias / units::kt << ',' << std::setprecision(4) << s.mach << ','
            << std::setprecision(2) << s.ground_speed / units::kt << ',' << s.track_deg << ',' << s.heading_deg << ','
            << std::setprecision(3) << s.gamma_deg << ',' << s.bank_deg << ',' << std::setprecision(1) << s.mass << ','
            << s.fuel_used << ',' << s.thrust << ',' << std::setprecision(4) << s.fuel_flow << ','
            << std::setprecision(3) << s.flap << ',' << s.speedbrake << ',' << s.gear << ',' << s.load_factor << ','
            << s.station / units::nm << ',' << std::setprecision(1) << s.cross_track << ',' << to_string(s.mode) << '\n';
    }
    return true;
}

std::string trajectory_json(const Trajectory& t, const ProfileParams& profile, const Problem& problem) {
    using nlohmann::json;
    json j;
    j["schema"] = "strangetide.result/1";
    j["status"] = std::string(to_string(t.status));
    j["feasible"] = t.feasible();
    j["epoch"] = format_utc(t.epoch_unix);
    j["eta"] = format_utc(t.epoch_unix + t.t_end);
    j["elapsed_s"] = t.t_end;
    j["fuel_used_kg"] = t.fuel_used;
    j["objective"] = {{"total", t.objective},
                      {"fuel_kg", t.fuel_used},
                      {"time_s", t.t_end},
                      {"time_cost_kg_per_s", problem.time_cost},
                      {"soft_penalty_kg", t.penalty}};
    j["unable"] = t.unable;
    j["profile"] = {{"description", describe_profile(profile, problem)},
                    {"cruise_mach", profile.cruise_mach},
                    {"cruise_pressure_altitude_ft", profile.cruise_pressure_altitude / units::ft},
                    {"tod_station_nm", profile.tod_station / units::nm},
                    {"decel_station_nm", profile.decel_station / units::nm},
                    {"config_sequence", profile.config_sequence}};
    j["versions"] = {{"model", t.model_version}, {"weather", t.weather_version}, {"integrator", t.integrator}};
    j["work"] = {{"steps", t.steps},
                 {"rhs_evaluations", t.rhs_evaluations},
                 {"event_localizations", t.event_localizations},
                 {"wall_time_s", t.wall_time}};
    json crossings = json::array();
    const auto& plan_legs = problem.route.plan().legs;
    for (const auto& c : t.crossings) {
        json path = json::object();
        if (c.leg_index >= 0 && c.leg_index < static_cast<int>(plan_legs.size())) {
            const PlanLeg& l = plan_legs[static_cast<std::size_t>(c.leg_index)];
            path["leg_type"] = std::string(to_string(l.type));
            if (l.path.course_deg) path["course_true_deg"] = *l.path.course_deg;
            if (l.path.published_course_deg) path["course_published_deg"] = *l.path.published_course_deg;
            if (l.path.course_deg || l.path.radial_deg) path["magnetic_variation_deg"] = l.path.magnetic_variation_deg;
            if (l.path.resolved_length) path["resolved_length_nm"] = *l.path.resolved_length / units::nm;
            if (is_heading_leg(l.type)) path["predicted_drift_deg"] = l.path.drift_deg;
        }
        if (std::isfinite(c.termination_offset)) path["termination_offset_nm"] = c.termination_offset / units::nm;
        if (std::isfinite(c.mean_drift_deg)) path["mean_drift_deg"] = c.mean_drift_deg;
        crossings.push_back({{"fix", c.fix},
                             {"path", path},
                             {"leg_id", c.leg_id},
                             {"t_s", c.t},
                             {"utc", format_utc(t.epoch_unix + c.t)},
                             {"station_nm", c.station / units::nm},
                             {"pressure_altitude_ft", c.pressure_altitude / units::ft},
                             {"qnh_altitude_ft", c.qnh_altitude / units::ft},
                             {"ias_kt", c.ias / units::kt},
                             {"cas_kt", c.cas / units::kt},
                             {"mach", c.mach},
                             {"ground_speed_kt", c.ground_speed / units::kt},
                             {"mass_kg", c.mass},
                             {"flap", c.flap},
                             {"gear", c.gear}});
    }
    j["crossings"] = crossings;
    json margins = json::array();
    for (const auto& m : t.margins) {
        if (!m.evaluated) continue;
        margins.push_back({{"id", m.id},
                           {"kind", m.kind},
                           {"margin", m.margin},
                           {"unit", m.unit},
                           {"t_s", m.t},
                           {"leg_id", m.leg_id},
                           {"tolerance", m.tolerance},
                           {"soft", m.soft},
                           {"slack", m.slack()},
                           {"satisfied", m.satisfied()}});
    }
    j["margins"] = margins;
    json events = json::array();
    for (const auto& e : t.events) {
        events.push_back({{"t_s", e.t}, {"station_nm", e.station / units::nm}, {"kind", e.kind}, {"detail", e.detail}});
    }
    j["events"] = events;
    json diags = json::array();
    for (const auto& d : t.diagnostics.items()) {
        diags.push_back({{"code", d.code}, {"message", d.message}, {"source", d.source_id}});
    }
    j["diagnostics"] = diags;
    return j.dump(2);
}

bool write_text(const std::string& path, const std::string& text) {
    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    out << text;
    return static_cast<bool>(out);
}

}  // namespace strangetide
