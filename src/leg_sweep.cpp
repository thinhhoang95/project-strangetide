// `strangetide sweep`: compile every procedure of a set of airports from the
// AIRAC cycle and tally compile success per path terminator and the failure
// reasons (the path-terminator experiment; see docs/src/leg_sweep.md).

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "strangetide/airac.hpp"
#include "strangetide/route.hpp"

namespace strangetide {

namespace {

struct Case {
    std::string icao, kind, label;
    airac::RouteRequest req;
};

struct TypeTally {
    long legs = 0;          // legs of this type in every case
    long in_compiled = 0;   // ... in cases that compiled
    long failed_here = 0;   // cases whose first error is at a leg of this type
};

bool is_runway_qualifier(const std::string& q) {
    std::string s = q.rfind("RW", 0) == 0 ? q.substr(2) : q;
    return s.size() >= 2 && std::isdigit(static_cast<unsigned char>(s[0])) &&
           std::isdigit(static_cast<unsigned char>(s[1]));
}

std::string runway_of(const std::string& qualifier, const airac::Airport& ap) {
    std::string q = qualifier.rfind("RW", 0) == 0 ? qualifier.substr(2) : qualifier;
    for (const airac::Runway& r : ap.runways) {
        if (r.ident == q) return r.ident;
    }
    if (q.size() == 3 && q[2] == 'B') {
        for (const airac::Runway& r : ap.runways) {
            if (r.ident.substr(0, 2) == q.substr(0, 2)) return r.ident;
        }
    }
    return q;
}

std::string first_fix(const airac::Procedure& p) {
    for (const airac::ProcLeg& l : p.legs) {
        if (!l.ident.empty() && l.position) return l.ident;
    }
    return {};
}

// Every block of every procedure appears in at least one case.
std::vector<Case> cases_for(const airac::Airport& ap, const airac::AirportProcedures& procs, bool missed) {
    std::vector<Case> out;
    std::map<std::string, std::vector<const airac::Procedure*>> sids, stars;
    for (const auto& p : procs.procedures) {
        if (p.kind == airac::ProcKind::Sid) sids[p.name].push_back(&p);
        if (p.kind == airac::ProcKind::Star) stars[p.name].push_back(&p);
    }
    const std::string any_runway = ap.runways.empty() ? std::string() : ap.runways.front().ident;
    for (const auto& [name, blocks] : sids) {
        std::vector<std::string> runways, transitions;
        for (const auto* b : blocks) {
            if (is_runway_qualifier(b->qualifier)) runways.push_back(runway_of(b->qualifier, ap));
            else if (b->qualifier != "ALL") transitions.push_back(b->qualifier);
        }
        if (runways.empty()) runways.push_back(any_runway);
        for (std::size_t k = 0; k < std::max(runways.size(), transitions.size()); ++k) {
            Case c{ap.icao, "SID", "SID " + name, {}};
            c.req.departure_airport = ap.icao;
            c.req.departure_runway = runways[std::min(k, runways.size() - 1)];
            c.req.sid = name;
            if (k < transitions.size()) c.req.sid_transition = transitions[k];
            c.label += " RW" + c.req.departure_runway + (c.req.sid_transition.empty() ? "" : "." + c.req.sid_transition);
            out.push_back(std::move(c));
        }
    }
    for (const auto& [name, blocks] : stars) {
        std::vector<std::string> runways, transitions;
        const airac::Procedure* common = nullptr;
        for (const auto* b : blocks) {
            if (is_runway_qualifier(b->qualifier)) runways.push_back(b->qualifier);
            else if (b->qualifier == "ALL") common = b;
            else transitions.push_back(b->qualifier);
        }
        if (runways.empty()) runways.push_back(any_runway);
        for (std::size_t k = 0; k < std::max(runways.size(), transitions.size()); ++k) {
            Case c{ap.icao, "STAR", "STAR " + name, {}};
            c.req.arrival_airport = ap.icao;
            c.req.star = name;
            c.req.runway = runway_of(runways[std::min(k, runways.size() - 1)], ap);
            std::string start;
            if (k < transitions.size()) {
                c.req.star_transition = transitions[k];
                for (const auto* b : blocks) {
                    if (b->qualifier == transitions[k]) start = first_fix(*b);
                }
            } else if (common) {
                start = first_fix(*common);
            } else {
                for (const auto* b : blocks) {
                    if (is_runway_qualifier(b->qualifier) && runway_of(b->qualifier, ap) == c.req.runway) start = first_fix(*b);
                }
            }
            if (start.empty()) continue;
            c.req.route = start;
            c.label += " " + c.req.runway + (c.req.star_transition.empty() ? "" : "." + c.req.star_transition);
            out.push_back(std::move(c));
        }
    }
    // Approaches: every transition with its final, and each final on its own.
    for (const auto& p : procs.procedures) {
        if (p.kind != airac::ProcKind::ApproachTransition && p.kind != airac::ProcKind::Final) continue;
        Case c{ap.icao, missed ? "APPROACH+MA" : "APPROACH", "", {}};
        c.req.arrival_airport = ap.icao;
        c.req.approach = p.name;
        c.req.runway = runway_of(p.qualifier, ap);
        c.req.missed_approach = missed;
        if (p.kind == airac::ProcKind::ApproachTransition) c.req.approach_transition = p.transition;
        c.req.route = first_fix(p);
        if (c.req.route.empty()) continue;
        c.label = "APP " + p.name + (c.req.approach_transition.empty() ? "" : "." + c.req.approach_transition);
        out.push_back(std::move(c));
    }
    return out;
}

}  // namespace

int run_leg_sweep(const std::string& airac_dir, const std::vector<std::string>& airport_list, int sample, unsigned seed,
                  const std::string& out_dir) {
    Diagnostics d;
    const auto t0 = std::chrono::steady_clock::now();
    auto db = airac::Database::load(airac_dir, d);
    if (!db) {
        std::cerr << d.to_string();
        return 1;
    }
    std::vector<const airac::Airport*> airports;
    if (!airport_list.empty()) {
        for (const auto& icao : airport_list) {
            if (const airac::Airport* a = db->airport(icao)) airports.push_back(a);
        }
    } else {
        for (const airac::Airport& a : db->airports()) {
            if (std::filesystem::exists(airac_dir + "/proc/" + a.icao + ".txt")) airports.push_back(&a);
        }
        if (sample > 0 && sample < static_cast<int>(airports.size())) {
            std::mt19937 rng(seed);
            std::shuffle(airports.begin(), airports.end(), rng);
            airports.resize(static_cast<std::size_t>(sample));
            std::sort(airports.begin(), airports.end(),
                      [](const airac::Airport* a, const airac::Airport* b) { return a->icao < b->icao; });
        }
    }
    std::map<std::string, TypeTally> by_type;
    std::map<std::string, std::pair<long, long>> by_kind;  // cases, compiled
    std::map<std::string, long> reasons;                   // code -> count
    std::map<std::string, std::string> reason_example;
    std::map<std::string, long> warnings;
    std::vector<std::string> failure_rows;
    long cases = 0, compiled = 0, build_failed = 0;
    double compile_time = 0;
    for (const airac::Airport* ap : airports) {
        Diagnostics pd;
        const auto procs = db->load_procedures(ap->icao, pd);
        if (!procs) continue;
        for (bool missed : {false, true}) {
            for (Case& c : cases_for(*ap, *procs, missed)) {
                if (missed && c.kind != "APPROACH+MA") continue;
                ++cases;
                auto& kind = by_kind[c.kind];
                ++kind.first;
                Diagnostics cd;
                const auto plan = airac::build_flight_plan(*db, c.req, cd);
                std::string code, leg_type = "-", message;
                if (!plan) {
                    ++build_failed;
                    code = cd.first_error() ? cd.first_error()->code : "build";
                    message = cd.first_error() ? cd.first_error()->message : "";
                } else {
                    const auto tc = std::chrono::steady_clock::now();
                    const auto route = compile_plan(*plan, CompileOptions{}, cd);
                    compile_time += std::chrono::duration<double>(std::chrono::steady_clock::now() - tc).count();
                    for (const PlanLeg& l : plan->legs) {
                        TypeTally& t = by_type[std::string(to_string(l.type))];
                        ++t.legs;
                        if (route) ++t.in_compiled;
                    }
                    if (route) {
                        ++compiled;
                        ++kind.second;
                    } else {
                        code = cd.first_error() ? cd.first_error()->code : "compile";
                        message = cd.first_error() ? cd.first_error()->message : "";
                        const std::string src = cd.first_error() ? cd.first_error()->source_id : "";
                        for (const PlanLeg& l : plan->legs) {
                            if (l.id == src) {
                                leg_type = std::string(to_string(l.type));
                                break;
                            }
                        }
                        if (leg_type != "-") ++by_type[leg_type].failed_here;
                    }
                }
                for (const auto& x : cd.items()) {
                    if (x.severity == Severity::Warning) ++warnings[x.code];
                }
                if (!code.empty()) {
                    ++reasons[code + " @" + leg_type];
                    reason_example.emplace(code + " @" + leg_type, c.icao + " " + c.label + ": " + message);
                    std::string m = message;
                    std::replace(m.begin(), m.end(), ',', ';');
                    failure_rows.push_back(c.icao + "," + c.kind + "," + c.label + "," + code + "," + leg_type + "," + m);
                }
            }
        }
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os << "airports " << airports.size() << ", cases " << cases << ", compiled " << compiled << " ("
       << std::setprecision(1) << 100.0 * static_cast<double>(compiled) / std::max(1L, cases) << " %), build failures "
       << build_failed << "; wall " << std::setprecision(1) << wall << " s, compile " << compile_time << " s\n\n";
    os << "kind,cases,compiled,percent\n";
    for (const auto& [k, v] : by_kind) {
        os << k << "," << v.first << "," << v.second << "," << std::setprecision(1)
           << 100.0 * static_cast<double>(v.second) / std::max(1L, v.first) << "\n";
    }
    os << "\nleg_type,legs,in_compiled_cases,percent,first_error_here\n";
    for (const auto& [k, v] : by_type) {
        os << k << "," << v.legs << "," << v.in_compiled << "," << std::setprecision(1)
           << 100.0 * static_cast<double>(v.in_compiled) / std::max(1L, v.legs) << "," << v.failed_here << "\n";
    }
    std::vector<std::pair<std::string, long>> rs(reasons.begin(), reasons.end());
    std::sort(rs.begin(), rs.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    os << "\nfailure (first error @ leg type),count,example\n";
    for (const auto& [k, v] : rs) os << k << "," << v << ",\"" << reason_example[k] << "\"\n";
    os << "\nwarning,count\n";
    for (const auto& [k, v] : warnings) os << k << "," << v << "\n";
    std::cout << os.str();
    if (!out_dir.empty()) {
        std::filesystem::create_directories(out_dir);
        std::ofstream(out_dir + "/summary.txt") << os.str();
        std::ofstream f(out_dir + "/failures.csv");
        f << "airport,kind,case,code,leg_type,message\n";
        for (const auto& r : failure_rows) f << r << "\n";
    }
    return 0;
}

}  // namespace strangetide
