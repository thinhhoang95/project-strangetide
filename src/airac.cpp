#include "strangetide/airac.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

#include "strangetide/units.hpp"

namespace strangetide::airac {

namespace {

bool read_file(const std::string& path, std::string& out) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return false;
    std::ostringstream ss;
    ss << in.rdbuf();
    out = ss.str();
    return true;
}

std::string_view trim(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r')) s.remove_prefix(1);
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) s.remove_suffix(1);
    return s;
}

void split(std::string_view line, std::vector<std::string_view>& out) {
    out.clear();
    std::size_t start = 0;
    while (true) {
        const std::size_t comma = line.find(',', start);
        if (comma == std::string_view::npos) {
            out.push_back(trim(line.substr(start)));
            return;
        }
        out.push_back(trim(line.substr(start, comma - start)));
        start = comma + 1;
    }
}

// Iterate lines (handles \n and \r\n).
template <typename F>
void for_each_line(std::string_view text, F&& f) {
    int number = 0;
    std::size_t start = 0;
    while (start <= text.size()) {
        std::size_t end = text.find('\n', start);
        if (end == std::string_view::npos) end = text.size();
        std::string_view line = text.substr(start, end - start);
        if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
        ++number;
        f(line, number);
        if (end == text.size()) break;
        start = end + 1;
    }
}

bool to_double(std::string_view s, double& v) {
    s = trim(s);
    if (s.empty() || s.size() > 63) return false;
    char buf[64];
    std::copy(s.begin(), s.end(), buf);
    buf[s.size()] = '\0';
    char* end = nullptr;
    v = std::strtod(buf, &end);
    return end == buf + s.size();
}

double num(const std::vector<std::string_view>& f, std::size_t i, double fallback = 0.0) {
    double v = fallback;
    if (i < f.size() && to_double(f[i], v)) return v;
    return fallback;
}

int inum(const std::vector<std::string_view>& f, std::size_t i) { return static_cast<int>(std::lround(num(f, i))); }

std::string str(const std::vector<std::string_view>& f, std::size_t i) {
    return i < f.size() ? std::string(f[i]) : std::string();
}

std::optional<geo::LatLon> latlon(const std::vector<std::string_view>& f, std::size_t i) {
    double lat = 0, lon = 0;
    if (i + 1 >= f.size() || !to_double(f[i], lat) || !to_double(f[i + 1], lon)) return std::nullopt;
    if (std::abs(lat) > 90.0 || std::abs(lon) > 180.0) return std::nullopt;
    return geo::LatLon{lat, lon};
}

TurnDirection turn_from(int code) {
    return code == 1 ? TurnDirection::Left : code == 2 ? TurnDirection::Right : TurnDirection::None;
}

bool has_fix_fields(LegType t) {
    switch (t) {
        case LegType::IF: case LegType::TF: case LegType::CF: case LegType::DF: case LegType::RF:
        case LegType::AF: case LegType::FA: case LegType::FC: case LegType::FD: case LegType::FM:
        case LegType::HA: case LegType::HF: case LegType::HM:
            return true;
        default:
            return false;
    }
}

ProcLeg parse_leg(LegType type, const std::vector<std::string_view>& f, int line) {
    ProcLeg leg;
    leg.type = type;
    leg.line = line;
    if (has_fix_fields(type)) {
        leg.ident = str(f, 1);
        leg.position = latlon(f, 2);
    }
    // Field positions by layout (0 = leg type).
    std::size_t turn = 0, nav = 0, alt = 0, flyover = 0;
    switch (type) {
        case LegType::IF: nav = 4; alt = 7; break;
        case LegType::TF: case LegType::CF: turn = 4; nav = 5; alt = 10; flyover = 17; break;
        case LegType::DF: turn = 4; nav = 5; alt = 8; flyover = 15; break;
        case LegType::RF: turn = 4; nav = 5; alt = 8; break;
        default: break;
    }
    if (turn) leg.turn = turn_from(inum(f, turn));
    if (nav) leg.navaid = str(f, nav);
    if (alt) {
        leg.altitude_code = inum(f, alt);
        leg.altitude1_ft = num(f, alt + 1);
        leg.altitude2_ft = num(f, alt + 2);
        leg.speed_code = inum(f, alt + 3);
        leg.speed_kt = num(f, alt + 4);
    }
    if (flyover) leg.fly_over = inum(f, flyover) == 1;
    return leg;
}

bool runway_matches(std::string_view qualifier, std::string_view runway) {
    if (qualifier == runway) return true;
    if (qualifier.size() >= 2 && qualifier.substr(0, 2) == "RW") qualifier.remove_prefix(2);
    if (qualifier == runway) return true;
    // "07B" = both parallel runways 07L/07R (and 07C)
    if (qualifier.size() == 3 && qualifier[2] == 'B' && runway.size() == 3 && qualifier.substr(0, 2) == runway.substr(0, 2)) {
        return true;
    }
    return false;
}

std::string fmt_ft(double ft) {
    std::ostringstream os;
    os << static_cast<long>(std::lround(ft)) << " ft";
    return os.str();
}

}  // namespace

// ---------------------------------------------------------------------------
// Database

std::optional<Database> Database::load(const std::string& directory, Diagnostics& diags) {
    Database db;
    db.dir_ = directory;
    std::string text;
    std::vector<std::string_view> f;

    if (read_file(directory + "/Cycle.txt", text)) db.cycle_ = std::string(trim(text.substr(0, text.find_first_of("\r\n"))));

    if (!read_file(directory + "/Waypoints.txt", text)) {
        diags.error("airac.io", "cannot read Waypoints.txt", directory);
        return std::nullopt;
    }
    for_each_line(text, [&](std::string_view line, int) {
        if (line.empty()) return;
        split(line, f);
        const auto pos = latlon(f, 1);
        if (f.size() < 3 || !pos || f[0].empty()) return;
        db.fixes_.push_back({std::string(f[0]), *pos, str(f, 3), FixKind::Waypoint});
    });

    if (read_file(directory + "/Navaids.txt", text)) {
        for_each_line(text, [&](std::string_view line, int) {
            if (line.empty()) return;
            split(line, f);
            const auto pos = latlon(f, 6);
            if (f.size() < 8 || !pos || f[0].empty()) return;
            db.fixes_.push_back({std::string(f[0]), *pos, str(f, 9), FixKind::Navaid});
        });
    } else {
        diags.warning("airac.io", "cannot read Navaids.txt", directory);
    }

    if (read_file(directory + "/Airports.txt", text)) {
        for_each_line(text, [&](std::string_view line, int) {
            if (line.empty()) return;
            split(line, f);
            if (f[0] == "A" && f.size() >= 6) {
                Airport a;
                a.icao = str(f, 1);
                a.name = str(f, 2);
                if (const auto pos = latlon(f, 3)) a.reference = *pos;
                a.elevation_ft = num(f, 5);
                db.airport_index_[a.icao] = db.airports_.size();
                db.fixes_.push_back({a.icao, a.reference, {}, FixKind::Airport});
                db.airports_.push_back(std::move(a));
            } else if (f[0] == "R" && f.size() >= 12 && !db.airports_.empty()) {
                Runway r;
                r.ident = str(f, 1);
                r.heading_deg = num(f, 2);
                r.length_ft = num(f, 3);
                r.width_ft = num(f, 4);
                if (const auto pos = latlon(f, 8)) r.threshold = *pos;
                r.threshold_elevation_ft = num(f, 10);
                r.glidepath_deg = num(f, 11);
                db.airports_.back().runways.push_back(std::move(r));
            }
        });
    } else {
        diags.warning("airac.io", "cannot read Airports.txt", directory);
    }

    if (read_file(directory + "/ATS.txt", text)) {
        for_each_line(text, [&](std::string_view line, int) {
            if (line.empty()) return;
            split(line, f);
            if (f[0] == "A" && f.size() >= 2) {
                db.airway_index_.emplace(std::string(f[1]), db.airways_.size());
                db.airways_.push_back(Airway{std::string(f[1]), {}});
            } else if (f[0] == "S" && f.size() >= 10 && !db.airways_.empty()) {
                const auto a = latlon(f, 2);
                const auto b = latlon(f, 5);
                if (!a || !b) return;
                db.airways_.back().segments.push_back({str(f, 1), *a, str(f, 4), *b, num(f, 9)});
            }
        });
    } else {
        diags.warning("airac.io", "cannot read ATS.txt", directory);
    }

    db.fix_index_.reserve(db.fixes_.size());
    for (std::size_t i = 0; i < db.fixes_.size(); ++i) db.fix_index_.emplace(db.fixes_[i].ident, i);
    return db;
}

std::vector<const Fix*> Database::fixes(std::string_view ident) const {
    std::vector<const Fix*> out;
    const auto range = fix_index_.equal_range(std::string(ident));
    for (auto it = range.first; it != range.second; ++it) out.push_back(&fixes_[it->second]);
    return out;
}

const Fix* Database::nearest_fix(std::string_view ident, geo::LatLon near) const {
    const Fix* best = nullptr;
    double best_d = 0;
    for (const Fix* fx : fixes(ident)) {
        const double d = geo::inverse(near, fx->position).distance;
        if (!best || d < best_d) {
            best = fx;
            best_d = d;
        }
    }
    return best;
}

const Airport* Database::airport(std::string_view icao) const {
    const auto it = airport_index_.find(std::string(icao));
    return it == airport_index_.end() ? nullptr : &airports_[it->second];
}

std::vector<const Airway*> Database::airways(std::string_view ident) const {
    std::vector<const Airway*> out;
    const auto range = airway_index_.equal_range(std::string(ident));
    for (auto it = range.first; it != range.second; ++it) out.push_back(&airways_[it->second]);
    return out;
}

AirportProcedures parse_procedures(std::string_view icao, std::string_view text, Diagnostics& diags) {
    AirportProcedures ap;
    ap.icao = std::string(icao);
    Procedure* current = nullptr;
    std::vector<std::string_view> f;
    for_each_line(text, [&](std::string_view line, int number) {
        if (trim(line).empty()) {
            current = nullptr;
            return;
        }
        split(line, f);
        const std::string_view kind = f[0];
        if (kind == "A" || kind == "R" || kind == "X" || kind == "M") return;  // M: marker beacons
        if (kind == "P") {
            if (const auto pos = latlon(f, 2)) ap.terminal_points[str(f, 1)] = *pos;
            return;
        }
        if (kind == "SID" || kind == "STAR" || kind == "APPTR" || kind == "FINAL") {
            Procedure p;
            p.kind = kind == "SID" ? ProcKind::Sid
                     : kind == "STAR" ? ProcKind::Star
                     : kind == "APPTR" ? ProcKind::ApproachTransition
                                       : ProcKind::Final;
            p.name = str(f, 1);
            p.qualifier = str(f, 2);
            if (p.kind == ProcKind::ApproachTransition) p.transition = str(f, 3);
            ap.procedures.push_back(std::move(p));
            current = &ap.procedures.back();
            return;
        }
        const LegType type = parse_leg_type(kind);
        if (type == LegType::Unknown) {
            diags.warning("airac.record", "unknown record type '" + std::string(kind) + "'",
                          std::string(icao) + ":" + std::to_string(number));
            return;
        }
        if (!current) {
            diags.warning("airac.record", "leg outside a procedure block", std::string(icao) + ":" + std::to_string(number));
            return;
        }
        current->legs.push_back(parse_leg(type, f, number));
    });
    return ap;
}

std::optional<AirportProcedures> Database::load_procedures(std::string_view icao, Diagnostics& diags) const {
    std::string text;
    const std::string path = dir_ + "/proc/" + std::string(icao) + ".txt";
    if (!read_file(path, text)) {
        diags.error("airac.io", "no procedure file for " + std::string(icao), path);
        return std::nullopt;
    }
    return parse_procedures(icao, text, diags);
}

// ---------------------------------------------------------------------------
// Flight-plan builder

AltitudeWindow altitude_window_from_code(int code, double alt1_ft, double alt2_ft, double transition_altitude_ft,
                                         double qnh, Diagnostics& diags, const std::string& where) {
    AltitudeWindow w;
    const double basis_ft = code == 4 ? alt2_ft : alt1_ft;
    const bool flight_level = basis_ft >= transition_altitude_ft;
    w.datum = flight_level ? AltitudeDatum::PressureAltitude : AltitudeDatum::Qnh;
    w.altimeter_setting = flight_level ? phys::p0 : qnh;
    auto label = [&](double ft) {
        if (flight_level) {
            std::ostringstream os;
            os << "FL" << static_cast<long>(std::lround(ft / 100.0));
            return os.str();
        }
        return fmt_ft(ft);
    };
    switch (code) {
        case 1:  // at (published as a single value; flown within +/-100 ft modelling tolerance)
            w.lower = (alt1_ft - 100.0) * units::ft;
            w.upper = (alt1_ft + 100.0) * units::ft;
            w.published = "at " + label(alt1_ft) + " (+/-100 ft tolerance)";
            break;
        case 2:
            w.lower = alt1_ft * units::ft;
            w.published = "at or above " + label(alt1_ft);
            break;
        case 3:
            w.upper = alt1_ft * units::ft;
            w.published = "at or below " + label(alt1_ft);
            break;
        case 4:
            w.upper = alt1_ft * units::ft;
            w.lower = alt2_ft * units::ft;
            w.published = "between " + label(alt2_ft) + " and " + label(alt1_ft);
            break;
        default:
            diags.warning("airac.altitude_code", "unknown altitude restriction code " + std::to_string(code), where);
            break;
    }
    return w;
}

namespace {

struct Builder {
    const Database& db;
    const RouteRequest& req;
    Diagnostics& diags;
    FlightPlan plan;
    double persist_speed_kt = 1e9;   // most restrictive speed limit so far (persists until the gate)
    double altitude_estimate_ft = 20000.0;

    // Design ground speed for a procedure turn at this leg's fix.
    double procedure_design_speed(const ProcLeg& pl) {
        if (pl.altitude_code != 0) altitude_estimate_ft = pl.altitude_code == 4 ? pl.altitude2_ft : pl.altitude1_ft;
        if (pl.speed_code == 1 && pl.speed_kt > 0) persist_speed_kt = std::min(persist_speed_kt, pl.speed_kt);
        const double base = altitude_estimate_ft > 10000.0 ? 300.0 : 250.0;
        const double ias_kt = std::min(base, persist_speed_kt);
        const double tas_kt = ias_kt * (1.0 + 0.02 * altitude_estimate_ft / 1000.0);
        return (tas_kt + req.terminal_wind_margin_kt) * units::kt;
    }

    geo::LatLon last_position() const { return plan.legs.back().fix; }
    const std::string& last_ident() const { return plan.legs.back().fix_ident; }

    void add_fix_leg(LegType type, const std::string& ident, geo::LatLon pos, const std::string& id,
                     const std::string& source, double rnp_nm) {
        PlanLeg leg;
        leg.id = id;
        leg.type = plan.legs.empty() ? LegType::IF : type;
        leg.fix_ident = ident;
        leg.fix = pos;
        leg.source = source;
        leg.corridor_half_width = rnp_nm * units::nm;
        plan.legs.push_back(std::move(leg));
    }

    bool expand_airway(const std::string& awy, const std::string& target) {
        const geo::LatLon here = last_position();
        const std::string from = last_ident();
        for (const Airway* a : db.airways(awy)) {
            const auto& s = a->segments;
            const auto n = static_cast<long>(s.size());
            auto near_here = [&](geo::LatLon p) { return geo::inverse(p, here).distance < 5000.0; };
            long i0 = -1, j1 = -1;
            for (long i = 0; i < n; ++i) {
                if (s[static_cast<std::size_t>(i)].from == from && near_here(s[static_cast<std::size_t>(i)].from_position)) i0 = i;
            }
            if (i0 >= 0) {
                for (long j = i0; j < n; ++j) {
                    if (s[static_cast<std::size_t>(j)].to == target) { j1 = j; break; }
                }
                if (j1 >= 0) {
                    for (long k = i0; k <= j1; ++k) {
                        const auto& seg = s[static_cast<std::size_t>(k)];
                        add_fix_leg(LegType::TF, seg.to, seg.to_position, "AWY " + awy + " " + seg.from + "-" + seg.to,
                                    "airway " + awy, req.rnp_enroute_nm);
                    }
                    return true;
                }
            }
            // Reverse direction along the airway.
            i0 = -1;
            for (long i = 0; i < n; ++i) {
                if (s[static_cast<std::size_t>(i)].to == from && near_here(s[static_cast<std::size_t>(i)].to_position)) i0 = i;
            }
            if (i0 >= 0) {
                for (long j = i0; j >= 0; --j) {
                    if (s[static_cast<std::size_t>(j)].from == target) { j1 = j; break; }
                }
                if (j1 >= 0) {
                    for (long k = i0; k >= j1; --k) {
                        const auto& seg = s[static_cast<std::size_t>(k)];
                        add_fix_leg(LegType::TF, seg.from, seg.from_position,
                                    "AWY " + awy + " " + seg.to + "-" + seg.from, "airway " + awy, req.rnp_enroute_nm);
                    }
                    return true;
                }
            }
        }
        diags.error("airac.airway", "airway " + awy + " does not connect " + from + " to " + target, awy);
        return false;
    }

    std::optional<geo::LatLon> resolve_fix(const std::string& ident, geo::LatLon near) {
        const Fix* fx = db.nearest_fix(ident, near);
        if (!fx) {
            diags.error("airac.fix", "unknown fix " + ident, ident);
            return std::nullopt;
        }
        return fx->position;
    }

    bool enroute() {
        std::istringstream in(req.route);
        std::vector<std::string> tok;
        for (std::string t; in >> t;) tok.push_back(t);
        if (tok.empty()) return true;
        geo::LatLon ref{};
        if (const Airport* ap = db.airport(req.arrival_airport)) ref = ap->reference;
        // Disambiguate the first fix: prefer a candidate on the following airway.
        const Fix* first = nullptr;
        if (tok.size() > 1 && !db.airways(tok[1]).empty()) {
            for (const Fix* fx : db.fixes(tok[0])) {
                for (const Airway* a : db.airways(tok[1])) {
                    for (const auto& s : a->segments) {
                        if ((s.from == tok[0] && geo::inverse(s.from_position, fx->position).distance < 5000.0) ||
                            (s.to == tok[0] && geo::inverse(s.to_position, fx->position).distance < 5000.0)) {
                            first = fx;
                        }
                    }
                }
            }
        }
        if (!first) first = db.nearest_fix(tok[0], ref);
        if (!first) {
            diags.error("airac.fix", "unknown fix " + tok[0], tok[0]);
            return false;
        }
        add_fix_leg(LegType::IF, first->ident, first->position, "ROUTE " + first->ident, "route", req.rnp_enroute_nm);
        for (std::size_t i = 1; i < tok.size(); ++i) {
            const std::string& t = tok[i];
            if (t == "DCT") continue;
            if (i + 1 < tok.size() && !db.airways(t).empty() && db.fixes(t).empty()) {
                if (!expand_airway(t, tok[i + 1])) return false;
                ++i;
                continue;
            }
            const auto pos = resolve_fix(t, last_position());
            if (!pos) return false;
            add_fix_leg(LegType::TF, t, *pos, "DCT " + last_ident() + "-" + t, "direct", req.rnp_enroute_nm);
        }
        return true;
    }

    void append_procedure(const AirportProcedures& ap, const Procedure& p, const std::string& label, double rnp_nm) {
        int index = 0;
        for (const ProcLeg& pl : p.legs) {
            ++index;
            PlanLeg leg;
            leg.type = pl.type;
            leg.fix_ident = pl.ident;
            leg.id = label + " #" + std::to_string(index) + (pl.ident.empty() ? "" : " " + pl.ident);
            leg.source = label;
            leg.fly_over = pl.fly_over;
            leg.turn = pl.turn;
            leg.corridor_half_width = rnp_nm * units::nm;
            leg.design_ground_speed = procedure_design_speed(pl);
            if (pl.position) leg.fix = *pl.position;
            if (pl.type == LegType::RF) {
                leg.arc_center_ident = pl.navaid;
                if (const auto it = ap.terminal_points.find(pl.navaid); it != ap.terminal_points.end()) {
                    leg.arc_center = it->second;
                } else if (const Fix* c = db.nearest_fix(pl.navaid, leg.fix)) {
                    if (geo::inverse(c->position, leg.fix).distance < 50 * units::nm) leg.arc_center = c->position;
                }
            }
            if (pl.altitude_code != 0) {
                leg.altitude = altitude_window_from_code(pl.altitude_code, pl.altitude1_ft, pl.altitude2_ft,
                                                         req.transition_altitude_ft, req.qnh, diags, leg.id);
            }
            if (pl.speed_code == 1) {
                SpeedWindow sw;
                sw.upper = pl.speed_kt * units::kt;
                sw.basis = airdata::SpeedBasis::IAS;
                sw.published = "at or below " + std::to_string(static_cast<int>(pl.speed_kt)) + " kt IAS";
                leg.speed = sw;
            } else if (pl.speed_code != 0) {
                diags.warning("airac.speed_code", "unknown speed restriction code " + std::to_string(pl.speed_code),
                              leg.id);
            }
            // Join: a procedure starting with IF at the current fix continues the plan.
            if (!plan.legs.empty() && leg.type == LegType::IF && pl.position &&
                geo::inverse(*pl.position, last_position()).distance < 20.0) {
                PlanLeg& prev = plan.legs.back();
                if (!prev.altitude) prev.altitude = leg.altitude;
                if (!prev.speed) prev.speed = leg.speed;
                if (!prev.design_ground_speed) prev.design_ground_speed = leg.design_ground_speed;
                continue;
            }
            if (!plan.legs.empty() && leg.type == LegType::IF && pl.position) {
                // Procedure entry away from the current fix: join with a direct TF.
                diags.warning("airac.join", "direct to procedure entry " + pl.ident + " from " + last_ident(), leg.id);
                leg.type = LegType::TF;
            }
            if (plan.legs.empty()) leg.type = LegType::IF;
            plan.legs.push_back(std::move(leg));
        }
    }

    bool procedures() {
        if (req.star.empty() && req.approach.empty()) return true;
        const auto ap = db.load_procedures(req.arrival_airport, diags);
        if (!ap) return false;
        if (!req.star.empty()) {
            std::vector<const Procedure*> parts;
            auto find = [&](auto pred) -> const Procedure* {
                for (const auto& p : ap->procedures) {
                    if (p.kind == ProcKind::Star && p.name == req.star && pred(p)) return &p;
                }
                return nullptr;
            };
            if (!req.star_transition.empty()) {
                const Procedure* t = find([&](const Procedure& p) { return p.qualifier == req.star_transition; });
                if (!t) {
                    diags.error("airac.star", "STAR " + req.star + " has no transition " + req.star_transition, req.star);
                    return false;
                }
                parts.push_back(t);
            }
            if (const Procedure* c = find([](const Procedure& p) { return p.qualifier == "ALL"; })) parts.push_back(c);
            if (const Procedure* r = find([&](const Procedure& p) { return runway_matches(p.qualifier, req.runway); })) {
                parts.push_back(r);
            }
            if (parts.empty() || (parts.size() == 1 && !req.star_transition.empty())) {
                diags.error("airac.star", "STAR " + req.star + " not found for runway " + req.runway, req.star);
                return false;
            }
            for (const Procedure* p : parts) {
                append_procedure(*ap, *p, "STAR " + req.star + "[" + p->qualifier + "]", req.rnp_terminal_nm);
            }
        }
        if (!req.approach.empty()) {
            if (!req.approach_transition.empty()) {
                const Procedure* t = nullptr;
                for (const auto& p : ap->procedures) {
                    if (p.kind == ProcKind::ApproachTransition && p.name == req.approach &&
                        p.transition == req.approach_transition) {
                        t = &p;
                    }
                }
                if (!t) {
                    diags.error("airac.approach", "approach " + req.approach + " has no transition " +
                                                      req.approach_transition, req.approach);
                    return false;
                }
                append_procedure(*ap, *t, "APPTR " + req.approach + "." + req.approach_transition, req.rnp_terminal_nm);
            }
            const Procedure* fin = nullptr;
            for (const auto& p : ap->procedures) {
                if (p.kind == ProcKind::Final && p.name == req.approach) fin = &p;
            }
            if (!fin) {
                diags.error("airac.approach", "final approach " + req.approach + " not found", req.approach);
                return false;
            }
            append_procedure(*ap, *fin, "FINAL " + req.approach, req.rnp_approach_nm);
        }
        return true;
    }

    bool truncate_at_gate() {
        if (req.gate_fix.empty()) return true;
        for (std::size_t i = plan.legs.size(); i-- > 0;) {
            if (plan.legs[i].fix_ident == req.gate_fix) {
                plan.legs.resize(i + 1);
                return true;
            }
        }
        diags.error("airac.gate", "gate fix " + req.gate_fix + " is not on the route", req.gate_fix);
        return false;
    }
};

}  // namespace

std::optional<FlightPlan> build_flight_plan(const Database& db, const RouteRequest& request, Diagnostics& diags) {
    Builder b{db, request, diags, {}};
    b.plan.id = request.route + (request.star.empty() ? "" : " " + request.star) +
                (request.approach.empty() ? "" : " " + request.approach);
    if (!b.enroute() || !b.procedures() || !b.truncate_at_gate()) return std::nullopt;
    if (b.plan.legs.size() < 2) {
        diags.error("airac.route", "route resolves to fewer than two fixes", b.plan.id);
        return std::nullopt;
    }
    return b.plan;
}

}  // namespace strangetide::airac
