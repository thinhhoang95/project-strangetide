#include "strangetide/airac.hpp"

#include <algorithm>
#include <cctype>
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
        case LegType::HA: case LegType::HF: case LegType::HM: case LegType::PI:
            return true;
        default:
            return false;
    }
}

ProcLeg parse_leg(LegType type, const std::vector<std::string_view>& f, int line) {
    ProcLeg leg;
    leg.type = type;
    leg.line = line;
    auto problem = [&](const std::string& what) { leg.problems.push_back(what); };
    // Field positions by layout (0 = leg type); records of supported types are
    // validated strictly so a truncated record can never become an unrestricted leg.
    std::size_t turn = 0, nav = 0, alt = 0, flyover = 0, course = 0, dist = 0, radius = 0, rnp = 0, min_fields = 0;
    std::size_t theta = 0, rho = 0, boundary = 0, role = 0;
    switch (type) {
        case LegType::IF: nav = 4; alt = 7; rnp = 15; min_fields = 15; break;
        // TF layout: fix, turn, navaid, theta, rho, course, distance, restrictions, role, fly-over.
        // FC/FD/CD/VD/PI share it (CD/VD without a fix); see docs/airac_format.md.
        case LegType::TF: case LegType::CF: case LegType::FC: case LegType::FD: case LegType::CD: case LegType::VD:
        case LegType::PI:
            turn = 4; nav = 5; theta = 6; rho = 7; course = 8; dist = 9; alt = 10; role = 16; flyover = 17; rnp = 18;
            min_fields = 18;
            break;
        case LegType::DF: turn = 4; nav = 5; alt = 8; flyover = 15; rnp = 16; min_fields = 16; break;
        case LegType::RF: turn = 4; nav = 5; radius = 7; alt = 8; role = 14; rnp = 16; min_fields = 16; break;
        case LegType::HM: case LegType::HA: case LegType::HF:
            turn = 4; nav = 5; course = 8; dist = 9; alt = 10; rnp = 18; min_fields = 18; break;
        case LegType::FA: case LegType::FM: turn = 4; nav = 5; theta = 6; rho = 7; course = 8; alt = 9; min_fields = 17; break;
        case LegType::AF: turn = 4; nav = 5; theta = 6; rho = 7; boundary = 8; alt = 9; min_fields = 17; break;
        case LegType::CA: case LegType::VA: turn = 1; course = 2; alt = 3; min_fields = 11; break;
        case LegType::CI: case LegType::VI: case LegType::CR: case LegType::VR:
            turn = 1; nav = 2; theta = 3; course = 4; alt = 5; min_fields = 13; break;
        case LegType::VM: turn = 3; course = 4; alt = 5; min_fields = 13; break;  // fields 1-2: the airport
        default: break;
    }
    if (has_fix_fields(type)) {
        leg.ident = str(f, 1);
        leg.position = latlon(f, 2);
        if (min_fields && (leg.ident.empty() || !leg.position)) problem("missing fix identifier or position");
    }
    if (min_fields && f.size() < min_fields) {
        problem("expected at least " + std::to_string(min_fields) + " fields, found " + std::to_string(f.size()));
        return leg;
    }
    auto number = [&](std::size_t i, const char* what) {
        double v = 0;
        if (!to_double(f[i], v)) problem(std::string("field ") + std::to_string(i) + " (" + what + ") is not a number");
        return v;
    };
    auto code = [&](std::size_t i, const char* what, int max_code) {
        const double v = number(i, what);
        const int c = static_cast<int>(std::lround(v));
        if (std::abs(v - c) > 1e-9 || c < 0 || c > max_code) {
            problem(std::string("unknown ") + what + " code '" + std::string(f[i]) + "'");
        }
        return c;
    };
    if (turn) leg.turn = turn_from(code(turn, "turn direction", 2));
    if (nav) leg.navaid = str(f, nav);
    if (course) leg.course_deg = number(course, "course");
    if (dist) leg.distance_nm = number(dist, "distance");
    if (radius) leg.arc_radius_nm = number(radius, "arc radius");
    if (theta) leg.theta_deg = number(theta, "theta");
    if (rho) leg.rho_nm = number(rho, "rho");
    if (boundary) leg.boundary_deg = number(boundary, "boundary radial");
    if (role) leg.fix_role = code(role, "fix role", 9);
    if (alt) {
        leg.altitude_code = code(alt, "altitude restriction", 4);
        leg.altitude1_ft = number(alt + 1, "altitude 1");
        leg.altitude2_ft = number(alt + 2, "altitude 2");
        leg.speed_code = code(alt + 3, "speed restriction", 1);
        leg.speed_kt = number(alt + 4, "speed");
    }
    if (flyover) leg.fly_over = code(flyover, "fly-over flag", 1) == 1;
    if (rnp && rnp < f.size()) {
        // A blank RNP field means "procedure default"; anything else must be a
        // positive number (a malformed value is never silently widened).
        const std::string field(trim(f[rnp]));
        double v = 0;
        if (!field.empty()) {
            if (to_double(field, v) && v > 0) {
                leg.rnp_nm = v;
            } else {
                leg.problems.push_back("malformed RNP '" + field + "'");
            }
        }
    }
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
            Fix nf{std::string(f[0]), *pos, str(f, 9), FixKind::Navaid};
            nf.vor = str(f, 3) == "1";
            nf.declination_deg = num(f, 12);
            db.fixes_.push_back(std::move(nf));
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
                Airway a;
                a.ident = std::string(f[1]);
                a.declared_count = inum(f, 2);
                db.airways_.push_back(std::move(a));
            } else if (f[0] == "S" && !db.airways_.empty()) {
                Airway& awy = db.airways_.back();
                const auto a = latlon(f, 2);
                const auto b = latlon(f, 5);
                if (f.size() < 10 || !a || !b || f[1].empty() || f[4].empty()) {
                    awy.problems.push_back("malformed segment record");
                    return;
                }
                awy.segments.push_back({str(f, 1), *a, str(f, 4), *b, num(f, 9)});
            }
        });
        // A block is usable only if it is complete and its rows connect end to end.
        for (Airway& a : db.airways_) {
            if (static_cast<int>(a.segments.size()) != a.declared_count) {
                a.problems.push_back("declares " + std::to_string(a.declared_count) + " segments, found " +
                                     std::to_string(a.segments.size()));
            }
            for (std::size_t k = 1; k < a.segments.size(); ++k) {
                const AirwaySegment& p = a.segments[k - 1];
                const AirwaySegment& q = a.segments[k];
                if (p.to != q.from || geo::inverse(p.to_position, q.from_position).distance > 50.0) {
                    a.problems.push_back("rows " + std::to_string(k) + "-" + std::to_string(k + 1) + " do not connect (" +
                                         p.to + " / " + q.from + ")");
                }
            }
        }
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

const Fix* Database::navaid(std::string_view ident, geo::LatLon near) const {
    const Fix* best = nullptr;
    double best_d = 0;
    for (const Fix* fx : fixes(ident)) {
        if (fx->kind != FixKind::Navaid) continue;
        const double d = geo::inverse(near, fx->position).distance;
        if (!best || d < best_d) {
            best = fx;
            best_d = d;
        }
    }
    // A VOR with the same identifier co-located (within 1 NM) with a closer DME
    // or NDB record is the station whose declination the radials use.
    if (best && !best->vor) {
        for (const Fix* fx : fixes(ident)) {
            if (fx->kind == FixKind::Navaid && fx->vor && geo::inverse(fx->position, best->position).distance <= 1852.0) {
                return fx;
            }
        }
    }
    return best;
}

const Fix* Database::nearest_vor(geo::LatLon near) const {
    // Equirectangular screening, then the geodesic distance of the closest few.
    const Fix* best = nullptr;
    double best_d = kInf;
    const double c = std::cos(near.lat_deg * units::deg);
    for (const Fix& fx : fixes_) {
        if (fx.kind != FixKind::Navaid || !fx.vor) continue;
        const double dlat = fx.position.lat_deg - near.lat_deg;
        const double dlon = geo::wrap180(fx.position.lon_deg - near.lon_deg) * c;
        const double d2 = dlat * dlat + dlon * dlon;
        if (d2 < best_d) {
            best_d = d2;
            best = &fx;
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
            // FINAL header field 10: the vertical path / glidepath angle (3.0), 0 when none.
            if (p.kind == ProcKind::Final) p.vertical_angle_deg = std::abs(num(f, 10));
            ap.procedures.push_back(std::move(p));
            current = &ap.procedures.back();
            return;
        }
        const LegType type = parse_leg_type(kind);
        const std::string where = std::string(icao) + ":" + std::to_string(number);
        if (type == LegType::Unknown) {
            // Inside a block an unknown record could be a terminator we do not
            // understand: the whole procedure becomes unusable rather than being
            // silently connected across it.
            if (current) current->problems.push_back("line " + std::to_string(number) + ": unknown record type '" +
                                                     std::string(kind) + "'");
            else diags.warning("airac.record", "unknown record type '" + std::string(kind) + "'", where);
            return;
        }
        if (!current) {
            diags.warning("airac.record", "leg outside a procedure block", where);
            return;
        }
        ProcLeg leg = parse_leg(type, f, number);
        for (const std::string& p : leg.problems) current->problems.push_back("line " + std::to_string(number) + ": " + p);
        current->legs.push_back(std::move(leg));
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

std::vector<AltitudeWindow> altitude_windows_from_code(int code, double alt1_ft, double alt2_ft,
                                                       double transition_altitude_ft, double qnh, Diagnostics& diags,
                                                       const std::string& where) {
    // Each bound takes the datum of its own value: a flight level at or above
    // the transition altitude, a QNH altitude below it.
    auto make = [&](double ft) {
        AltitudeWindow w;
        const bool fl = ft >= transition_altitude_ft;
        w.datum = fl ? AltitudeDatum::PressureAltitude : AltitudeDatum::Qnh;
        w.altimeter_setting = fl ? phys::p0 : qnh;
        return w;
    };
    auto label = [&](double ft) {
        if (ft >= transition_altitude_ft) {
            std::ostringstream os;
            os << "FL" << static_cast<long>(std::lround(ft / 100.0));
            return os.str();
        }
        return fmt_ft(ft);
    };
    std::vector<AltitudeWindow> out;
    switch (code) {
        case 0: break;
        case 1: {  // AT: the box collapses to the published value, met within +/-100 ft
            AltitudeWindow w = make(alt1_ft);
            w.lower = alt1_ft * units::ft;
            w.upper = alt1_ft * units::ft;
            w.tolerance = 100.0 * units::ft;
            w.published = "at " + label(alt1_ft) + " (+/-100 ft tolerance)";
            out.push_back(w);
            break;
        }
        case 2: {
            AltitudeWindow w = make(alt1_ft);
            w.lower = alt1_ft * units::ft;
            w.published = "at or above " + label(alt1_ft);
            out.push_back(w);
            break;
        }
        case 3: {
            AltitudeWindow w = make(alt1_ft);
            w.upper = alt1_ft * units::ft;
            w.published = "at or below " + label(alt1_ft);
            out.push_back(w);
            break;
        }
        case 4: {
            const std::string text = "between " + label(alt2_ft) + " and " + label(alt1_ft);
            AltitudeWindow lo = make(alt2_ft), hi = make(alt1_ft);
            if (lo.datum == hi.datum) {
                lo.lower = alt2_ft * units::ft;
                lo.upper = alt1_ft * units::ft;
                lo.published = text;
                out.push_back(lo);
            } else {  // bounds straddle the transition altitude: one check per datum
                lo.lower = alt2_ft * units::ft;
                lo.published = text + " (lower bound, QNH)";
                hi.upper = alt1_ft * units::ft;
                hi.published = text + " (upper bound, FL)";
                out.push_back(lo);
                out.push_back(hi);
            }
            break;
        }
        default:
            diags.error("airac.altitude_code", "unknown altitude restriction code " + std::to_string(code), where);
            break;
    }
    return out;
}

namespace {

struct Builder {
    const Database& db;
    const RouteRequest& req;
    Diagnostics& diags;
    FlightPlan plan;
    double persist_speed_kt = 1e9;   // most restrictive speed limit so far (persists until the gate)
    double altitude_estimate_ft = 20000.0;
    bool departing = false;
    bool approaching = false;
    double departure_elevation_ft = 0.0;

    // Design ground speed for a procedure turn at this leg's fix.
    double procedure_design_speed(const ProcLeg& pl) {
        if (pl.altitude_code != 0) altitude_estimate_ft = pl.altitude_code == 4 ? pl.altitude2_ft : pl.altitude1_ft;
        if (pl.speed_code == 1 && pl.speed_kt > 0) persist_speed_kt = std::min(persist_speed_kt, pl.speed_kt);
        double base = altitude_estimate_ft > 10000.0 ? 300.0 : 250.0;
        // Initial climb on a departure: below 3,000 ft above the field an FMS
        // predicts the clean-up speed, not the 250 kt limit.
        if (departing && altitude_estimate_ft < departure_elevation_ft + 3000.0) base = 210.0;
        // Approach transitions and finals (reversals, DME arcs, intercepts) are
        // flown at initial-approach speeds.
        if (approaching && altitude_estimate_ft <= 10000.0) base = 210.0;
        const double ias_kt = std::min(base, persist_speed_kt);
        const double tas_kt = ias_kt * (1.0 + 0.02 * altitude_estimate_ft / 1000.0);
        return (tas_kt + req.terminal_wind_margin_kt) * units::kt;
    }

    // The last known position: the last leg's fix (FA/FC/FD/FM: their start fix);
    // conditional legs (CA, VI, VM, ...) have none.
    geo::LatLon last_position() const {
        for (auto it = plan.legs.rbegin(); it != plan.legs.rend(); ++it) {
            if (ends_at_fix(it->type) || starts_at_fix(it->type)) return it->fix;
        }
        return departure_ref;
    }
    const std::string& last_ident() const { return plan.legs.back().fix_ident; }
    // The plan currently ends at a fix (not at a conditional termination).
    bool ends_at_a_fix() const { return !plan.legs.empty() && ends_at_fix(plan.legs.back().type); }

    geo::LatLon departure_ref{};
    std::unordered_map<std::string, double> airport_variation_cache{};

    // Variation of the VOR nearest the airport (the default for legs that name no VOR).
    double airport_variation(const std::string& icao) {
        if (const auto it = airport_variation_cache.find(icao); it != airport_variation_cache.end()) return it->second;
        double var = 0.0;
        if (const Airport* ap = db.airport(icao)) {
            if (const Fix* v = db.nearest_vor(ap->reference)) {
                var = v->declination_deg;
                const double dist = geo::inverse(v->position, ap->reference).distance;
                if (dist > 100.0 * units::nm) {
                    std::ostringstream os;
                    os << "the VOR nearest " << icao << " (" << v->ident << ") is " << std::lround(dist / units::nm)
                       << " NM away; its declination " << var
                       << " deg is used for courses that name no VOR (set magnetic_variation to override)";
                    diags.warning("airac.magnetic_variation", os.str(), icao);
                }
            } else {
                diags.warning("airac.magnetic_variation",
                              "no VOR in the database: magnetic courses at " + icao + " are taken as true", icao);
            }
        }
        airport_variation_cache[icao] = var;
        return var;
    }

    // Course, heading, radial, DME and arc data of a procedure leg, in true
    // degrees: magnetic + variation (the request override, the recommended
    // VOR's station declination, else the VOR nearest the airport).
    void fill_path(const AirportProcedures& ap, const ProcLeg& pl, PlanLeg& leg) {
        LegPathSpec& ps = leg.path;
        const Fix* nav = nullptr;
        if (!pl.navaid.empty() && pl.type != LegType::RF) {
            geo::LatLon near = pl.position.value_or(last_position());
            if (const Airport* a = db.airport(ap.icao); a && !pl.position) near = a->reference;
            nav = db.navaid(pl.navaid, near);
            if (nav && geo::inverse(nav->position, near).distance > 300.0 * units::nm) nav = nullptr;
            ps.navaid_ident = pl.navaid;
            if (nav) ps.navaid = nav->position;
        }
        const double var = req.magnetic_variation_deg ? *req.magnetic_variation_deg
                           : nav && nav->vor          ? nav->declination_deg
                                                      : airport_variation(ap.icao);
        ps.magnetic_variation_deg = var;
        auto to_true = [&](double mag) { return geo::wrap360(mag + var); };
        switch (pl.type) {
            case LegType::CF: case LegType::FA: case LegType::FC: case LegType::FD: case LegType::FM: case LegType::CD:
            case LegType::VD: case LegType::CA: case LegType::VA: case LegType::CI: case LegType::VI: case LegType::CR:
            case LegType::VR: case LegType::VM: case LegType::PI:
                ps.course_deg = to_true(pl.course_deg);
                ps.published_course_deg = pl.course_deg;
                break;
            default: break;
        }
        switch (pl.type) {
            case LegType::FC: ps.leg_distance = pl.distance_nm * units::nm; break;
            case LegType::FD: case LegType::CD: case LegType::VD: ps.dme_distance = pl.distance_nm * units::nm; break;
            case LegType::CR: case LegType::VR: ps.radial_deg = to_true(pl.theta_deg); break;
            case LegType::AF:
                ps.radial_deg = to_true(pl.boundary_deg);
                if (pl.rho_nm > 0) ps.dme_distance = pl.rho_nm * units::nm;
                break;
            case LegType::PI:
                ps.pt_course_deg = to_true(pl.theta_deg);
                if (pl.rho_nm > 0) ps.pt_limit = pl.rho_nm * units::nm;
                if (pl.distance_nm > 0) ps.leg_distance = pl.distance_nm * units::nm;
                break;
            default: break;
        }
    }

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
        std::string blocked;
        for (const Airway* a : db.airways(awy)) {
            const auto& s = a->segments;
            const auto n = static_cast<long>(s.size());
            auto near_here = [&](geo::LatLon p) { return geo::inverse(p, here).distance < 5000.0; };
            if (!a->problems.empty()) {  // incomplete or disconnected block: never used
                blocked = a->problems.front();
                continue;
            }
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
            // Reverse direction: blocks are published per direction, so only on request.
            if (!req.allow_airway_reversal) continue;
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
        std::string msg = "airway " + awy + " does not connect " + from + " to " + target + " in its published direction";
        if (!blocked.empty()) msg += " (a matching block is unusable: " + blocked + ")";
        diags.error("airac.airway", msg, awy);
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
        const bool after_departure = !plan.legs.empty();
        if (after_departure) ref = last_position();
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
        if (!after_departure) {
            add_fix_leg(LegType::IF, first->ident, first->position, "ROUTE " + first->ident, "route", req.rnp_enroute_nm);
        } else if (!ends_at_a_fix() || geo::inverse(first->position, last_position()).distance >= 20.0) {
            // The route joins the departure at the SID's last fix (nothing to add),
            // direct from it (a warning), or after a conditional end (the compiler joins).
            const bool from_fix = ends_at_a_fix();
            const std::string from = from_fix ? last_ident() : std::string();
            add_fix_leg(LegType::IF, first->ident, first->position, "ROUTE " + first->ident, "route", req.rnp_enroute_nm);
            if (from_fix) {
                diags.warning("airac.join", "route start " + first->ident + " is not the departure's last fix " + from +
                                                "; joined direct",
                              "ROUTE " + first->ident);
                plan.legs.back().type = LegType::TF;
            }
        }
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

    bool append_procedure(const AirportProcedures& ap, const Procedure& p, const std::string& label, double rnp_nm,
                          bool stop_at_map = false) {
        if (!p.problems.empty()) {
            std::string msg = label + " cannot be used: " + p.problems.front();
            if (p.problems.size() > 1) msg += " (and " + std::to_string(p.problems.size() - 1) + " more)";
            diags.error("airac.procedure_invalid", msg, label);
            return false;
        }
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
            // The record's own RNP, when present, defines the containment half-width.
            leg.corridor_half_width = (pl.rnp_nm > 0 ? pl.rnp_nm : rnp_nm) * units::nm;
            leg.design_ground_speed = procedure_design_speed(pl);
            if (pl.position) leg.fix = *pl.position;
            fill_path(ap, pl, leg);
            if (pl.type == LegType::RF) {
                leg.arc_center_ident = pl.navaid;
                if (pl.arc_radius_nm > 0) leg.arc_radius = pl.arc_radius_nm * units::nm;
                if (const auto it = ap.terminal_points.find(pl.navaid); it != ap.terminal_points.end()) {
                    leg.arc_center = it->second;
                } else if (const Fix* c = db.nearest_fix(pl.navaid, leg.fix)) {
                    if (geo::inverse(c->position, leg.fix).distance < 50 * units::nm) leg.arc_center = c->position;
                }
            }
            for (const AltitudeWindow& w :
                 altitude_windows_from_code(pl.altitude_code, pl.altitude1_ft, pl.altitude2_ft,
                                            req.transition_altitude_ft, req.qnh, diags, leg.id)) {
                if (!add_altitude_window(leg, w, diags)) return false;
            }
            if (pl.speed_code == 1) {
                SpeedWindow sw;
                sw.upper = pl.speed_kt * units::kt;
                sw.basis = airdata::SpeedBasis::IAS;
                sw.published = "at or below " + std::to_string(static_cast<int>(pl.speed_kt)) + " kt IAS";
                if (!add_speed_window(leg, sw, diags)) return false;
            }
            if (pl.type == LegType::HM || pl.type == LegType::HA || pl.type == LegType::HF) {
                HoldSpec h;
                // Magnetic in the source: true = magnetic + variation (fill_path).
                h.inbound_course_deg = geo::wrap360(pl.course_deg + leg.path.magnetic_variation_deg);
                h.turn = pl.turn == TurnDirection::None ? TurnDirection::Right : pl.turn;
                if (pl.distance_nm > 0) h.leg_distance = pl.distance_nm * units::nm;
                h.exit = pl.type == LegType::HA ? HoldSpec::Exit::Altitude : HoldSpec::Exit::Laps;
                h.laps = pl.type == LegType::HM ? std::max(1, req.hold_laps) : 1;
                leg.hold = h;
            }
            // Join: a procedure starting with IF at the current fix continues the
            // plan; every restriction of both is kept (intersected or checked separately).
            if (ends_at_a_fix() && leg.type == LegType::IF && pl.position &&
                geo::inverse(*pl.position, last_position()).distance < 20.0) {
                if (!merge_restrictions(plan.legs.back(), leg, diags)) return false;
                continue;
            }
            if (ends_at_a_fix() && leg.type == LegType::IF && pl.position) {
                // Procedure entry away from the current fix: join with a direct TF.
                diags.warning("airac.join", "direct to procedure entry " + pl.ident + " from " + last_ident(), leg.id);
                leg.type = LegType::TF;
            }
            // After a conditional termination (an intercept, vectors) an IF stays
            // an IF: the route compiler joins it direct.
            if (plan.legs.empty()) leg.type = LegType::IF;
            plan.legs.push_back(std::move(leg));
            if (stop_at_map && pl.fix_role == 3) {
                if (index < static_cast<int>(p.legs.size())) {
                    diags.info("airac.missed_approach", label + " ends at its missed-approach point " + pl.ident +
                                                            " (the missed approach is not requested)",
                               label);
                }
                break;
            }
        }
        return true;
    }

    // Departure end of the runway: the opposite threshold when it is listed,
    // else the threshold plus the runway length on the runway course.
    bool departure() {
        if (req.departure_airport.empty()) {
            if (!req.sid.empty()) {
                diags.error("airac.sid", "SID " + req.sid + " needs a departure airport and runway", req.sid);
                return false;
            }
            return true;
        }
        const Airport* ap = db.airport(req.departure_airport);
        if (!ap) {
            diags.error("airac.departure", "unknown departure airport " + req.departure_airport, req.departure_airport);
            return false;
        }
        departure_ref = ap->reference;
        const Runway* rw = nullptr;
        for (const Runway& r : ap->runways) {
            if (runway_matches(r.ident, req.departure_runway) || runway_matches(req.departure_runway, r.ident)) rw = &r;
        }
        if (!rw) {
            diags.error("airac.departure", "runway " + req.departure_runway + " not found at " + req.departure_airport,
                        req.departure_airport);
            return false;
        }
        std::string opp;
        if (rw->ident.size() >= 2 && std::isdigit(static_cast<unsigned char>(rw->ident[0]))) {
            const int num = std::atoi(rw->ident.substr(0, 2).c_str());
            const int o = (num + 18 - 1) % 36 + 1;
            opp = (o < 10 ? "0" : "") + std::to_string(o);
            if (rw->ident.size() > 2) {
                const char sfx = rw->ident[2];
                opp += sfx == 'L' ? 'R' : sfx == 'R' ? 'L' : sfx;
            }
        }
        const Runway* other = nullptr;
        for (const Runway& r : ap->runways) {
            if (r.ident == opp) other = &r;
        }
        geo::LatLon der;
        double course = 0;
        if (other && geo::inverse(rw->threshold, other->threshold).distance > 300.0) {
            const geo::InverseResult inv = geo::inverse(rw->threshold, other->threshold);
            der = other->threshold;
            course = inv.azi2_deg;
        } else {
            course = geo::wrap360(rw->heading_deg + req.magnetic_variation_deg.value_or(airport_variation(ap->icao)));
            const geo::DirectResult d = geo::direct(rw->threshold, course, rw->length_ft * units::ft);
            der = d.point;
            course = d.azi2_deg;
        }
        PlanLeg leg;
        leg.type = LegType::IF;
        leg.fix_ident = "DER" + rw->ident;
        leg.fix = der;
        leg.id = "DEP " + ap->icao + " RW" + rw->ident;
        leg.source = "departure";
        leg.corridor_half_width = req.rnp_terminal_nm * units::nm;
        leg.path.course_deg = course;
        leg.fly_over = true;  // airborne over the runway end: the first leg turns from the runway course
        altitude_estimate_ft = other ? other->threshold_elevation_ft : rw->threshold_elevation_ft;
        departure_elevation_ft = altitude_estimate_ft;
        departing = true;
        const ProcLeg none;
        leg.design_ground_speed = procedure_design_speed(none);
        plan.legs.push_back(std::move(leg));
        if (req.sid.empty()) {
            departing = false;
            return true;
        }

        const auto procs = db.load_procedures(ap->icao, diags);
        if (!procs) return false;
        auto find = [&](auto pred) -> const Procedure* {
            for (const auto& p : procs->procedures) {
                if (p.kind == ProcKind::Sid && p.name == req.sid && pred(p)) return &p;
            }
            return nullptr;
        };
        std::vector<const Procedure*> parts;
        if (const Procedure* r = find([&](const Procedure& p) { return runway_matches(p.qualifier, rw->ident); })) {
            parts.push_back(r);
        }
        if (const Procedure* c = find([](const Procedure& p) { return p.qualifier == "ALL"; })) parts.push_back(c);
        if (parts.empty()) {
            diags.error("airac.sid", "SID " + req.sid + " not found for runway " + rw->ident, req.sid);
            return false;
        }
        if (!req.sid_transition.empty()) {
            const Procedure* t = find([&](const Procedure& p) { return p.qualifier == req.sid_transition; });
            if (!t) {
                diags.error("airac.sid", "SID " + req.sid + " has no transition " + req.sid_transition, req.sid);
                return false;
            }
            parts.push_back(t);
        }
        for (const Procedure* p : parts) {
            if (!append_procedure(*procs, *p, "SID " + req.sid + "[" + p->qualifier + "]", req.rnp_terminal_nm)) {
                return false;
            }
        }
        departing = false;
        return true;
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
                if (!append_procedure(*ap, *p, "STAR " + req.star + "[" + p->qualifier + "]", req.rnp_terminal_nm)) {
                    return false;
                }
            }
        }
        if (!req.approach.empty()) {
            // Exactly one record must match name, runway (when requested) and transition.
            auto pick = [&](ProcKind kind, const std::string& transition, const char* what) -> const Procedure* {
                std::vector<const Procedure*> found;
                for (const auto& p : ap->procedures) {
                    if (p.kind != kind || p.name != req.approach) continue;
                    if (!req.runway.empty() && !runway_matches(p.qualifier, req.runway)) continue;
                    if (kind == ProcKind::ApproachTransition && p.transition != transition) continue;
                    found.push_back(&p);
                }
                if (found.empty()) {
                    diags.error("airac.approach", std::string(what) + " for " + req.approach +
                                                      (transition.empty() ? "" : "." + transition) + " runway " +
                                                      req.runway + " not found",
                                req.approach);
                    return nullptr;
                }
                if (found.size() > 1) {
                    diags.error("airac.approach", std::string(what) + " for " + req.approach + " is ambiguous (" +
                                                      std::to_string(found.size()) + " records); specify the runway",
                                req.approach);
                    return nullptr;
                }
                return found.front();
            };
            const Procedure* t = nullptr;
            if (!req.approach_transition.empty()) {
                t = pick(ProcKind::ApproachTransition, req.approach_transition, "approach transition");
                if (!t) return false;
            }
            const Procedure* fin = pick(ProcKind::Final, "", "final approach");
            if (!fin) return false;
            const bool joined_by_name =
                t && !t->legs.empty() && !fin->legs.empty() && t->legs.back().ident == fin->legs.front().ident;
            const bool joined_in_space = joined_by_name && t->legs.back().position && fin->legs.front().position &&
                                         geo::inverse(*t->legs.back().position, *fin->legs.front().position).distance <
                                             50.0;
            // A transition ending with an intercept or procedure turn (CI, VI, PI)
            // has no fix of its own: it joins the final's course (route compiler).
            const bool ends_conditionally = t && !t->legs.empty() && !ends_at_fix(t->legs.back().type);
            if (t && !t->legs.empty() && !fin->legs.empty() && !ends_conditionally &&
                !(joined_by_name && joined_in_space)) {
                diags.error("airac.approach", "approach transition " + req.approach_transition + " ends at " +
                                                  t->legs.back().ident + " but the final starts at " +
                                                  fin->legs.front().ident,
                            req.approach);
                return false;
            }
            approaching = true;
            if (t && !append_procedure(*ap, *t, "APPTR " + req.approach + "." + req.approach_transition,
                                       req.rnp_terminal_nm)) {
                return false;
            }
            if (!append_procedure(*ap, *fin, "FINAL " + req.approach, req.rnp_approach_nm, !req.missed_approach)) {
                return false;
            }
            tag_vertical_angle(*fin, "FINAL " + req.approach);
        }
        return true;
    }

    // The final approach's vertical path angle goes on the leg that ends at the
    // runway threshold (the MAPt of the FINAL block): the published VPA of the
    // FINAL record, else the runway's glidepath (Airports.txt R record).
    void tag_vertical_angle(const Procedure& fin, const std::string& label) {
        double deg = fin.vertical_angle_deg;
        if (!(deg > 0)) {
            if (const Airport* a = db.airport(req.arrival_airport)) {
                for (const Runway& r : a->runways) {
                    if (runway_matches(fin.qualifier, r.ident) || r.ident == req.runway) {
                        deg = r.glidepath_deg;
                        break;
                    }
                }
            }
        }
        if (!(deg > 0) || deg > 10.0) return;
        for (PlanLeg& leg : plan.legs) {
            if (leg.source == label && leg.fix_ident.rfind("RW", 0) == 0) {
                leg.vertical_angle = deg * units::deg;
                break;
            }
        }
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
    b.plan.id = (request.sid.empty() ? "" : request.sid + " ") + request.route +
                (request.star.empty() ? "" : " " + request.star) +
                (request.approach.empty() ? "" : " " + request.approach);
    if (!b.departure() || !b.enroute() || !b.procedures() || !b.truncate_at_gate()) return std::nullopt;
    if (b.plan.legs.size() < 2) {
        diags.error("airac.route", "route resolves to fewer than two fixes", b.plan.id);
        return std::nullopt;
    }
    return b.plan;
}

}  // namespace strangetide::airac
