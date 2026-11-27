#include "strangetide/friendly.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

#include "strangetide/simulator.hpp"
#include "strangetide/units.hpp"

namespace strangetide::friendly {

namespace {

std::string upper(std::string_view s) {
    std::string out(s);
    for (char& c : out) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    // Normalize the degree sign and typographic minus/primes.
    std::string clean;
    for (std::size_t i = 0; i < out.size(); ++i) {
        const auto uc = static_cast<unsigned char>(out[i]);
        if (uc == 0xC2 && i + 1 < out.size() && static_cast<unsigned char>(out[i + 1]) == 0xB0) {  // °
            clean += ' ';
            ++i;
        } else if (uc == 0xC2 && i + 1 < out.size() && static_cast<unsigned char>(out[i + 1]) == 0xB1) {  // ±
            clean += " +/- ";
            ++i;
        } else if (uc >= 0x80) {
            clean += ' ';
        } else if (out[i] == '\'' || out[i] == '"') {
            clean += ' ';
        } else {
            clean += out[i];
        }
    }
    return clean;
}

std::string trim(std::string s) {
    const auto b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return {};
    const auto e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

// Leading number of s (after optional spaces); rest receives the remainder.
bool leading_number(const std::string& s, double& v, std::string& rest) {
    const char* begin = s.c_str();
    char* end = nullptr;
    v = std::strtod(begin, &end);
    if (end == begin) return false;
    rest = trim(std::string(end));
    return std::isfinite(v);
}

bool has_word(const std::string& rest, std::string_view w) { return rest.find(std::string(w)) != std::string::npos; }

void fail(Diagnostics& d, const char* code, std::string_view text, std::string_view what, std::string_view where) {
    d.error(code, "cannot read " + std::string(what) + " from '" + std::string(text) + "'", std::string(where));
}

}  // namespace

std::optional<Altitude> parse_altitude(std::string_view text, Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    Altitude a;
    if (s.rfind("FL", 0) == 0) {
        double v = 0;
        std::string rest;
        if (!leading_number(trim(s.substr(2)), v, rest) || !rest.empty()) {
            fail(d, "friendly.altitude", text, "a flight level", where);
            return std::nullopt;
        }
        a.value = v * 100.0 * units::ft;
        a.datum = AltitudeDatum::PressureAltitude;
        a.datum_explicit = true;
        return a;
    }
    double v = 0;
    std::string rest;
    if (!leading_number(s, v, rest)) {
        fail(d, "friendly.altitude", text, "an altitude", where);
        return std::nullopt;
    }
    double scale = units::ft;  // feet unless metres are stated
    if (rest.rfind("M", 0) == 0 && rest.rfind("MSL", 0) != 0) {
        scale = 1.0;
        rest = trim(rest.substr(1));
    } else if (rest.rfind("FT", 0) == 0) {
        rest = trim(rest.substr(2));
    }
    a.value = v * scale;
    if (rest.empty()) return a;
    if (rest == "QNH" || rest == "ALT") {
        a.datum = AltitudeDatum::Qnh;
    } else if (rest == "MSL" || rest == "AMSL") {
        a.datum = AltitudeDatum::Msl;
    } else if (rest == "HAE" || rest == "ELL" || rest == "WGS84") {
        a.datum = AltitudeDatum::Ellipsoidal;
    } else if (rest == "PA" || rest == "STD") {
        a.datum = AltitudeDatum::PressureAltitude;
    } else {
        fail(d, "friendly.altitude", text, "an altitude datum (QNH, MSL, HAE, STD)", where);
        return std::nullopt;
    }
    a.datum_explicit = true;
    return a;
}

std::optional<Speed> parse_speed(std::string_view text, Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    Speed sp;
    if (s.rfind("MACH", 0) == 0) s = "M" + trim(s.substr(4));
    if (!s.empty() && s[0] == 'M') {
        double v = 0;
        std::string rest;
        std::string num = trim(s.substr(1));
        if (!num.empty() && num[0] == '.') num = "0" + num;
        if (!leading_number(num, v, rest) || !rest.empty() || v <= 0 || v > 5) {
            fail(d, "friendly.speed", text, "a Mach number", where);
            return std::nullopt;
        }
        sp.value = v;
        sp.basis = airdata::SpeedBasis::Mach;
        return sp;
    }
    if (!s.empty() && s[0] == '.') s = "0" + s;
    double v = 0;
    std::string rest;
    if (!leading_number(s, v, rest)) {
        fail(d, "friendly.speed", text, "a speed", where);
        return std::nullopt;
    }
    if (rest.empty() && v > 0 && v < 2.0) {  // bare ".78" / "0.78"
        sp.value = v;
        sp.basis = airdata::SpeedBasis::Mach;
        return sp;
    }
    double scale = units::kt;
    sp.basis = airdata::SpeedBasis::IAS;
    auto basis_word = [&](const std::string& r) {
        if (has_word(r, "CAS")) return airdata::SpeedBasis::CAS;
        if (has_word(r, "TAS")) return airdata::SpeedBasis::TAS;
        if (has_word(r, "EAS")) return airdata::SpeedBasis::EAS;
        if (has_word(r, "GS")) return airdata::SpeedBasis::GroundSpeed;
        return airdata::SpeedBasis::IAS;
    };
    if (rest.empty() || rest.rfind("KT", 0) == 0 || rest.rfind("KN", 0) == 0) {
        sp.basis = basis_word(rest);
    } else if (rest.rfind("KIAS", 0) == 0) {
        sp.basis = airdata::SpeedBasis::IAS;
    } else if (rest.rfind("KCAS", 0) == 0) {
        sp.basis = airdata::SpeedBasis::CAS;
    } else if (rest.rfind("KTAS", 0) == 0) {
        sp.basis = airdata::SpeedBasis::TAS;
    } else if (rest.rfind("KEAS", 0) == 0) {
        sp.basis = airdata::SpeedBasis::EAS;
    } else if (rest.rfind("KGS", 0) == 0) {
        sp.basis = airdata::SpeedBasis::GroundSpeed;
    } else if (rest.rfind("M/S", 0) == 0) {
        scale = 1.0;
        sp.basis = basis_word(rest.substr(3));
    } else if (rest.rfind("KM/H", 0) == 0) {
        scale = 1000.0 / 3600.0;
        sp.basis = basis_word(rest.substr(4));
    } else {
        fail(d, "friendly.speed", text, "a speed unit (kt, KCAS, KTAS, m/s, km/h, M)", where);
        return std::nullopt;
    }
    sp.value = v * scale;
    return sp;
}

std::optional<double> parse_vertical_speed(std::string_view text, Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    double v = 0;
    std::string rest;
    if (!leading_number(s, v, rest)) {
        fail(d, "friendly.vertical_speed", text, "a vertical speed", where);
        return std::nullopt;
    }
    if (rest.empty() || rest == "FPM" || rest == "FT/MIN") return v * units::fpm;
    if (rest == "M/S") return v;
    fail(d, "friendly.vertical_speed", text, "a vertical speed unit (fpm, ft/min, m/s)", where);
    return std::nullopt;
}

namespace {

// One coordinate (lat when is_lat) from a token with its hemisphere letter removed.
std::optional<double> coordinate(std::string body, bool is_lat) {
    body = trim(body);
    if (body.empty()) return std::nullopt;
    std::vector<double> parts;
    std::string cur;
    for (char c : body + " ") {
        if (c == ' ' || c == ':') {
            if (!cur.empty()) {
                char* end = nullptr;
                const double v = std::strtod(cur.c_str(), &end);
                if (*end != '\0') return std::nullopt;
                parts.push_back(v);
                cur.clear();
            }
        } else {
            cur += c;
        }
    }
    if (parts.empty()) return std::nullopt;
    if (parts.size() > 1) {  // "10 49.10" or "10 49 06"
        double v = parts[0] + parts[1] / 60.0 + (parts.size() > 2 ? parts[2] / 3600.0 : 0.0);
        return v;
    }
    // A single number: decide by its integer digits.
    const std::string tok = trim(body);
    const auto dot = tok.find('.');
    const std::size_t int_digits = dot == std::string::npos ? tok.size() : dot;
    const std::size_t deg_digits = is_lat ? 2 : 3;
    const double v = parts[0];
    if (int_digits <= deg_digits) return v;                // decimal degrees
    if (int_digits == deg_digits + 2) {                     // DDMM(.m)
        const double deg = std::floor(v / 100.0);
        return deg + (v - deg * 100.0) / 60.0;
    }
    if (int_digits == deg_digits + 4) {                     // DDMMSS(.s)
        const double deg = std::floor(v / 10000.0);
        const double mins = std::floor((v - deg * 10000.0) / 100.0);
        return deg + mins / 60.0 + (v - deg * 10000.0 - mins * 100.0) / 3600.0;
    }
    return std::nullopt;
}

}  // namespace

std::optional<geo::LatLon> parse_position(std::string_view text, Diagnostics& d, std::string_view where) {
    const std::string s = trim(upper(text));
    // Hemisphere letters split the string into a latitude and a longitude part.
    std::vector<std::size_t> hemis;
    for (std::size_t i = 0; i < s.size(); ++i) {
        if (s[i] == 'N' || s[i] == 'S' || s[i] == 'E' || s[i] == 'W') hemis.push_back(i);
    }
    geo::LatLon p;
    if (hemis.size() == 2) {
        // Letters either prefix ("N10.5 E106.6") or suffix ("10.5N 106.6E", "104906N1063902E").
        const bool prefix = hemis[0] == 0;
        std::string lat_body, lon_body;
        char lat_h = s[hemis[0]], lon_h = s[hemis[1]];
        if (prefix) {
            lat_body = s.substr(1, hemis[1] - 1);
            lon_body = s.substr(hemis[1] + 1);
        } else {
            lat_body = s.substr(0, hemis[0]);
            lon_body = s.substr(hemis[0] + 1, hemis[1] - hemis[0] - 1);
        }
        for (char& c : lat_body) if (c == ',') c = ' ';
        for (char& c : lon_body) if (c == ',') c = ' ';
        if (lat_h == 'E' || lat_h == 'W') {
            std::swap(lat_body, lon_body);
            std::swap(lat_h, lon_h);
        }
        const auto lat = coordinate(lat_body, true);
        const auto lon = coordinate(lon_body, false);
        if (!lat || !lon || (lat_h != 'N' && lat_h != 'S') || (lon_h != 'E' && lon_h != 'W')) {
            fail(d, "friendly.position", text, "a position", where);
            return std::nullopt;
        }
        p.lat_deg = lat_h == 'S' ? -*lat : *lat;
        p.lon_deg = lon_h == 'W' ? -*lon : *lon;
    } else if (hemis.empty()) {
        std::string t = s;
        for (char& c : t) if (c == ',' || c == ';') c = ' ';
        double a = 0, b = 0;
        std::string rest, rest2;
        if (!leading_number(t, a, rest) || !leading_number(rest, b, rest2) || !rest2.empty()) {
            fail(d, "friendly.position", text, "a 'lat, lon' position", where);
            return std::nullopt;
        }
        p.lat_deg = a;
        p.lon_deg = b;
    } else {
        fail(d, "friendly.position", text, "a position", where);
        return std::nullopt;
    }
    if (std::abs(p.lat_deg) > 90.0 || std::abs(p.lon_deg) > 180.0) {
        fail(d, "friendly.position", text, "a position within +/-90, +/-180 deg", where);
        return std::nullopt;
    }
    return p;
}

std::optional<double> parse_duration(std::string_view text, Diagnostics& d, std::string_view where) {
    const std::string s = trim(upper(text));
    if (const auto colon = s.find(':'); colon != std::string::npos) {  // m:ss
        double m = 0, sec = 0;
        std::string r1, r2;
        if (leading_number(s.substr(0, colon), m, r1) && leading_number(s.substr(colon + 1), sec, r2) && r1.empty() &&
            r2.empty()) {
            return m * 60.0 + sec;
        }
        fail(d, "friendly.duration", text, "a duration", where);
        return std::nullopt;
    }
    double v = 0;
    std::string rest;
    if (!leading_number(s, v, rest)) {
        fail(d, "friendly.duration", text, "a duration", where);
        return std::nullopt;
    }
    if (rest.empty() || rest == "S" || rest == "SEC") return v;
    if (rest == "MIN" || rest == "M") return v * 60.0;
    if (rest == "H" || rest == "HR") return v * 3600.0;
    fail(d, "friendly.duration", text, "a duration unit (s, min, h)", where);
    return std::nullopt;
}

std::optional<double> parse_angle_deg(std::string_view text, Diagnostics& d, std::string_view where) {
    const std::string s = trim(upper(text));
    double v = 0;
    std::string rest;
    if (!leading_number(s, v, rest) || !(rest.empty() || rest == "DEG" || rest == "T" || rest == "DEG T")) {
        fail(d, "friendly.angle", text, "an angle in degrees", where);
        return std::nullopt;
    }
    return v;
}

std::optional<double> parse_time(std::string_view text, double epoch_unix, Diagnostics& d, std::string_view where) {
    const std::string s = trim(upper(text));
    if (s.size() >= 20 && s[4] == '-') {
        const double t = parse_utc(s);
        if (!std::isnan(t)) return t;
    }
    int h = 0, m = 0;
    double sec = 0;
    std::string body = s;
    if (!body.empty() && body.back() == 'Z') body.pop_back();
    const auto c1 = body.find(':');
    if (c1 != std::string::npos) {
        // Strict fields: digits for hours and minutes, a number for seconds.
        auto digits = [](const std::string& f) {
            return !f.empty() && f.size() <= 2 && f.find_first_not_of("0123456789") == std::string::npos;
        };
        const auto c2 = body.find(':', c1 + 1);
        const std::string hf = trim(body.substr(0, c1));
        const std::string mf = trim(body.substr(c1 + 1, c2 == std::string::npos ? std::string::npos : c2 - c1 - 1));
        bool ok = digits(hf) && digits(mf);
        if (ok) {
            h = std::stoi(hf);
            m = std::stoi(mf);
        }
        if (ok && c2 != std::string::npos) {
            std::string rest;
            ok = leading_number(trim(body.substr(c2 + 1)), sec, rest) && rest.empty();
        }
        if (ok && h >= 0 && h < 24 && m >= 0 && m < 60 && sec >= 0 && sec < 61) {
            const double midnight = std::floor(epoch_unix / 86400.0) * 86400.0;
            return midnight + h * 3600.0 + m * 60.0 + sec;
        }
    }
    fail(d, "friendly.time", text, "a time (HH:MM[:SS]Z or ISO 8601)", where);
    return std::nullopt;
}

std::optional<double> parse_distance(std::string_view text, Diagnostics& d, std::string_view where) {
    const std::string s = trim(upper(text));
    double v = 0;
    std::string rest;
    if (!leading_number(s, v, rest)) {
        fail(d, "friendly.distance", text, "a distance", where);
        return std::nullopt;
    }
    if (rest == "NM") return v * units::nm;
    if (rest == "KM") return v * 1000.0;
    if (rest == "M") return v;
    if (rest == "FT") return v * units::ft;
    fail(d, "friendly.distance", text, "a distance unit (NM, km, m, ft)", where);
    return std::nullopt;
}

std::optional<TurnDirection> parse_turn(std::string_view text, Diagnostics& d, std::string_view where) {
    const std::string s = trim(upper(text));
    if (s == "L" || s == "LEFT") return TurnDirection::Left;
    if (s == "R" || s == "RIGHT") return TurnDirection::Right;
    fail(d, "friendly.turn", text, "a turn direction (L or R)", where);
    return std::nullopt;
}

std::optional<Course> parse_course(std::string_view text, Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    if (s.rfind("R-", 0) == 0) s = trim(s.substr(2));
    else if (s.size() > 1 && s[0] == 'R' && std::isdigit(static_cast<unsigned char>(s[1]))) s = s.substr(1);
    double v = 0;
    std::string rest;
    if (!leading_number(s, v, rest) || v < 0.0 || v > 360.0) {
        fail(d, "friendly.course", text, "a course in degrees (095, 095M, 095T)", where);
        return std::nullopt;
    }
    if (rest.rfind("DEG", 0) == 0) rest = trim(rest.substr(3));
    Course c;
    c.deg = v;
    if (rest.empty() || rest == "M" || rest == "MAG" || rest == "MAGNETIC") {
        c.magnetic = true;
    } else if (rest == "T" || rest == "TRUE") {
        c.magnetic = false;
    } else {
        fail(d, "friendly.course", text, "a course in degrees (095, 095M, 095T)", where);
        return std::nullopt;
    }
    return c;
}

std::optional<double> parse_magnetic_variation(std::string_view text, Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    double sign = 1.0;
    if (!s.empty() && (s[0] == 'E' || s[0] == 'W')) {
        sign = s[0] == 'W' ? -1.0 : 1.0;
        s = trim(s.substr(1));
        double v = 0;
        std::string rest;
        if (leading_number(s, v, rest) && (rest.empty() || rest == "DEG")) return sign * v;
    } else {
        double v = 0;
        std::string rest;
        if (leading_number(s, v, rest)) {
            if (rest.rfind("DEG", 0) == 0) rest = trim(rest.substr(3));
            if (rest.empty()) return v;
            if (rest == "E" || rest == "EAST") return std::abs(v);
            if (rest == "W" || rest == "WEST") return -std::abs(v);
        }
    }
    fail(d, "friendly.variation", text, "a magnetic variation (1.5W, 2E, -1.5)", where);
    return std::nullopt;
}

double resolve_datum(Altitude& a, const DatumContext& c) {
    if (!a.datum_explicit) {
        a.datum = a.value >= c.transition_altitude - 1e-6 ? AltitudeDatum::PressureAltitude : AltitudeDatum::Qnh;
    }
    return a.datum == AltitudeDatum::Qnh ? c.qnh : phys::p0;
}

namespace {

bool starts_with(const std::string& s, std::string_view p) { return s.rfind(std::string(p), 0) == 0; }

// Strip a leading phrase; returns true if it was present.
bool take(std::string& s, std::string_view phrase) {
    if (!starts_with(s, phrase)) return false;
    s = trim(s.substr(phrase.size()));
    return true;
}

// Split "X AND Y", "X - Y", "X TO Y" into two parts.
bool split_range(const std::string& s, std::string& a, std::string& b) {
    for (std::string_view sep : {" AND ", " TO ", "-"}) {
        // A leading '-' is a sign (search from 1); a '-' right after a digit and 'E' is an exponent.
        std::size_t pos = s.find(std::string(sep), 1);
        while (pos != std::string::npos && sep == "-" && pos >= 2 && s[pos - 1] == 'E' &&
               std::isdigit(static_cast<unsigned char>(s[pos - 2]))) {
            pos = s.find(std::string(sep), pos + 1);
        }
        if (pos != std::string::npos) {
            a = trim(s.substr(0, pos));
            b = trim(s.substr(pos + sep.size()));
            return !a.empty() && !b.empty();
        }
    }
    return false;
}

}  // namespace

std::optional<std::vector<AltitudeWindow>> parse_altitude_window(std::string_view text, const DatumContext& c,
                                                                 Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    enum class Rel { At, AtOrAbove, AtOrBelow, Between } rel = Rel::At;
    if (take(s, "AT OR ABOVE") || take(s, "ABOVE") || take(s, "MIN")) {
        rel = Rel::AtOrAbove;
    } else if (take(s, "AT OR BELOW") || take(s, "BELOW") || take(s, "MAX")) {
        rel = Rel::AtOrBelow;
    } else if (take(s, "BETWEEN")) {
        rel = Rel::Between;
    } else {
        take(s, "AT");
    }
    // FMS suffix notation: "5000A" (at or above), "FL100B" (at or below).
    if (rel == Rel::At && s.size() > 1 && std::isdigit(static_cast<unsigned char>(s[s.size() - 2]))) {
        if (s.back() == 'A') rel = Rel::AtOrAbove;
        if (s.back() == 'B') rel = Rel::AtOrBelow;
        if (rel != Rel::At) s.pop_back();
    }
    std::string lo_text, hi_text;
    if (rel == Rel::Between || (rel == Rel::At && split_range(s, lo_text, hi_text))) {
        if (rel == Rel::Between && !split_range(s, lo_text, hi_text)) {
            fail(d, "friendly.altitude_window", text, "a 'between X and Y' altitude window", where);
            return std::nullopt;
        }
        rel = Rel::Between;
    }
    auto one = [&](const std::string& t) -> std::optional<Altitude> {
        Diagnostics local;
        auto a = parse_altitude(t, local, where);
        if (!a) fail(d, "friendly.altitude_window", text, "an altitude restriction", where);
        return a;
    };
    auto window = [&](Altitude a) {
        AltitudeWindow w;
        w.altimeter_setting = resolve_datum(a, c);
        w.datum = a.datum;
        return std::pair{w, a.value};
    };
    std::vector<AltitudeWindow> out;
    const std::string published = trim(upper(text));
    if (rel == Rel::Between) {
        // "1000-2000 m MSL", "5000-7000 ft QNH": the unit and datum words of the
        // second bound apply to a bare first bound. A flight level does not lend
        // its datum (the bare bound is then resolved on its own).
        const bool lo_bare = lo_text.find_first_not_of("0123456789. ") == std::string::npos;
        if (lo_bare && hi_text.rfind("FL", 0) != 0) {
            double v = 0;
            std::string rest;
            if (leading_number(hi_text, v, rest) && !rest.empty()) lo_text += " " + rest;
        }
        auto lo = one(lo_text), hi = one(hi_text);
        if (!lo || !hi) return std::nullopt;
        if (lo->value > hi->value) std::swap(lo, hi);
        auto [wl, vl] = window(*lo);
        auto [wh, vh] = window(*hi);
        if (wl.datum == wh.datum && wl.altimeter_setting == wh.altimeter_setting) {
            wl.lower = vl;
            wl.upper = vh;
            wl.published = published;
            out.push_back(wl);
        } else {
            wl.lower = vl;
            wl.published = published + " (lower bound)";
            wh.upper = vh;
            wh.published = published + " (upper bound)";
            out.push_back(wl);
            out.push_back(wh);
        }
        return out;
    }
    auto a = one(s);
    if (!a) return std::nullopt;
    auto [w, v] = window(*a);
    switch (rel) {
        case Rel::At:  // the box collapses to h*, met within the AT tolerance
            w.lower = v;
            w.upper = v;
            w.tolerance = c.at_tolerance;
            break;
        case Rel::AtOrAbove: w.lower = v; break;
        case Rel::AtOrBelow: w.upper = v; break;
        case Rel::Between: break;
    }
    w.published = published;
    out.push_back(w);
    return out;
}

std::optional<SpeedWindow> parse_speed_window(std::string_view text, Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    enum class Rel { AtOrBelow, AtOrAbove, At, Between } rel = Rel::AtOrBelow;
    if (take(s, "AT OR ABOVE") || take(s, "ABOVE") || take(s, "MIN")) {
        rel = Rel::AtOrAbove;
    } else if (take(s, "AT OR BELOW") || take(s, "BELOW") || take(s, "MAX")) {
        rel = Rel::AtOrBelow;
    } else if (take(s, "BETWEEN")) {
        rel = Rel::Between;
    } else if (take(s, "AT")) {
        rel = Rel::At;
    }
    // One bound: a speed, or a CAS/Mach pair "280 kt/M0.76" ("280/.76") whose
    // Mach part applies above the pair's crossover altitude.
    struct Bound {
        Speed speed;
        std::optional<double> mach;
    };
    auto one = [&](const std::string& t) -> std::optional<Bound> {
        Diagnostics local;
        if (const auto slash = t.rfind('/'); slash != std::string::npos) {
            const auto right = parse_speed(trim(t.substr(slash + 1)), local, where);
            if (right && right->basis == airdata::SpeedBasis::Mach) {
                const auto left = parse_speed(trim(t.substr(0, slash)), local, where);
                // FMS CAS/Mach pairs: the knots are CAS (a pair written in IAS is not supported).
                if (left && left->basis != airdata::SpeedBasis::Mach) {
                    Speed cas = *left;
                    if (cas.basis == airdata::SpeedBasis::IAS) cas.basis = airdata::SpeedBasis::CAS;
                    if (cas.basis != airdata::SpeedBasis::CAS) {
                        fail(d, "friendly.speed_window", text, "a CAS/Mach pair (knots are CAS)", where);
                        return std::nullopt;
                    }
                    return Bound{cas, right->value};
                }
            }
        }
        auto sp = parse_speed(t, local, where);
        if (!sp) {
            fail(d, "friendly.speed_window", text, "a speed restriction", where);
            return std::nullopt;
        }
        return Bound{*sp, std::nullopt};
    };
    SpeedWindow w;
    w.published = trim(upper(text));
    std::string a_text, b_text;
    if (rel == Rel::Between || split_range(s, a_text, b_text)) {
        if (!split_range(s, a_text, b_text)) {
            fail(d, "friendly.speed_window", text, "a 'between X and Y' speed window", where);
            return std::nullopt;
        }
        auto b = one(b_text);
        if (!b) return std::nullopt;
        // "200-250 kt": the unit and basis of the second bound apply to a bare first bound.
        std::string a_full = a_text;
        double tmp = 0;
        std::string rest;
        if (leading_number(a_text, tmp, rest) && rest.empty() && b->speed.basis != airdata::SpeedBasis::Mach &&
            !b->mach) {
            const auto unit_at = b_text.find_first_not_of("0123456789. ");
            if (unit_at != std::string::npos) a_full = a_text + " " + trim(b_text.substr(unit_at));
        }
        auto a = one(a_full);
        if (!a) return std::nullopt;
        if (a->speed.basis != b->speed.basis || a->mach.has_value() != b->mach.has_value()) {
            fail(d, "friendly.speed_window", text, "a speed window with both bounds in one basis", where);
            return std::nullopt;
        }
        if (a->speed.value > b->speed.value) std::swap(a, b);
        if (a->mach && *a->mach > *b->mach) {
            fail(d, "friendly.speed_window", text, "a CAS/Mach window whose lower pair is below its upper pair", where);
            return std::nullopt;
        }
        w.basis = a->speed.basis;
        w.lower = a->speed.value;
        w.upper = b->speed.value;
        if (a->mach) {
            w.mach_lower = *a->mach;
            w.mach_upper = *b->mach;
        }
        return w;
    }
    auto v = one(s);
    if (!v) return std::nullopt;
    w.basis = v->speed.basis;
    switch (rel) {
        case Rel::AtOrBelow:
            w.upper = v->speed.value;
            if (v->mach) w.mach_upper = *v->mach;
            break;
        case Rel::AtOrAbove:
            w.lower = v->speed.value;
            if (v->mach) w.mach_lower = *v->mach;
            break;
        case Rel::At:  // the box collapses to the value, met within +/- 5 kt (0.01 Mach)
            w.lower = w.upper = v->speed.value;
            if (v->mach) w.mach_lower = w.mach_upper = *v->mach;
            w.tolerance = v->speed.basis == airdata::SpeedBasis::Mach ? 0.01 : 5.0 * units::kt;
            w.mach_tolerance = v->mach ? 0.01 : 0.0;  // only an AT pair has a Mach tolerance
            break;
        case Rel::Between: break;
    }
    return w;
}

std::optional<TimeWindow> parse_time_window(std::string_view text, double epoch_unix, double at_tolerance,
                                            Diagnostics& d, std::string_view where) {
    std::string s = trim(upper(text));
    enum class Rel { At, AtOrAfter, AtOrBefore, Between } rel = Rel::At;
    if (take(s, "AT OR AFTER") || take(s, "NOT BEFORE") || take(s, "AFTER")) {
        rel = Rel::AtOrAfter;
    } else if (take(s, "AT OR BEFORE") || take(s, "NOT AFTER") || take(s, "BEFORE")) {
        rel = Rel::AtOrBefore;
    } else if (take(s, "BETWEEN")) {
        rel = Rel::Between;
    } else {
        take(s, "AT");
    }
    // A time of day ("06:30Z", ISO) is absolute; a duration ("1380 s") is elapsed.
    auto when = [&](std::string t) -> std::optional<double> {
        t = trim(t);
        Diagnostics local;
        if (t.find(':') != std::string::npos) {
            const auto abs = parse_time(t, epoch_unix, local, where);
            if (abs) return *abs - epoch_unix;
        } else if (auto dur = parse_duration(t, local, where)) {
            return *dur;
        }
        fail(d, "friendly.time_window", text, "a time (06:30Z, ISO 8601 or an elapsed duration)", where);
        return std::nullopt;
    };
    TimeWindow w;
    w.published = trim(upper(text));
    if (rel == Rel::Between) {
        const auto pos = s.find(" AND ");
        if (pos == std::string::npos) {
            fail(d, "friendly.time_window", text, "a 'between T1 and T2' window", where);
            return std::nullopt;
        }
        const auto a = when(s.substr(0, pos)), b = when(s.substr(pos + 5));
        if (!a || !b) return std::nullopt;
        w.earliest = std::min(*a, *b);
        w.latest = std::max(*a, *b);
        return w;
    }
    // Optional "+/- 15 s" (or "±15 s", written as non-ASCII and normalized to a space).
    double tol = at_tolerance;
    for (std::string_view pm : {"+/-"}) {
        if (const auto p = s.find(std::string(pm)); p != std::string::npos) {
            Diagnostics local;
            const auto t = parse_duration(trim(s.substr(p + pm.size())), local, where);
            if (!t) {
                fail(d, "friendly.time_window", text, "a tolerance such as '+/- 15 s'", where);
                return std::nullopt;
            }
            tol = *t;
            s = trim(s.substr(0, p));
            break;
        }
    }
    const auto t = when(s);
    if (!t) return std::nullopt;
    switch (rel) {
        case Rel::At:
            w.earliest = w.latest = *t;
            w.tolerance = tol;
            break;
        case Rel::AtOrAfter: w.earliest = *t; break;
        case Rel::AtOrBefore: w.latest = *t; break;
        case Rel::Between: break;
    }
    return w;
}

}  // namespace strangetide::friendly
