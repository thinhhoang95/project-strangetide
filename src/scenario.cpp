#include "strangetide/scenario.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

#include "strangetide/friendly.hpp"
#include "strangetide/gridded_weather.hpp"
#include "strangetide/guidance.hpp"
#include "strangetide/quantity.hpp"

namespace strangetide {

namespace {
// Value of an environment variable ("" when unset).
std::string environment_value(const char* name) {
#ifdef _WIN32
    char* buf = nullptr;
    std::size_t len = 0;
    if (_dupenv_s(&buf, &len, name) != 0 || buf == nullptr) return {};
    std::string v(buf);
    std::free(buf);
    return v;
#else
    const char* v = std::getenv(name);
    return v ? std::string(v) : std::string();
#endif
}
}  // namespace

std::vector<ConfigSequence> default_config_sequences(const AircraftModel& ac) {
    using K = ConfigStep::Kind;
    const int n = ac.detent_count();
    auto flap = [](int d) { return ConfigStep{K::Flap, d}; };
    const ConfigStep gear{K::GearDown, 0};
    const ConfigStep sb{K::SpeedbrakeExtend, 0};
    std::vector<ConfigSequence> out;
    if (!ac.approach_sequences.empty()) {  // the aircraft package's own admissible sequences
        for (const auto& names : ac.approach_sequences) {
            ConfigSequence s;
            for (const std::string& step : names) {
                if (step == "GEAR") s.push_back(gear);
                else if (step == "SB+") s.push_back(sb);
                else if (step == "SB-") s.push_back(ConfigStep{K::SpeedbrakeRetract, 0});
                else if (const int d = ac.detent_index(step); d > 0) s.push_back(flap(d));
            }
            out.push_back(std::move(s));
        }
        return out;
    }
    if (n < 5) {
        ConfigSequence s;
        for (int d = 1; d < n; ++d) s.push_back(flap(d));
        s.push_back(gear);
        out.push_back(s);
        return out;
    }
    out.push_back({flap(1), flap(2), gear, flap(3), flap(4)});      // 0: gear after F2
    out.push_back({flap(1), flap(2), flap(3), gear, flap(4)});      // 1: gear after F3
    out.push_back({flap(1), gear, flap(2), flap(3), flap(4)});      // 2: early gear
    out.push_back({sb, flap(1), flap(2), gear, flap(3), flap(4)});  // 3: speedbrake, auto-retract before FULL
    return out;
}

std::shared_ptr<ColumnWeather> make_column_weather(double msl_pressure, double isa_deviation, double geoid,
                                                   double from_deg, double speed_low, double speed_high) {
    std::vector<WindLayer> profile = {wind_from(0.0, from_deg, speed_low), wind_from(10000.0, from_deg, speed_high)};
    auto w = std::make_shared<ColumnWeather>(atmosphere::AtmosphereColumn(msl_pressure, isa_deviation), profile, geoid);
    std::ostringstream v;
    v << "column-weather/1 msl=" << msl_pressure / 100.0 << "hPa isa" << (isa_deviation >= 0 ? "+" : "")
      << isa_deviation << "K wind=" << from_deg << "/" << speed_low / units::kt << "-" << speed_high / units::kt << "kt";
    w->set_version(v.str());
    return w;
}

namespace {

double gate_station(const Problem& p) {
    const auto& legs = p.route.plan().legs;
    const int g = p.gate.leg_index >= 0 ? p.gate.leg_index : static_cast<int>(legs.size()) - 1;
    const RouteCrossing* c = p.route.crossing_for_leg(g);
    return c ? c->station : p.route.length();
}

OptimizerSettings default_optimizer_settings() {
    OptimizerSettings s;
    s.rollout.integrator = IntegratorKind::RK4;
    s.rollout.step_enroute = 4.0;
    s.rollout.step_terminal = 2.0;
    s.rollout.record_samples = false;
    s.rollout.sample_interval = 30.0;
    return s;
}

}  // namespace

Scenario make_first_build_scenario(double headwind_kt) {
    Scenario sc;
    sc.name = "first-build-target headwind " + std::to_string(static_cast<int>(std::lround(headwind_kt))) + " kt";
    Problem& p = sc.problem;
    p.aircraft = make_synthetic_twinjet();
    p.epoch_unix = parse_utc("2026-11-27T06:00:00Z");
    p.qnh = 1010.0 * units::hpa;
    p.weather = make_column_weather(p.qnh, 5.0, -5.0, 270.0, 0.4 * headwind_kt * units::kt, headwind_kt * units::kt);

    FlightPlan plan;
    plan.id = "SYN first build target";
    auto leg = [](const char* ident, double lat, double lon, LegType type) {
        PlanLeg l;
        l.id = std::string("SYN ") + ident;
        l.type = type;
        l.fix_ident = ident;
        l.fix = {lat, lon};
        l.corridor_half_width = 2.0 * units::nm;
        l.source = "synthetic";
        return l;
    };
    plan.legs.push_back(leg("SYNA", 13.4, 109.4, LegType::IF));
    PlanLeg b = leg("SYNB", 11.4, 107.4, LegType::TF);  // fly-by metering fix
    b.rta = TimeWindow{1380.0, 1440.0, 0.0, "1380-1440 s"};
    plan.legs.push_back(b);
    PlanLeg g = leg("SYNG", 11.4, 104.6, LegType::TF);  // stabilized approach gate
    g.corridor_half_width = 1.0 * units::nm;
    plan.legs.push_back(g);

    CompileOptions co;
    co.design_ground_speed = 500 * units::kt;  // FL350 TAS plus the strongest wind
    co.design_bank = 25 * units::deg;
    auto route = compile_plan(plan, co, sc.diagnostics);
    if (!route) throw StrangetideError("first build route failed to compile: " + sc.diagnostics.to_string());
    p.route = std::move(*route);

    p.initial.position = plan.legs[0].fix;
    p.initial.altitude = 35000 * units::ft;
    p.initial.altitude_datum = AltitudeDatum::PressureAltitude;
    p.initial.speed = 0.78;
    p.initial.speed_basis = airdata::SpeedBasis::Mach;
    p.initial.zero_fuel_mass = 56000.0;
    p.initial.fuel = 8000.0;

    AltitudeWindow gate_alt;
    gate_alt.lower = 2700 * units::ft;
    gate_alt.upper = 3300 * units::ft;
    gate_alt.datum = AltitudeDatum::Qnh;
    gate_alt.altimeter_setting = p.qnh;
    gate_alt.published = "3000 ft QNH +/-300 ft";
    SpeedWindow gate_spd;
    gate_spd.lower = 130 * units::kt;
    gate_spd.upper = 155 * units::kt;
    gate_spd.basis = airdata::SpeedBasis::IAS;
    gate_spd.published = "130-155 kt IAS";
    p.gate.altitude = gate_alt;
    p.gate.speed = gate_spd;
    p.gate.min_flap_detent = p.aircraft.detent_index("FULL");
    p.gate.gear_down = true;
    p.gate.speedbrake_retracted = true;
    p.config_sequences = default_config_sequences(p.aircraft);
    p.time_cost = 0.0;  // pure fuel objective

    ProfileParams& base = sc.baseline;
    base.cruise_pressure_altitude = 35000 * units::ft;
    base.cruise_mach = 0.78;
    base.descent_mach = 0.78;
    base.descent_cas = 280 * units::kt;
    base.approach_ias = 140 * units::kt;
    base.config_sequence = 0;
    // Heuristic planner schedule: 3:1 descent with a wind-corrected estimate,
    // started 8 NM early, and a fixed 30 NM deceleration before the gate.
    base.tod_station = estimate_tod_station(p, base) - 8 * units::nm;
    base.decel_station = gate_station(p) - 30 * units::nm;

    sc.optimizer = default_optimizer_settings();
    return sc;
}

// ---------------------------------------------------------------------------
// JSON scenario

namespace {

using nlohmann::json;

std::optional<AltitudeDatum> parse_datum(const std::string& s) {
    if (s == "FL" || s == "pressure_altitude" || s == "STD") return AltitudeDatum::PressureAltitude;
    if (s == "QNH") return AltitudeDatum::Qnh;
    if (s == "MSL") return AltitudeDatum::Msl;
    if (s == "ELL" || s == "ellipsoidal" || s == "HAE") return AltitudeDatum::Ellipsoidal;
    return std::nullopt;
}

struct AltValue {
    double value = 0;
    AltitudeDatum datum = AltitudeDatum::Qnh;
    double setting = phys::p0;
};

// Every reader accepts the unit-explicit object form and the compact/friendly
// string forms; failures are diagnostics with the JSON path.
struct Reader {
    Diagnostics& d;
    friendly::DatumContext dc;
    double epoch = 0;

    std::optional<double> q(const json& j, const char* key, Dimension dim, const std::string& ctx, bool opt = false) {
        return read_quantity(j, key, dim, d, ctx, opt);
    }

    const json* find(const json& parent, const char* key, const std::string& ctx, bool opt, const char* what) {
        const auto it = parent.find(key);
        if (it == parent.end()) {
            if (!opt) d.error("schema.missing", std::string("required ") + what + " is missing", ctx + "." + key);
            return nullptr;
        }
        return &*it;
    }

    // "FL350", "5000 ft QNH", or {"value","unit"} with an optional sibling datum
    // key; without a datum, FL at/above the transition altitude, QNH below.
    std::optional<AltValue> altitude(const json& parent, const char* key, const std::string& ctx, bool opt = false,
                                     const char* datum_key = nullptr) {
        const json* j = find(parent, key, ctx, opt, "altitude");
        if (!j) return std::nullopt;
        friendly::Altitude a;
        if (j->is_string()) {
            auto r = friendly::parse_altitude(j->get<std::string>(), d, ctx + "." + key);
            if (!r) return std::nullopt;
            a = *r;
        } else {
            auto v = q(parent, key, Dimension::Length, ctx);
            if (!v) return std::nullopt;
            a.value = *v;
        }
        if (datum_key && parent.contains(datum_key)) {
            const auto dt = parse_datum(parent[datum_key].get<std::string>());
            if (!dt) {
                d.error("schema.datum", "unknown altitude datum (FL, QNH, MSL, ELL)", ctx + "." + datum_key);
                return std::nullopt;
            }
            a.datum = *dt;
            a.datum_explicit = true;
        }
        const double setting = friendly::resolve_datum(a, dc);
        return AltValue{a.value, a.datum, setting};
    }

    // "250 kt", "M0.78", "450 KTAS", or {"value","unit","basis"}.
    std::optional<friendly::Speed> speed(const json& parent, const char* key, const std::string& ctx, bool opt = false) {
        const json* j = find(parent, key, ctx, opt, "speed");
        if (!j) return std::nullopt;
        if (j->is_string()) return friendly::parse_speed(j->get<std::string>(), d, ctx + "." + key);
        if (j->is_number()) {  // a bare number is a Mach number
            const double m = j->get<double>();
            if (m > 0 && m < 5) return friendly::Speed{m, airdata::SpeedBasis::Mach};
            d.error("schema.speed", "a bare number is read as Mach; give a unit for other speeds", ctx + "." + key);
            return std::nullopt;
        }
        const auto basis = airdata::parse_speed_basis(j->value("basis", std::string()));
        if (!basis) {
            d.error("schema.speed_basis", "speed needs a basis (IAS/CAS/EAS/TAS/Mach)", ctx + "." + key);
            return std::nullopt;
        }
        const json wrap = {{"v", *j}};
        const auto v = read_quantity(wrap, "v",
                                     *basis == airdata::SpeedBasis::Mach ? Dimension::Dimensionless : Dimension::Speed, d,
                                     ctx + "." + key);
        if (!v) return std::nullopt;
        return friendly::Speed{*v, *basis};
    }

    std::optional<double> mach(const json& parent, const char* key, const std::string& ctx, double fallback) {
        if (!parent.contains(key)) return fallback;
        const auto s = speed(parent, key, ctx);
        if (!s) return std::nullopt;
        if (s->basis != airdata::SpeedBasis::Mach) {
            d.error("schema.speed_basis", "expected a Mach number", ctx + "." + key);
            return std::nullopt;
        }
        return s->value;
    }

    std::optional<double> vertical_speed(const json& parent, const char* key, const std::string& ctx) {
        const json* j = find(parent, key, ctx, true, "vertical speed");
        if (!j) return std::nullopt;
        if (j->is_string()) {
            // A plain "<n> <unit>" quantity string also works ("-8 m/s", "2000 ft/min").
            return friendly::parse_vertical_speed(j->get<std::string>(), d, ctx + "." + key);
        }
        return q(parent, key, Dimension::Speed, ctx);
    }

    std::optional<double> angle_deg(const json& parent, const char* key, const std::string& ctx, bool opt = true) {
        const json* j = find(parent, key, ctx, opt, "angle");
        if (!j) return std::nullopt;
        if (j->is_string()) return friendly::parse_angle_deg(j->get<std::string>(), d, ctx + "." + key);
        if (j->is_number()) return j->get<double>();
        const auto v = q(parent, key, Dimension::Angle, ctx);
        return v ? std::optional<double>(*v / units::deg) : std::nullopt;
    }

    // A course or heading outside the path-terminator legs (hold inbound course,
    // initial heading): "T" is true and "M" magnetic; an unsuffixed value is
    // magnetic when the scenario or route declares a magnetic_variation (as on
    // path-terminator legs), else true as before.
    std::optional<double> declared_variation{};
    std::optional<double> course_deg(const json& parent, const char* key, const std::string& ctx) {
        const json* j = find(parent, key, ctx, true, "course");
        if (!j) return std::nullopt;
        if (!j->is_string() && !j->is_number()) return angle_deg(parent, key, ctx);
        double deg = 0;
        bool magnetic = declared_variation.has_value();
        if (j->is_number()) {
            deg = j->get<double>();
        } else {
            const std::string text = j->get<std::string>();
            std::string up;
            for (char ch : text) {
                if (ch != ' ') up += static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
            }
            const auto c = friendly::parse_course(text, d, ctx + "." + key);
            if (!c) return std::nullopt;
            deg = c->deg;
            const bool explicit_magnetic = !up.empty() && (up.back() == 'M' || up.find("MAG") != std::string::npos);
            if (!c->magnetic) magnetic = false;
            else if (explicit_magnetic) magnetic = true;
            if (explicit_magnetic && !declared_variation) {
                d.warning("schema.magnetic_variation",
                          std::string(key) + " is magnetic but no magnetic_variation is declared; taken as true",
                          ctx + "." + key);
            }
        }
        return geo::wrap360(deg + (magnetic ? declared_variation.value_or(0.0) : 0.0));
    }

    std::optional<double> distance(const json& parent, const char* key, const std::string& ctx) {
        const json* j = find(parent, key, ctx, true, "distance");
        if (!j) return std::nullopt;
        if (j->is_string()) return friendly::parse_distance(j->get<std::string>(), d, ctx + "." + key);
        return q(parent, key, Dimension::Length, ctx);
    }

    // Elapsed seconds from the epoch: "06:30Z" / ISO 8601 (absolute), or a duration.
    std::optional<double> elapsed(const json& parent, const char* key, const std::string& ctx) {
        const json* j = find(parent, key, ctx, true, "time");
        if (!j) return std::nullopt;
        if (j->is_string()) {
            const std::string s = j->get<std::string>();
            if (s.find(':') != std::string::npos) {
                const auto t = friendly::parse_time(s, epoch, d, ctx + "." + key);
                return t ? std::optional<double>(*t - epoch) : std::nullopt;
            }
            return friendly::parse_duration(s, d, ctx + "." + key);
        }
        return q(parent, key, Dimension::Time, ctx);
    }

    // "at or below FL100", "between 9000 ft and FL150", or {"lower","upper","datum"}.
    std::optional<std::vector<AltitudeWindow>> altitude_windows(const json& j, const std::string& ctx) {
        if (j.is_string()) return friendly::parse_altitude_window(j.get<std::string>(), dc, d, ctx);
        AltitudeWindow w;
        const auto datum = parse_datum(j.value("datum", std::string("QNH")));
        if (!datum) {
            d.error("schema.datum", "unknown altitude datum", ctx);
            return std::nullopt;
        }
        w.datum = *datum;
        w.altimeter_setting = *datum == AltitudeDatum::Qnh ? dc.qnh : phys::p0;
        if (auto v = q(j, "lower", Dimension::Length, ctx, true)) w.lower = *v;
        if (auto v = q(j, "upper", Dimension::Length, ctx, true)) w.upper = *v;
        if (!w.has_lower() && !w.has_upper()) {
            d.error("schema.window", "altitude window needs a lower and/or upper bound", ctx);
            return std::nullopt;
        }
        w.published = j.value("published", std::string());
        return std::vector<AltitudeWindow>{w};
    }

    // "at or below 250 kt", "M0.76-M0.80", or {"lower","upper","basis"}.
    std::optional<SpeedWindow> speed_window(const json& j, const std::string& ctx) {
        if (j.is_string()) return friendly::parse_speed_window(j.get<std::string>(), d, ctx);
        SpeedWindow w;
        const auto basis = airdata::parse_speed_basis(j.value("basis", std::string("IAS")));
        if (!basis) {
            d.error("schema.speed_basis", "unknown speed basis", ctx);
            return std::nullopt;
        }
        w.basis = *basis;
        const Dimension dim = *basis == airdata::SpeedBasis::Mach ? Dimension::Dimensionless : Dimension::Speed;
        if (auto v = q(j, "lower", dim, ctx, true)) w.lower = *v;
        if (auto v = q(j, "upper", dim, ctx, true)) w.upper = *v;
        if (!w.has_lower() && !w.has_upper()) {
            d.error("schema.window", "speed window needs a lower and/or upper bound", ctx);
            return std::nullopt;
        }
        w.published = j.value("published", std::string());
        return w;
    }

    // A route fix identifier (when `plan` has it), "lat, lon" in any friendly
    // form, {"lat","lon"}, {"fix": ident} or {"position": text}.
    std::optional<geo::LatLon> position(const json& j, const std::string& ctx, const FlightPlan* plan) {
        auto by_fix = [&](const std::string& ident) -> std::optional<geo::LatLon> {
            if (!plan) return std::nullopt;
            for (const PlanLeg& l : plan->legs) {
                if (l.fix_ident == ident) return l.fix;
            }
            return std::nullopt;
        };
        if (j.is_string()) {
            const std::string s = j.get<std::string>();
            if (auto f = by_fix(s)) return f;
            Diagnostics local;
            if (auto p = friendly::parse_position(s, local, ctx)) return p;
            d.error("schema.position", "'" + s + "' is neither a fix on the route nor a position", ctx);
            return std::nullopt;
        }
        if (j.is_object()) {
            if (j.contains("fix")) {
                const std::string ident = j["fix"].get<std::string>();
                if (auto f = by_fix(ident)) return f;
                d.error("schema.reference", "fix " + ident + " is not on the route", ctx);
                return std::nullopt;
            }
            if (j.contains("position")) return position(j["position"], ctx, plan);
            if (j.contains("lat") && j.contains("lon") && j["lat"].is_number() && j["lon"].is_number()) {
                return geo::LatLon{j["lat"].get<double>(), j["lon"].get<double>()};
            }
        }
        d.error("schema.position", "expected a fix, a position string or {\"lat\", \"lon\"}", ctx);
        return std::nullopt;
    }

    bool restrictions(const json& lj, PlanLeg& leg, const std::string& ctx) {
        bool ok = true;
        if (lj.contains("altitude")) {
            if (auto ws = altitude_windows(lj["altitude"], ctx + ".altitude")) {
                for (const AltitudeWindow& w : *ws) ok = add_altitude_window(leg, w, d) && ok;
            } else {
                ok = false;
            }
        }
        if (lj.contains("speed")) {
            if (auto w = speed_window(lj["speed"], ctx + ".speed")) {
                ok = add_speed_window(leg, *w, d) && ok;
            } else {
                ok = false;
            }
        }
        if (lj.contains("rta")) {
            if (auto w = time_window(lj["rta"], ctx + ".rta")) {
                ok = add_time_window(leg, *w, d) && ok;  // intersects with an RTA already on the leg
            } else {
                ok = false;
            }
        }
        if (lj.contains("clear_speed")) leg.clears_speed_limits = lj["clear_speed"].get<bool>();
        if (lj.contains("speed_persists")) leg.speed_persists = lj["speed_persists"].get<bool>();
        return ok;
    }

    double rta_tolerance = 30.0;  // s: default tolerance of an AT RTA

    // RTA in the four FMS forms: "at 06:30Z [+/- 15 s]", "at or after ...",
    // "at or before ...", "between ... and ...", or {"at" [, "tolerance"]},
    // {"at_or_after"}, {"at_or_before"}, {"earliest", "latest"}.
    std::optional<TimeWindow> time_window(const json& rj, const std::string& ctx) {
        if (rj.is_string()) return friendly::parse_time_window(rj.get<std::string>(), epoch, rta_tolerance, d, ctx);
        TimeWindow w;
        if (rj.contains("at")) {
            const auto t = elapsed(rj, "at", ctx);
            if (!t) return std::nullopt;
            w.earliest = w.latest = *t;
            w.tolerance = rta_tolerance;
            if (rj.contains("tolerance")) {
                const auto tol = elapsed(rj, "tolerance", ctx);
                if (!tol) return std::nullopt;
                w.tolerance = *tol;
            }
        }
        if (auto v = elapsed(rj, "at_or_after", ctx)) w.earliest = *v;
        if (auto v = elapsed(rj, "at_or_before", ctx)) w.latest = *v;
        if (auto v = elapsed(rj, "earliest", ctx)) w.earliest = *v;
        if (auto v = elapsed(rj, "latest", ctx)) w.latest = *v;
        if (!w.has_earliest() && !w.has_latest()) {
            d.error("schema.rta", "RTA needs at, at_or_after, at_or_before, or earliest and/or latest", ctx);
            return std::nullopt;
        }
        w.published = rj.dump();
        return w;
    }

    // A holding pattern at `at` (an FMS hold): {"turn", "inbound_course", "leg_time" |
    // "leg_distance", "exit": "laps" | "time" | "altitude", "laps", "exit_time",
    // "max_laps", "speed_limit", "altitude" (the exit window for "altitude")}.
    std::optional<PlanLeg> hold_leg(const json& h, const PlanLeg& at, const PlanLeg* prev, const std::string& ctx) {
        PlanLeg hl;
        hl.fix = at.fix;
        hl.fix_ident = at.fix_ident;
        hl.id = "HOLD " + at.fix_ident;
        hl.corridor_half_width = at.corridor_half_width;
        hl.source = "user hold";
        HoldSpec hs;
        if (auto c = course_deg(h, "inbound_course", ctx)) {
            hs.inbound_course_deg = *c;
        } else if (prev) {  // FMS default: the course of the leg arriving at the fix
            hs.inbound_course_deg = geo::inverse(prev->fix, at.fix).azi2_deg;
        } else {
            d.error("schema.hold", "hold needs an inbound_course when it is at the first fix", ctx);
            return std::nullopt;
        }
        hs.turn = TurnDirection::Right;
        if (h.contains("turn")) {
            const auto t = friendly::parse_turn(h["turn"].get<std::string>(), d, ctx + ".turn");
            if (!t) return std::nullopt;
            hs.turn = *t;
        }
        if (h.contains("leg_time")) {
            const auto t = h["leg_time"].is_string() ? friendly::parse_duration(h["leg_time"].get<std::string>(), d, ctx)
                                                    : q(h, "leg_time", Dimension::Time, ctx);
            if (!t) return std::nullopt;
            hs.leg_time = *t;
        }
        if (auto v = distance(h, "leg_distance", ctx)) hs.leg_distance = *v;
        const std::string exit = h.value("exit", std::string(h.contains("exit_time") ? "time" : "laps"));
        hs.laps = h.value("laps", 1);
        hs.max_laps = h.value("max_laps", hs.max_laps);
        if (exit == "laps") {
            hs.exit = HoldSpec::Exit::Laps;
        } else if (exit == "time") {
            hs.exit = HoldSpec::Exit::Time;
            const auto t = elapsed(h, "exit_time", ctx);
            if (!t) {
                d.error("schema.hold", "exit \"time\" needs exit_time", ctx);
                return std::nullopt;
            }
            hs.exit_time = *t;
        } else if (exit == "altitude") {
            hs.exit = HoldSpec::Exit::Altitude;
            if (!h.contains("altitude")) {
                d.error("schema.hold", "exit \"altitude\" needs the altitude to reach, e.g. \"at or below FL100\"", ctx);
                return std::nullopt;
            }
        } else {
            d.error("schema.hold", "exit must be laps, time or altitude", ctx + ".exit");
            return std::nullopt;
        }
        hl.type = hs.exit == HoldSpec::Exit::Altitude ? LegType::HA : LegType::HM;
        if (h.contains("speed_limit")) {
            const auto s = speed(h, "speed_limit", ctx);
            if (!s) return std::nullopt;
            if (s->basis != airdata::SpeedBasis::IAS && s->basis != airdata::SpeedBasis::CAS) {
                d.error("schema.hold", "holding speed limit must be an indicated speed", ctx + ".speed_limit");
                return std::nullopt;
            }
            hs.speed_limit = s->value;
        }
        if (h.contains("altitude") && !restrictions(json{{"altitude", h["altitude"]}}, hl, ctx)) return std::nullopt;
        hl.hold = hs;
        return hl;
    }
};

// Insert a hold after the first leg whose fix is `ident` (from `from` on).
bool insert_hold(FlightPlan& plan, const json& h, const std::string& ident, Reader& rd, const std::string& ctx) {
    for (std::size_t i = 0; i < plan.legs.size(); ++i) {
        if (plan.legs[i].fix_ident != ident) continue;
        const PlanLeg* prev = i > 0 ? &plan.legs[i - 1] : nullptr;
        auto hl = rd.hold_leg(h, plan.legs[i], prev, ctx);
        if (!hl) return false;
        plan.legs.insert(plan.legs.begin() + static_cast<std::ptrdiff_t>(i) + 1, std::move(*hl));
        return true;
    }
    rd.d.error("schema.reference", "hold fix " + ident + " is not on the route", ctx);
    return false;
}

// "weather": {"grib": "file" | [files], "region": "auto" | "all" | {"lat": [s, n],
// "lon": [w, e]}, "margin_deg": 3, "vertical_wind": false, "outside": "error" |
// "clamp"}: gridded forecast weather replacing the column model. "auto" crops the
// grid to the compiled route's box plus the margin; the route must lie inside the
// grid (unless "outside" is "clamp") and the epoch inside the forecast times.
bool attach_gridded_weather(const json& w, const std::string& base_dir, Problem& p, Diagnostics& d) {
    const std::string ctx = "weather.grib";
    std::vector<std::string> files;
    auto add = [&](const std::string& f) {
        const std::filesystem::path path(f);
        files.push_back(path.is_absolute() ? f : (std::filesystem::path(base_dir) / path).string());
    };
    if (w["grib"].is_string()) {
        add(w["grib"].get<std::string>());
    } else if (w["grib"].is_array()) {
        for (const auto& f : w["grib"]) {
            if (f.is_string()) add(f.get<std::string>());
        }
    }
    if (files.empty()) {
        d.error("schema.weather", "weather.grib must be a file name or a list of file names", ctx);
        return false;
    }

    GriddedWeatherOptions opt;
    opt.vertical_wind = w.value("vertical_wind", false);
    if (const auto* col = dynamic_cast<const ColumnWeather*>(p.weather.get())) opt.geoid_undulation = col->geoid_undulation();
    const double margin = w.value("margin_deg", 3.0);

    // The route's box (longitudes unwrapped along the path, so it can cross 180).
    double lat_s = 90, lat_n = -90, lon_w = 1e9, lon_e = -1e9, prev = kNaN;
    const double len = p.route.length();
    const int n = std::max(2, static_cast<int>(len / 10000.0) + 1);
    for (int i = 0; i <= n; ++i) {
        const geo::LatLon q = p.route.point_at(len * i / n).position;
        double lon = q.lon_deg;
        if (!std::isnan(prev)) lon = prev + geo::wrap180(lon - prev);
        prev = lon;
        lat_s = std::min(lat_s, q.lat_deg);
        lat_n = std::max(lat_n, q.lat_deg);
        lon_w = std::min(lon_w, lon);
        lon_e = std::max(lon_e, lon);
    }
    // (A mid-route start lies within the margin of the route.)
    const std::string region = w.contains("region") && w["region"].is_string() ? w["region"].get<std::string>() : "auto";
    if (w.contains("region") && w["region"].is_object()) {
        const json& r = w["region"];
        if (!r.contains("lat") || !r.contains("lon") || r["lat"].size() != 2 || r["lon"].size() != 2) {
            d.error("schema.weather", "weather.region needs \"lat\": [south, north] and \"lon\": [west, east] in degrees", ctx);
            return false;
        }
        opt.region = grib2::Box{r["lat"][0].get<double>(), r["lat"][1].get<double>(), r["lon"][0].get<double>(),
                                r["lon"][1].get<double>()};
    } else if (region == "auto") {
        opt.region = grib2::Box{std::max(-90.0, lat_s - margin), std::min(90.0, lat_n + margin), lon_w - margin,
                                lon_e + margin};
    } else if (region != "all") {
        d.error("schema.weather", "weather.region is \"auto\", \"all\" or {\"lat\": [s, n], \"lon\": [w, e]}", ctx);
        return false;
    }

    auto gw = GriddedWeather::load(files, opt, d);
    if (!gw) return false;

    // Coverage of the route and the epoch.
    const std::string outside = w.value("outside", std::string("error"));
    if (outside != "error" && outside != "clamp") {
        d.error("schema.weather", "weather.outside is \"error\" or \"clamp\"", ctx);
        return false;
    }
    int out_points = 0;
    for (int i = 0; i <= n; ++i) {
        const geo::LatLon q = p.route.point_at(len * i / n).position;
        if (!gw->covers(q.lat_deg, q.lon_deg)) ++out_points;
    }
    if (out_points > 0) {
        const std::string msg = std::to_string(out_points) + " of " + std::to_string(n + 1) +
                                " route sample points lie outside the weather grid";
        if (outside == "error") {
            d.error("weather.coverage", msg + " (set \"outside\": \"clamp\" to hold the edge values)", ctx);
            return false;
        }
        d.warning("weather.coverage", msg + "; edge values are held there", ctx);
    }
    if (!gw->covers_time(p.epoch_unix)) {
        const std::string msg = "the epoch lies outside the forecast valid times (" + format_utc(gw->coverage().t_first) +
                                " .. " + format_utc(gw->coverage().t_last) + ")";
        if (outside == "error") {
            d.error("weather.coverage", msg, ctx);
            return false;
        }
        d.warning("weather.coverage", msg + "; the nearest time is held", ctx);
    }
    p.weather = std::move(gw);
    return true;
}

// Once the scenario is complete: the predicted flight (one baseline rollout)
// must stay inside the grid and end inside the forecast times. The route was
// checked when the weather was attached, but it moves afterwards (turns sized
// from predicted speeds, resolved terminations, a mid-route start), and the
// epoch check says nothing about the arrival. A single valid time is a steady
// field: only its start is checked. Same "outside" policy.
bool check_gridded_flight(const json& w, const Scenario& sc, Diagnostics& d) {
    const auto* gw = dynamic_cast<const GriddedWeather*>(sc.problem.weather.get());
    if (!gw) return true;
    const std::string ctx = "weather.grib";
    const bool clamp = w.value("outside", std::string("error")) == "clamp";
    SimSettings s = sc.optimizer.rollout;
    s.record_samples = true;
    const Trajectory tr = simulate(sc.problem, sc.baseline, s);
    const double epoch = sc.problem.epoch_unix;
    int out_points = 0;
    for (const TrajectorySample& q : tr.samples) {
        if (!gw->covers(q.lat_deg, q.lon_deg)) ++out_points;
    }
    if (out_points > 0) {
        const std::string msg = std::to_string(out_points) + " of " + std::to_string(tr.samples.size()) +
                                " points of the predicted flight lie outside the weather grid";
        if (!clamp) {
            d.error("weather.coverage", msg + " (widen \"margin_deg\" or \"region\", or set \"outside\": \"clamp\")", ctx);
            return false;
        }
        d.warning("weather.coverage", msg + "; edge values are held there", ctx);
    }
    const auto& cov = gw->coverage();
    if (cov.times > 1 && !tr.samples.empty()) {
        const double t0 = epoch + tr.samples.front().t, t1 = epoch + tr.t_end;
        if (!gw->covers_time(t0) || !gw->covers_time(t1)) {
            std::ostringstream os;
            os << "the predicted flight (" << format_utc(t0) << " .. " << format_utc(t1)
               << ") leaves the forecast valid times (" << format_utc(cov.t_first) << " .. " << format_utc(cov.t_last)
               << ")";
            if (!clamp) {
                d.error("weather.coverage", os.str() + " (add forecast steps, or set \"outside\": \"clamp\")", ctx);
                return false;
            }
            d.warning("weather.coverage", os.str() + "; the nearest time is held", ctx);
        }
    }
    return true;
}
// Inline path terminators beyond TF/RF (ARINC 424): course, heading, DME,
// radial, intercept, arc, procedure turn and manual-termination legs, in
// friendly forms. Courses, headings and radials are magnetic unless written
// "...T"; the variation comes from the leg, the route or the scenario
// ("magnetic_variation": "1.5W"), else from the named navaid's declination.
struct PathLegReader {
    Reader& rd;
    const json& root;
    const json& route;
    bool warned_variation = false;

    struct Navaid {
        std::string ident;
        geo::LatLon position;
        std::optional<double> declination;
    };

    std::optional<double> variation(const json& j, const std::string& ctx) {
        if (!j.contains("magnetic_variation")) return std::nullopt;
        const json& v = j["magnetic_variation"];
        if (v.is_number()) return v.get<double>();
        if (v.is_string()) return friendly::parse_magnetic_variation(v.get<std::string>(), rd.d, ctx + ".magnetic_variation");
        rd.d.error("schema.magnetic_variation", "magnetic_variation is a number (east +) or text such as \"1.5W\"",
                   ctx + ".magnetic_variation");
        return std::nullopt;
    }

    // A navaid: {"ident", "position", "declination"}, or an identifier from the
    // root "navaids" object or a fix already on the route.
    std::optional<Navaid> navaid(const json& j, const FlightPlan& plan, const std::string& ctx) {
        auto from_object = [&](const std::string& ident, const json& o) -> std::optional<Navaid> {
            Navaid n;
            n.ident = o.is_object() ? o.value("ident", ident) : ident;
            const json& pos = o.is_object() ? (o.contains("position") ? o["position"] : o) : o;
            const auto p = rd.position(pos, ctx + ".navaid", nullptr);
            if (!p) return std::nullopt;
            n.position = *p;
            if (o.is_object() && o.contains("declination")) {
                const json& dj = o["declination"];
                n.declination = dj.is_number() ? std::optional<double>(dj.get<double>())
                                               : friendly::parse_magnetic_variation(dj.get<std::string>(), rd.d,
                                                                                    ctx + ".navaid.declination");
            }
            return n;
        };
        if (j.is_object()) return from_object(j.value("ident", std::string("NAV")), j);
        if (!j.is_string()) {
            rd.d.error("schema.navaid", "navaid is an identifier or {\"ident\", \"position\"}", ctx + ".navaid");
            return std::nullopt;
        }
        const std::string ident = j.get<std::string>();
        for (const json* src : {&route, &root}) {
            if (src->contains("navaids") && (*src)["navaids"].is_object() && (*src)["navaids"].contains(ident)) {
                return from_object(ident, (*src)["navaids"][ident]);
            }
        }
        for (const PlanLeg& l : plan.legs) {
            if (l.fix_ident == ident && ends_at_fix(l.type)) return Navaid{ident, l.fix, std::nullopt};
        }
        rd.d.error("schema.navaid", "navaid " + ident + " is neither in \"navaids\" nor a fix on the route",
                   ctx + ".navaid");
        return std::nullopt;
    }

    // The leg's path terminator from its keys when "type" is absent.
    static LegType infer(const json& lj, bool first) {
        if (first) return LegType::IF;
        const bool heading = lj.contains("heading");
        const bool course = lj.contains("course");
        const bool fix = lj.contains("fix") || lj.contains("position");
        std::string until = lj.contains("until") && lj["until"].is_string() ? lj["until"].get<std::string>() : "";
        for (char& c : until) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        const bool intercept = until.rfind("intercept", 0) == 0;
        const bool manual = lj.contains("manual") || until == "vectors" || until == "manual";
        const bool altitude = !until.empty() && !intercept && !manual;
        if (lj.value("direct", false)) return LegType::DF;
        if (lj.contains("radius") || lj.contains("arc")) return LegType::AF;
        if (lj.contains("pt_course")) return LegType::PI;
        if (course && manual) return LegType::FM;  // a course to a manual termination starts at a fix
        if (heading) {
            if (lj.contains("dme")) return LegType::VD;
            if (lj.contains("radial")) return LegType::VR;
            if (intercept) return LegType::VI;
            if (manual) return LegType::VM;
            return LegType::VA;
        }
        if (course && !fix) {
            if (lj.contains("dme")) return LegType::CD;
            if (lj.contains("radial")) return LegType::CR;
            if (intercept) return LegType::CI;
            return LegType::CA;
        }
        if (course && fix) {
            if (altitude) return LegType::FA;
            if (lj.contains("dme")) return LegType::FD;
            if (manual) return LegType::FM;
            if (lj.contains("distance")) return LegType::FC;
            return LegType::CF;
        }
        return LegType::TF;
    }

    // Fill leg.path (and the termination altitude) from the JSON leg.
    bool read(const json& lj, PlanLeg& leg, const FlightPlan& plan, const std::string& ctx) {
        bool ok = true;
        std::optional<Navaid> nav;
        if (lj.contains("navaid")) {
            nav = navaid(lj["navaid"], plan, ctx);
            if (!nav) return false;
            leg.path.navaid_ident = nav->ident;
            leg.path.navaid = nav->position;
        }
        std::optional<double> var = variation(lj, ctx);
        if (!var) var = variation(route, "route");
        if (!var) var = variation(root, "scenario");
        if (!var && nav && nav->declination) var = nav->declination;
        bool used_magnetic = false;
        auto angle = [&](const char* key) -> std::optional<double> {
            if (!lj.contains(key)) return std::nullopt;
            const json& a = lj[key];
            friendly::Course c;
            if (a.is_number()) {
                c.deg = a.get<double>();
            } else if (a.is_string()) {
                const auto r = friendly::parse_course(a.get<std::string>(), rd.d, ctx + "." + key);
                if (!r) {
                    ok = false;
                    return std::nullopt;
                }
                c = *r;
            } else {
                rd.d.error("schema.course", std::string(key) + " is a course such as \"095\" or \"095T\"", ctx + "." + key);
                ok = false;
                return std::nullopt;
            }
            if (!c.magnetic) return geo::wrap360(c.deg);
            used_magnetic = true;
            return geo::wrap360(c.deg + var.value_or(0.0));
        };
        auto published = [&](const char* key) -> std::optional<double> {
            if (!lj.contains(key)) return std::nullopt;
            if (lj[key].is_number()) return lj[key].get<double>();
            Diagnostics quiet;
            const auto r = friendly::parse_course(lj[key].get<std::string>(), quiet, ctx);
            return r ? std::optional<double>(r->deg) : std::nullopt;
        };
        leg.path.magnetic_variation_deg = var.value_or(0.0);
        if (auto c = angle(is_heading_leg(leg.type) ? "heading" : "course")) {
            leg.path.course_deg = *c;
            leg.path.published_course_deg = published(is_heading_leg(leg.type) ? "heading" : "course");
        } else if (auto c2 = angle(lj.contains("course") ? "course" : "heading")) {
            leg.path.course_deg = *c2;
            leg.path.published_course_deg = published(lj.contains("course") ? "course" : "heading");
        }
        if (auto r = angle("radial")) leg.path.radial_deg = *r;
        if (auto r = angle("pt_course")) leg.path.pt_course_deg = *r;
        if (auto v = rd.distance(lj, "dme", ctx)) leg.path.dme_distance = *v;
        if (auto v = rd.distance(lj, "radius", ctx)) leg.path.dme_distance = *v;
        if (auto v = rd.distance(lj, "distance", ctx)) leg.path.leg_distance = *v;
        if (auto v = rd.distance(lj, "limit", ctx)) leg.path.pt_limit = *v;
        if (lj.contains("manual")) {
            const json& m = lj["manual"];
            const std::string text = m.is_string() ? m.get<std::string>() : std::string();
            Diagnostics quiet;
            if (auto dist = friendly::parse_distance(text, quiet, ctx)) {
                leg.path.manual_length = *dist;
            } else if (auto dur = friendly::parse_duration(text, rd.d, ctx + ".manual")) {
                leg.path.manual_time = *dur;
            } else {
                ok = false;
            }
        }
        if (lj.contains("turn")) {
            if (const auto t = friendly::parse_turn(lj["turn"].get<std::string>(), rd.d, ctx + ".turn")) leg.turn = *t;
            else ok = false;
        }
        if (lj.contains("until") && lj["until"].is_string() && has_altitude_termination(leg.type)) {
            if (auto ws = rd.altitude_windows(lj["until"], ctx + ".until")) {
                for (const AltitudeWindow& w : *ws) ok = add_altitude_window(leg, w, rd.d) && ok;
            } else {
                ok = false;
            }
        }
        if (used_magnetic && !lj.contains("magnetic_variation") && !route.contains("magnetic_variation") &&
            !root.contains("magnetic_variation") && !(nav && nav->declination) && !warned_variation) {
            rd.d.warning("schema.magnetic_variation",
                         "magnetic courses without a magnetic_variation (scenario, route, leg or navaid declination) "
                         "are taken as true",
                         ctx);
            warned_variation = true;
        }
        return ok;
    }
};

}  // namespace

int auto_flap_detent(const Problem& problem) {
    Problem p = problem;
    const AircraftModel& ac = p.aircraft;
    int first_feasible = -1;
    for (int det = 0; det < ac.detent_count(); ++det) {
        p.initial.flap_detent = det;
        Diagnostics local;
        const auto x = make_initial_state(p, local);
        if (!x) continue;  // lift, VFE or trim not possible in this detent
        if (first_feasible < 0) first_feasible = det;
        StageContext ctx;
        prepare_stage(p.initial.elapsed, *x, p.epoch_unix, ac, *p.weather, p.model, ctx);
        if (ctx.air.cas >= min_operating_cas(ctx, ac) + 5.0 * units::kt) return det;
    }
    // No detent leaves the 5 kt preference margin: the cleanest legal one, or none.
    return first_feasible;
}

double plan_fuel(const Problem& problem, const ProfileParams& baseline, const SimSettings& rollout,
                 Diagnostics* diags) {
    Problem p = problem;
    const AircraftModel& ac = p.aircraft;
    const double cap = std::max(0.0, std::min(ac.max_fuel, ac.mtow - p.initial.zero_fuel_mass));
    const double reserves = p.reserve.final_reserve + p.reserve.burn_gate_to_landing;
    auto note = [&](bool error, const std::string& msg) {
        if (diags) {
            if (error) diags->error("initial.fuel_plan", msg, "initial.fuel");
            else diags->warning("initial.fuel_plan", msg, "initial.fuel");
        }
    };
    // First guess: 1 kg per NM per 12.5 t of mass, then the model's own burn.
    const double s0 = p.route.nearest(p.initial.position).station;
    const double dist_nm = std::max(0.0, p.route.length() - s0) / units::nm;
    double fuel = std::min(cap, reserves + dist_nm * (p.initial.zero_fuel_mass + reserves) / 12500.0);
    for (int it = 0; it < 4; ++it) {
        p.initial.fuel = fuel;
        const Trajectory t = simulate(p, baseline, rollout);
        if (t.status == RunStatus::FuelExhausted) {
            if (fuel >= cap - 1.0) {
                note(true, "the tanks (capacity and MTOW) cannot carry the burn to the end");
                return cap;
            }
            fuel = cap;  // starved: retry with all the fuel the aircraft can take
            continue;
        }
        if (!t.reached_gate()) {
            note(false, "the planned baseline did not reach the end (" + std::string(to_string(t.status)) +
                            "); fuel is the estimate, not the model's burn");
            return fuel;
        }
        const double planned = 1.05 * t.fuel_used + reserves;
        if (planned > cap) {
            note(true, "burn to the end plus reserves (" + std::to_string(std::lround(planned)) +
                           " kg) exceeds what the tanks and MTOW allow (" + std::to_string(std::lround(cap)) + " kg)");
            return cap;
        }
        if (std::abs(planned - fuel) < 5.0) return planned;
        fuel = planned;
    }
    return fuel;
}

std::optional<Scenario> parse_scenario_json(const std::string& text, const std::string& base_dir, Diagnostics& d) {
    json root;
    try {
        root = json::parse(text);
    } catch (const json::parse_error& e) {
        d.error("schema.parse", e.what(), "scenario");
        return std::nullopt;
    }
    if (root.value("schema", std::string()) != "strangetide.scenario/1") {
        d.error("schema.version", "expected schema 'strangetide.scenario/1'", "scenario");
        return std::nullopt;
    }
    Reader rd{d, {}, 0.0};
    Scenario sc;
    sc.name = root.value("name", std::string("scenario"));
    Problem& p = sc.problem;
    const std::size_t first_diag = d.items().size();
    auto failed = [&]() {
        for (std::size_t i = first_diag; i < d.items().size(); ++i) {
            if (d.items()[i].severity == Severity::Error) return true;
        }
        return false;
    };
    auto resolve = [&](const std::string& rel) {
        const std::filesystem::path path(rel);
        return path.is_absolute() ? rel : (std::filesystem::path(base_dir) / path).string();
    };

    // Epoch
    p.epoch_unix = parse_utc(root.value("epoch", std::string()));
    if (std::isnan(p.epoch_unix)) d.error("schema.epoch", "epoch must be 'YYYY-MM-DDTHH:MM:SSZ'", "scenario.epoch");
    rd.epoch = p.epoch_unix;

    // Aircraft
    const std::string ac = root.value("aircraft", std::string("synthetic"));
    if (ac == "synthetic") {
        p.aircraft = make_synthetic_twinjet();
    } else if (ac == "b737-800-prior") {
        p.aircraft = make_b737_800_prior();
    } else if (auto a = load_aircraft_file(resolve(ac), d)) {
        p.aircraft = std::move(*a);
    }

    // Altimetry: QNH and the transition altitude (FL at or above it, QNH below).
    p.qnh = rd.q(root, "qnh", Dimension::Pressure, "scenario", true).value_or(phys::p0);
    rd.dc.qnh = p.qnh;
    const json no_route = json::object();
    const json& r = root.contains("route") && root["route"].is_object() ? root["route"] : no_route;
    if (auto ta = rd.q(root, "transition_altitude", Dimension::Length, "scenario", true)) {
        rd.dc.transition_altitude = *ta;
    } else if (auto ta2 = rd.q(r, "transition_altitude", Dimension::Length, "route", true)) {
        rd.dc.transition_altitude = *ta2;
    }

    // Constraint tolerances (AT forms) and the hard/soft policy.
    if (auto v = rd.q(root, "altitude_tolerance", Dimension::Length, "scenario", true)) rd.dc.at_tolerance = *v;
    if (auto v = rd.elapsed(root, "rta_tolerance", "scenario")) rd.rta_tolerance = *v;
    if (root.contains("constraints")) {
        const json& cj = root["constraints"];
        if (cj.contains("soft") && cj["soft"].is_array()) {
            for (const auto& k : cj["soft"]) {
                const std::string kind = k.get<std::string>();
                if (kind == "rta" || kind == "time") {
                    p.soft.time = true;
                } else if (kind == "altitude") {
                    p.soft.altitude = true;
                } else if (kind == "speed") {
                    p.soft.speed = true;
                } else {
                    d.error("schema.constraints", "soft constraints are rta, altitude or speed, not '" + kind + "'",
                            "constraints.soft");
                }
            }
        }
        if (cj.contains("weights")) {  // {"rta": {"w": kg per unit^2, "a": units}, ...}
            const json& wj = cj["weights"];
            auto weights = [&](const char* key, double& w, double& a) {
                if (!wj.contains(key)) return;
                w = wj[key].value("w", w);
                a = wj[key].value("a", a);
            };
            weights("rta", p.soft.w_time, p.soft.a_time);
            weights("altitude", p.soft.w_altitude, p.soft.a_altitude);
            weights("speed", p.soft.w_speed, p.soft.a_speed);
        }
    }

    // Weather
    {
        const json& w = root.contains("weather") ? root["weather"] : json::object();
        const double msl = rd.q(w, "msl_pressure", Dimension::Pressure, "weather", true).value_or(p.qnh);
        const double dt = rd.q(w, "isa_deviation", Dimension::TemperatureDelta, "weather", true).value_or(0.0);
        const double geoid = rd.q(w, "geoid_undulation", Dimension::Length, "weather", true).value_or(0.0);
        std::vector<WindLayer> layers;
        if (w.contains("wind") && w["wind"].is_array()) {
            for (const auto& l : w["wind"]) {
                const auto h = rd.q(l, "altitude", Dimension::Length, "weather.wind");
                const auto from = rd.angle_deg(l, "from", "weather.wind", false);
                const auto spd = rd.q(l, "speed", Dimension::Speed, "weather.wind");
                if (h && from && spd) layers.push_back(wind_from(*h, *from, *spd));
            }
        }
        auto cw = std::make_shared<ColumnWeather>(atmosphere::AtmosphereColumn(msl, dt), layers, geoid);
        cw->set_version("scenario-column-weather/1");
        p.weather = cw;
    }

    // A scenario- or route-level magnetic variation (unsuffixed courses, headings
    // and radials are then magnetic everywhere).
    {
        PathLegReader mv{rd, root, r};
        if (auto v = mv.variation(r, "route")) rd.declared_variation = v;
        else if (auto v2 = mv.variation(root, "scenario")) rd.declared_variation = v2;
    }

    // Route
    FlightPlan plan;
    if (!root.contains("route") || !root["route"].is_object()) {
        d.error("schema.missing", "route section is required", "scenario.route");
        return std::nullopt;
    }
    if (r.contains("airac")) {
        airac::RouteRequest req;
        req.route = r.value("route", std::string());
        req.arrival_airport = r.value("arrival", std::string());
        req.star = r.value("star", std::string());
        req.star_transition = r.value("star_transition", std::string());
        req.runway = r.value("runway", std::string());
        req.approach = r.value("approach", std::string());
        req.approach_transition = r.value("approach_transition", std::string());
        req.gate_fix = r.value("gate_fix", std::string());
        req.allow_airway_reversal = r.value("allow_airway_reversal", false);
        req.departure_airport = r.value("departure", std::string());
        req.departure_runway = r.value("departure_runway", std::string());
        req.sid = r.value("sid", std::string());
        req.sid_transition = r.value("sid_transition", std::string());
        req.missed_approach = r.value("missed_approach", false);
        {
            PathLegReader mv{rd, root, r};
            if (auto v = mv.variation(r, "route")) req.magnetic_variation_deg = v;
            else if (auto v2 = mv.variation(root, "scenario")) req.magnetic_variation_deg = v2;
        }
        req.qnh = p.qnh;
        req.transition_altitude_ft = rd.dc.transition_altitude / units::ft;
        // STRANGETIDE_AIRAC_DIR (environment) overrides the scenario's path: one
        // licensed cycle shared by several checkouts.
        const std::string airac_env = environment_value("STRANGETIDE_AIRAC_DIR");
        const std::string airac_dir = !airac_env.empty() ? airac_env : resolve(r["airac"].get<std::string>());
        const auto db = airac::Database::load(airac_dir, d);
        if (!db) return std::nullopt;
        auto built = airac::build_flight_plan(*db, req, d);
        if (!built) return std::nullopt;
        plan = std::move(*built);
    } else if (r.contains("legs") && r["legs"].is_array()) {
        plan.id = sc.name;
        int i = 0;
        PathLegReader paths{rd, root, r};
        for (const auto& lj : r["legs"]) {
            PlanLeg leg;
            const std::string ctx = "route.legs[" + std::to_string(i) + "]";
            leg.type = lj.contains("type") ? parse_leg_type(lj["type"].get<std::string>())
                                           : PathLegReader::infer(lj, i == 0);
            if (leg.type == LegType::Unknown) {
                d.error("schema.leg_type", "unknown path terminator '" + lj.value("type", std::string()) + "'", ctx);
            }
            const bool has_fix = ends_at_fix(leg.type) || starts_at_fix(leg.type) || leg.type == LegType::PI;
            leg.fix_ident = lj.value("fix", has_fix ? std::string("WPT") + std::to_string(i) : std::string());
            leg.id = "LEG " + std::to_string(i) + (leg.fix_ident.empty() ? " " + std::string(to_string(leg.type))
                                                                           : " " + leg.fix_ident);
            if (lj.contains("position")) {
                if (auto pos = rd.position(lj["position"], ctx + ".position", nullptr)) leg.fix = *pos;
            } else if (lj.contains("lat") || lj.contains("lon")) {
                leg.fix = {lj.value("lat", 0.0), lj.value("lon", 0.0)};
            } else if (has_fix) {
                // A fix already on the route, by identifier (never a silent 0,0).
                bool found = false;
                for (auto it = plan.legs.rbegin(); it != plan.legs.rend() && lj.contains("fix"); ++it) {
                    if (it->fix_ident == leg.fix_ident &&
                        (ends_at_fix(it->type) || starts_at_fix(it->type) || it->type == LegType::PI)) {
                        leg.fix = it->fix;
                        found = true;
                        break;
                    }
                }
                if (!found) {
                    d.error("schema.position",
                            "leg " + leg.fix_ident + " needs a position, or the identifier of a fix earlier on the route",
                            ctx);
                }
            }
            leg.fly_over = lj.value("fly_over", false);
            leg.source = "user";
            if (auto c = rd.distance(lj, "corridor", ctx)) leg.corridor_half_width = *c;
            // Final-approach vertical path angle flown down to this fix ("3 deg", 3.0, -3.0).
            if (auto va = rd.angle_deg(lj, "vertical_angle", ctx)) {
                if (std::abs(*va) > 0.5 && std::abs(*va) < 10.0) {
                    leg.vertical_angle = std::abs(*va) * units::deg;
                } else {
                    d.error("schema.vertical_angle", "vertical_angle must be between 0.5 and 10 degrees",
                            ctx + ".vertical_angle");
                }
            }
            rd.restrictions(lj, leg, ctx);
            paths.read(lj, leg, plan, ctx);
            plan.legs.push_back(leg);
            if (lj.contains("hold")) {
                const PlanLeg* prev = plan.legs.size() > 1 ? &plan.legs[plan.legs.size() - 2] : nullptr;
                if (auto hl = rd.hold_leg(lj["hold"], plan.legs.back(), prev, ctx + ".hold")) {
                    plan.legs.push_back(std::move(*hl));
                }
            }
            ++i;
        }
    } else {
        d.error("schema.route", "route needs either 'airac' with a route request or inline 'legs'", "scenario.route");
        return std::nullopt;
    }
    // Holds and RTAs by fix identifier (any route kind).
    if (root.contains("holds") && root["holds"].is_array()) {
        int i = 0;
        for (const auto& hj : root["holds"]) {
            insert_hold(plan, hj, hj.value("fix", std::string()), rd, "holds[" + std::to_string(i++) + "]");
        }
    }
    if (root.contains("rta") && root["rta"].is_array()) {
        for (const auto& rj : root["rta"]) {
            const std::string fix = rj.value("fix", std::string());
            bool found = false;
            for (auto& leg : plan.legs) {
                if (leg.fix_ident != fix || leg.hold) continue;
                rd.restrictions(json{{"rta", rj.contains("time") ? rj["time"] : rj}}, leg, "rta." + fix);
                found = true;
                break;
            }
            if (!found) d.error("schema.rta", "RTA fix " + fix + " is not on the route", "rta");
        }
    }
    CompileOptions co;
    bool design_speed_given = false;
    if (root.contains("compile")) {
        const json& c = root["compile"];
        if (auto v = rd.q(c, "design_ground_speed", Dimension::Speed, "compile", true)) {
            co.design_ground_speed = *v;
            design_speed_given = true;
        }
        if (auto v = rd.q(c, "design_bank", Dimension::Angle, "compile", true)) co.design_bank = *v;
        if (auto v = rd.distance(c, "manual_termination", "compile")) co.manual_termination_distance = *v;
    }
    // First estimate of altitude terminations (CA/FA/VA) from the initial altitude.
    if (root.contains("initial") && root["initial"].is_object() && root["initial"].contains("altitude")) {
        Diagnostics quiet;
        Reader pre{quiet, rd.dc, rd.epoch};
        if (auto a = pre.altitude(root["initial"], "altitude", "initial", true)) co.start_altitude_estimate = a->value;
    }
    if (failed()) return std::nullopt;

    // End of the run: a route fix, or any position along the route.
    const json no_end = json::object();
    const json& end = root.contains("end") ? root["end"] : no_end;
    {
        std::string end_fix;
        std::optional<geo::LatLon> end_pos;
        auto from_text = [&](const std::string& s) {
            for (const PlanLeg& l : plan.legs) {
                if (l.fix_ident == s) {
                    end_fix = s;
                    return;
                }
            }
            end_pos = rd.position(json(s), "end", nullptr);
        };
        if (end.is_string()) {
            from_text(end.get<std::string>());
        } else if (end.is_object()) {
            if (end.contains("fix")) from_text(end["fix"].get<std::string>());
            if (end.contains("position")) end_pos = rd.position(end["position"], "end.position", nullptr);
        }
        if (!end_fix.empty()) {
            int idx = -1;
            for (int k = static_cast<int>(plan.legs.size()) - 1; k >= 0; --k) {
                if (plan.legs[static_cast<std::size_t>(k)].fix_ident == end_fix) {
                    idx = k;  // the last occurrence (a hold at the fix is included)
                    break;
                }
            }
            plan = truncate_plan_after(plan, idx);
        } else if (end_pos) {
            auto full = compile_plan(plan, co, d);
            if (!full) return std::nullopt;
            double off = 0;
            auto cut = truncate_plan_at(*full, *end_pos, end.is_object() ? end.value("ident", std::string("END"))
                                                                         : std::string("END"),
                                        d, &off);
            if (!cut) return std::nullopt;
            if (off > 2 * units::nm) {
                d.warning("plan.end_off_route",
                          "end position is " + std::to_string(off / units::nm) + " NM from the route; the run ends abeam it",
                          "end");
            }
            plan = std::move(*cut);
        }
    }
    if (failed()) return std::nullopt;
    // Without a declared design speed, a geometry that does not fit the default
    // turn radius is retried at lower design speeds (terminal routes with short
    // legs); the prediction below then sizes every turn from its own speed.
    std::optional<CompiledRoute> route;
    {
        Diagnostics attempt;
        route = compile_plan(plan, co, attempt);
        for (double gs_kt : {200.0, 160.0, 130.0}) {
            if (route || design_speed_given) break;
            Diagnostics retry;
            CompileOptions lower = co;
            lower.design_ground_speed = gs_kt * units::kt;
            // Procedure legs carry their own design speeds (AIRAC builder): cap them too.
            FlightPlan capped = plan;
            for (PlanLeg& l : capped.legs) {
                if (l.design_ground_speed && *l.design_ground_speed > lower.design_ground_speed) {
                    l.design_ground_speed = lower.design_ground_speed;
                }
            }
            if ((route = compile_plan(capped, lower, retry))) {
                plan = std::move(capped);
                co = lower;
                d.info("compile.design_speed", "turns sized at " + std::to_string(static_cast<int>(gs_kt)) +
                                                   " kt to fit the route geometry before prediction", "compile");
            }
        }
        if (!route) {
            d.append(attempt);
            return std::nullopt;
        }
        for (const Diagnostic& x : attempt.items()) {
            if (x.severity != Severity::Error) d.add(x.severity, x.code, x.message, x.source_id);
        }
    }
    p.route = std::move(*route);
    if (root.contains("weather") && root["weather"].contains("grib")) {
        if (!attach_gridded_weather(root["weather"], base_dir, p, d)) return std::nullopt;
    }

    // Initial state: position, altitude and airspeed are enough.
    if (!root.contains("initial")) {
        d.error("schema.missing", "initial section is required", "scenario.initial");
        return std::nullopt;
    }
    const json& in = root["initial"];
    bool fuel_given = false;
    std::string flap_name = "auto";
    {
        if (in.contains("position")) {
            if (auto pos = rd.position(in["position"], "initial.position", &p.route.plan())) p.initial.position = *pos;
        } else {
            p.initial.position = p.route.plan().legs.front().fix;
        }
        if (auto a = rd.altitude(in, "altitude", "initial", false, "altitude_datum")) {
            p.initial.altitude = a->value;
            p.initial.altitude_datum = a->datum;
        }
        if (auto s = rd.speed(in, "speed", "initial")) {
            p.initial.speed = s->value;
            p.initial.speed_basis = s->basis;
        }
        if (auto v = rd.vertical_speed(in, "vertical_speed", "initial")) p.initial.vertical_speed = *v;
        if (auto v = rd.course_deg(in, "heading", "initial")) p.initial.heading_deg = *v;
        const AircraftModel& acm = p.aircraft;
        if (auto v = rd.q(in, "zero_fuel_mass", Dimension::Mass, "initial", true)) {
            p.initial.zero_fuel_mass = *v;
        } else {
            p.initial.zero_fuel_mass = acm.oew + 0.6 * (acm.mzfw - acm.oew);
            d.info("initial.default_mass",
                   "zero-fuel mass not given: OEW + 60 % of the maximum payload = " +
                       std::to_string(std::lround(p.initial.zero_fuel_mass)) + " kg",
                   "initial.zero_fuel_mass");
        }
        if (auto v = rd.q(in, "fuel", Dimension::Mass, "initial", true)) {
            p.initial.fuel = *v;
            fuel_given = true;
        } else {  // provisional, replaced by the planned fuel below
            p.initial.fuel = std::min(acm.max_fuel, std::max(0.0, acm.mtow - p.initial.zero_fuel_mass)) * 0.5;
        }
        flap_name = in.value("flap", std::string("auto"));
        p.initial.gear_down = in.value("gear_down", false);
    }

    // End conditions ("gate"), from "gate" and/or the "end" object.
    std::optional<bool> landing, speedbrake_retracted;
    auto read_gate = [&](const json& g, const std::string& ctx) {
        if (g.contains("altitude")) {
            if (auto ws = rd.altitude_windows(g["altitude"], ctx + ".altitude")) {
                if (ws->size() != 1) {
                    d.error("schema.gate", "the end altitude must be a window in one datum", ctx + ".altitude");
                } else {
                    p.gate.altitude = ws->front();
                }
            }
        }
        if (g.contains("speed")) p.gate.speed = rd.speed_window(g["speed"], ctx + ".speed");
        if (g.contains("flap")) {
            p.gate.min_flap_detent = p.aircraft.detent_index(g["flap"].get<std::string>());
            if (p.gate.min_flap_detent < 0) d.error("schema.reference", "unknown flap detent", ctx + ".flap");
        }
        if (g.contains("gear_down")) p.gate.gear_down = g["gear_down"].get<bool>();
        if (auto v = rd.distance(g, "passage_tolerance", ctx)) p.gate.passage_tolerance = *v;
        if (g.contains("landing")) landing = g["landing"].get<bool>();
        if (g.contains("speedbrake_retracted")) speedbrake_retracted = g["speedbrake_retracted"].get<bool>();
    };
    if (root.contains("gate")) read_gate(root["gate"], "gate");
    if (end.is_object()) read_gate(end, "end");
    // Approach-gate checks (landing mass, speedbrake stowed) apply to an end that
    // is an approach gate (it requires a flap detent or the gear), not to a
    // partial end in flight, unless stated.
    p.gate.landing = landing.value_or(configuration_required(p));
    p.gate.speedbrake_retracted = speedbrake_retracted.value_or(configuration_required(p));
    if (root.contains("reserve")) {
        const json& rv = root["reserve"];
        if (auto v = rd.q(rv, "final_reserve", Dimension::Mass, "reserve", true)) p.reserve.final_reserve = *v;
        if (auto v = rd.q(rv, "burn_gate_to_landing", Dimension::Mass, "reserve", true)) {
            p.reserve.burn_gate_to_landing = *v;
        }
    }
    p.config_sequences = default_config_sequences(p.aircraft);
    if (failed()) return std::nullopt;

    // Initial flap detent: named, or the cleanest one the initial speed allows.
    auto choose_flap = [&](bool report) {
        p.initial.flap_detent = auto_flap_detent(p);
        if (p.initial.flap_detent < 0) {
            d.error("initial.auto_flap", "no flap detent gives a feasible initial state at this speed and mass",
                    "initial.flap");
            p.initial.flap_detent = 0;
        } else if (report && p.initial.flap_detent > 0) {
            d.info("initial.auto_flap",
                   "initial flap " + p.aircraft.flaps[static_cast<std::size_t>(p.initial.flap_detent)].name +
                       " chosen for the initial speed",
                   "initial.flap");
        }
    };
    if (flap_name == "auto") {
        choose_flap(fuel_given);  // without a fuel load, the choice is redone at the planned fuel
    } else {
        p.initial.flap_detent = p.aircraft.detent_index(flap_name);
        if (p.initial.flap_detent < 0) d.error("schema.reference", "unknown flap detent " + flap_name, "initial.flap");
    }

    // Profile (baseline schedule); everything absent is planned.
    ProfileParams& base = sc.baseline;
    std::optional<double> tod_dist, decel_dist;
    bool auto_cruise = true;
    if (root.contains("profile")) {
        const json& pr = root["profile"];
        if (auto a = rd.altitude(pr, "cruise_altitude", "profile", true)) {
            base.cruise_pressure_altitude = pressure_altitude_of(p, a->value, a->datum, a->setting);
            auto_cruise = false;
        }
        if (auto m = rd.mach(pr, "cruise_mach", "profile", base.cruise_mach)) base.cruise_mach = *m;
        if (auto m = rd.mach(pr, "descent_mach", "profile", base.cruise_mach)) base.descent_mach = *m;
        if (auto m = rd.mach(pr, "climb_mach", "profile", base.cruise_mach)) base.climb_mach = *m;
        if (auto v = rd.q(pr, "descent_cas", Dimension::Speed, "profile", true)) base.descent_cas = *v;
        if (auto v = rd.q(pr, "climb_cas", Dimension::Speed, "profile", true)) base.climb_cas = *v;
        if (auto v = rd.q(pr, "approach_ias", Dimension::Speed, "profile", true)) base.approach_ias = *v;
        tod_dist = rd.distance(pr, "tod_distance_to_gate", "profile");
        decel_dist = rd.distance(pr, "decel_distance_to_gate", "profile");
        base.config_sequence = pr.value("config_sequence", 0);
        if (pr.contains("descent_mode")) {
            const std::string mode = pr["descent_mode"].is_string() ? pr["descent_mode"].get<std::string>() : "";
            if (mode == "path") {
                base.descent_mode = DescentMode::Path;
            } else if (mode == "speed") {
                base.descent_mode = DescentMode::Speed;
            } else {
                d.error("schema.descent_mode", "descent_mode is \"path\" or \"speed\"", "profile.descent_mode");
            }
        }
        if (base.descent_mode == DescentMode::Path && (tod_dist || decel_dist)) {
            d.info("profile.path_mode",
                   "tod_distance_to_gate / decel_distance_to_gate apply to the speed descent mode; the VNAV path "
                   "computes its own top of descent and deceleration point",
                   "profile");
        }
    } else {
        base.descent_mach = base.cruise_mach;
        base.climb_mach = base.cruise_mach;
    }
    // Speed rules: cumulative persistence ("procedures" | "all" | "none") and the
    // regulatory limit ({"ias", "below"} or "none"; raised to Vmin clean + 5 kt
    // for an aircraft whose minimum clean speed exceeds it).
    {
        const std::string persist = root.value("speed_persistence", std::string("procedures"));
        if (persist != "procedures" && persist != "all" && persist != "none") {
            d.error("schema.speed_persistence", "speed_persistence is procedures, all or none", "speed_persistence");
        }
        base.persist_procedure_speed_limits = persist != "none";
        base.persist_all_speed_limits = persist == "all";
        if (root.contains("speed_limit")) {
            const json& sl = root["speed_limit"];
            if (sl.is_string() && sl.get<std::string>() == "none") {
                base.speed_limit_ias = 0;
            } else if (sl.is_object()) {
                if (auto s = rd.speed(sl, "ias", "speed_limit", true)) base.speed_limit_ias = s->value;
                // The limit altitude is compared on QNH: a flight level is converted at
                // the scenario QNH; MSL/ellipsoidal heights are not supported here.
                if (auto a = rd.altitude(sl, "below", "speed_limit", true)) {
                    if (a->datum == AltitudeDatum::Qnh) {
                        base.speed_limit_altitude = atmosphere::baro_altitude(
                            atmosphere::pressure_at_baro_altitude(a->value, a->setting), p.qnh);
                    } else if (a->datum == AltitudeDatum::PressureAltitude) {
                        base.speed_limit_altitude =
                            atmosphere::baro_altitude(atmosphere::isa_pressure(a->value), p.qnh);
                    } else {
                        d.error("schema.speed_limit", "the speed-limit altitude must be QNH or a flight level",
                                "speed_limit.below");
                    }
                }
            }
        }
    }
    if (failed()) return std::nullopt;
    VerticalPlan vp;
    auto plan_vertical = [&]() {
        const double s_gate = gate_station(p);
        vp = plan_vertical_profile(p, base, auto_cruise, decel_dist.value_or(30 * units::nm), 8 * units::nm);
        base.cruise_pressure_altitude = vp.cruise_pressure_altitude;
        base.tod_station = tod_dist ? s_gate - *tod_dist : vp.tod_station;
        base.decel_station = decel_dist ? s_gate - *decel_dist : vp.decel_station;
    };
    plan_vertical();
    sc.optimizer = default_optimizer_settings();

    // Without a declared design ground speed, size each fix's turn as an FMS
    // does: from the ground speed predicted there (one baseline rollout), with
    // 10 % + 10 kt margin for the optimizer's speed changes.
    //
    // Performance-dependent terminations (CA/FA/VA altitude, heading-leg drift)
    // are resolved the same way: compiled at a predicted point, flown, moved to
    // where the condition actually happened, recompiled - to a fixed point.
    bool conditional = false;
    for (const PlanLeg& l : plan.legs) conditional = conditional || has_altitude_termination(l.type) || is_heading_leg(l.type);
    double resolution_tol = 0.1 * units::nm;
    constexpr double kDriftTol = 0.5;  // deg
    constexpr int kMaxResolution = 6;
    // Moves each conditional termination to where the prediction met it;
    // returns whether anything moved beyond the tolerance.
    auto resolve_terminations = [&](const Trajectory& t, double& worst_nm, double& worst_drift, int& count) {
        worst_nm = 0;
        worst_drift = 0;
        count = 0;
        bool moved = false;
        for (const CrossingRecord& c : t.crossings) {
            if (c.leg_index < 0 || c.leg_index >= static_cast<int>(plan.legs.size())) continue;
            PlanLeg& leg = plan.legs[static_cast<std::size_t>(c.leg_index)];
            const PlanLeg& used = p.route.plan().legs[static_cast<std::size_t>(c.leg_index)];
            if (has_altitude_termination(leg.type) && std::isfinite(c.termination_offset)) {
                ++count;
                const double now = used.path.resolved_length.value_or(0.0);
                const double next = std::max(co.min_conditional_length, now - c.termination_offset);
                resolution_tol = std::min(resolution_tol, leg.path.termination_tolerance);
                worst_nm = std::max(worst_nm, std::abs(next - now) / units::nm);
                leg.path.resolved_length = next;
                moved = moved || std::abs(next - now) > leg.path.termination_tolerance;
            }
            if (is_heading_leg(leg.type) && std::isfinite(c.mean_drift_deg)) {
                ++count;
                worst_drift = std::max(worst_drift, std::abs(c.mean_drift_deg - used.path.drift_deg));
                leg.path.drift_deg = c.mean_drift_deg;
                moved = moved || std::abs(c.mean_drift_deg - used.path.drift_deg) > kDriftTol;
            }
        }
        return moved;
    };
    // Resolution rollouts after the first are cut 2 minutes after the last
    // conditional leg: the flight up to it is the same rollout.
    int last_conditional = -1;
    for (std::size_t k = 0; k < plan.legs.size(); ++k) {
        if (has_altitude_termination(plan.legs[k].type) || is_heading_leg(plan.legs[k].type)) {
            last_conditional = static_cast<int>(k);
        }
    }
    double t_last_conditional = kInf;
    auto prediction = [&](bool full) {
        auto seen = [&](const Trajectory& t) {
            for (const CrossingRecord& c : t.crossings) {
                if (c.leg_index == last_conditional) {
                    t_last_conditional = c.t;
                    return true;
                }
            }
            return false;
        };
        if (!full && std::isfinite(t_last_conditional)) {
            SimSettings cut = sc.optimizer.rollout;
            cut.max_duration = std::min(cut.max_duration, t_last_conditional + 120.0);
            Trajectory t = simulate(p, base, cut);
            if (seen(t)) return t;
        }
        Trajectory t = simulate(p, base, sc.optimizer.rollout);
        seen(t);
        return t;
    };
    struct Resolution {
        int rollouts = 0;
        bool converged = false;
        double worst_nm = 0, worst_drift = 0;
        int resolved = 0;
        std::string status;
    };
    // Fly, move each termination to where it happened, recompile: until nothing
    // moves beyond the tolerances or the rollout budget is spent.
    auto iterate = [&](Resolution& rs, int budget) {
        while (!rs.converged && rs.rollouts < budget) {
            const Trajectory t = prediction(false);
            ++rs.rollouts;
            rs.status = std::string(to_string(t.status));
            if (!resolve_terminations(t, rs.worst_nm, rs.worst_drift, rs.resolved)) {
                rs.converged = true;
                break;
            }
            Diagnostics attempt;
            auto again = compile_plan(plan, co, attempt);
            if (!again) {
                d.warning("compile.termination", "the route with the resolved terminations does not compile: " +
                                                     (attempt.first_error() ? attempt.first_error()->message : ""),
                          "compile");
                return;
            }
            p.route = std::move(*again);
            if (in.contains("position")) {
                if (auto pos = rd.position(in["position"], "initial.position", &p.route.plan())) p.initial.position = *pos;
            }
            plan_vertical();
        }
    };
    // When the fuel is to be planned, resolve at the planned mass, not at the
    // provisional half tank (the climb gradient, and so every altitude
    // termination, depends on it).
    if (conditional && !fuel_given) {
        p.initial.fuel = plan_fuel(p, base, sc.optimizer.rollout, nullptr);
        if (flap_name == "auto") choose_flap(false);
    }
    Resolution rs;
    if (!design_speed_given || conditional) {
        Trajectory pred = prediction(true);
        bool changed = false;
        double worst_nm = 0, worst_drift = 0;
        int resolved = 0;
        if (conditional) changed = resolve_terminations(pred, worst_nm, worst_drift, resolved);
        if (!design_speed_given) {
            for (const CrossingRecord& c : pred.crossings) {
                if (c.leg_index < 0 || c.leg_index >= static_cast<int>(plan.legs.size())) continue;
                PlanLeg& leg = plan.legs[static_cast<std::size_t>(c.leg_index)];
                if (leg.hold) continue;
                // Tighter or wider than the default: each turn from its own predicted speed.
                const double gs = std::max(120 * units::kt, 1.1 * c.ground_speed + 10 * units::kt);
                const double current = leg.design_ground_speed.value_or(co.design_ground_speed);
                if (std::abs(gs - current) > 1.0) {
                    leg.design_ground_speed = gs;
                    changed = true;
                }
            }
        }
        std::optional<CompiledRoute> sized;
        if (changed) {
            Diagnostics attempt;
            sized = compile_plan(plan, co, attempt);
            if (!sized) {
                d.warning("compile.predicted_speed", "turns sized from the predicted speeds do not fit the route; "
                                                     "keeping the first sizing", "compile");
                if (conditional) {
                    // Keep the first sizing but still move the conditional terminations.
                    for (std::size_t k = 0; k < plan.legs.size(); ++k) {
                        plan.legs[k].design_ground_speed = p.route.plan().legs[k].design_ground_speed;
                    }
                    Diagnostics again;
                    sized = compile_plan(plan, co, again);
                }
            }
        }
        if (sized) {
            p.route = std::move(*sized);
            if (in.contains("position")) {
                if (auto pos = rd.position(in["position"], "initial.position", &p.route.plan())) p.initial.position = *pos;
            }
            plan_vertical();
            if (!design_speed_given) {
                d.info("compile.predicted_speed", "fix transitions sized from the predicted ground speed at each fix",
                       "compile");
            }
        }
        if (conditional) {
            // Fixed point: fly, move each termination to where it happened, recompile.
            rs.rollouts = 1;
            rs.converged = !changed;
            rs.worst_nm = worst_nm;
            rs.worst_drift = worst_drift;
            rs.resolved = resolved;
            rs.status = std::string(to_string(pred.status));
            if (sized) iterate(rs, kMaxResolution);
        }
    }
    if (auto_cruise || !tod_dist) d.info("profile.vnav", vp.note, "profile");

    if (root.contains("optimizer")) {
        const json& o = root["optimizer"];
        sc.optimizer.bounds.mach_min = o.value("mach_min", sc.optimizer.bounds.mach_min);
        sc.optimizer.bounds.mach_max = o.value("mach_max", sc.optimizer.bounds.mach_max);
        sc.optimizer.bounds.mach_grid = o.value("mach_grid", sc.optimizer.bounds.mach_grid);
        if (auto v = rd.q(o, "time_cost", Dimension::MassFlow, "optimizer", true)) p.time_cost = *v;
        if (auto v = rd.q(o, "time_budget", Dimension::Time, "optimizer", true)) sc.optimizer.time_budget = *v;
    }

    // Fuel: planned from the model's own burn when not given.
    if (!fuel_given) {
        p.initial.fuel = plan_fuel(p, base, sc.optimizer.rollout, &d);
        d.info("initial.planned_fuel",
               "fuel not given: planned " + std::to_string(std::lround(p.initial.fuel)) +
                   " kg (burn to the end + 5 %, final reserve, gate-to-landing burn)",
               "initial.fuel");
        if (flap_name == "auto") choose_flap(true);  // flaps reconciled with the planned mass
        // The final plan differs a little from the provisional one: the
        // terminations must still hold at the final mass.
        if (conditional && rs.converged) {
            rs.converged = false;
            iterate(rs, rs.rollouts + 3);
        }
    }
    if (conditional) {
        std::ostringstream os;
        os.setf(std::ios::fixed);
        os.precision(3);
        os << rs.resolved << " conditional terminations (altitude, heading drift) resolved by " << rs.rollouts
           << " prediction rollout(s); last change " << rs.worst_nm << " NM, " << rs.worst_drift << " deg drift";
        if (rs.resolved == 0) {
            d.warning("compile.termination",
                      "no conditional termination was reached by the prediction rollout (" + rs.status +
                          "); estimates kept",
                      "compile");
        } else if (rs.converged) {
            d.info("compile.termination", os.str(), "compile");
        } else {
            d.warning("compile.termination_not_converged", os.str() + " (tolerance " +
                                                                std::to_string(resolution_tol / units::nm) + " NM, " +
                                                                std::to_string(kDriftTol) + " deg)",
                      "compile");
        }
    }
    if (!failed() && root.contains("weather") && root["weather"].contains("grib")) {
        if (!check_gridded_flight(root["weather"], sc, d)) return std::nullopt;
    }
    if (failed()) return std::nullopt;
    return sc;
}

std::optional<Scenario> load_scenario_file(const std::string& path, Diagnostics& d) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        d.error("io.open", "cannot open scenario", path);
        return std::nullopt;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string base = std::filesystem::path(path).parent_path().string();
    return parse_scenario_json(ss.str(), base.empty() ? "." : base, d);
}

}  // namespace strangetide
