#include "strangetide/scenario.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

#include "strangetide/quantity.hpp"

namespace strangetide {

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
    b.rta = TimeWindow{1380.0, 1440.0};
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
    if (s == "FL" || s == "pressure_altitude") return AltitudeDatum::PressureAltitude;
    if (s == "QNH") return AltitudeDatum::Qnh;
    if (s == "MSL") return AltitudeDatum::Msl;
    if (s == "ELL" || s == "ellipsoidal") return AltitudeDatum::Ellipsoidal;
    return std::nullopt;
}

struct Reader {
    Diagnostics& d;

    std::optional<double> q(const json& j, const char* key, Dimension dim, const std::string& ctx, bool opt = false) {
        return read_quantity(j, key, dim, d, ctx, opt);
    }

    // {"value", "unit", "basis"}
    std::optional<std::pair<double, airdata::SpeedBasis>> speed(const json& j, const char* key, const std::string& ctx,
                                                                bool opt = false) {
        const auto it = j.find(key);
        if (it == j.end()) {
            if (!opt) d.error("schema.missing", "required speed is missing", ctx + "." + key);
            return std::nullopt;
        }
        const std::string b = it->value("basis", std::string());
        const auto basis = airdata::parse_speed_basis(b);
        if (!basis) {
            d.error("schema.speed_basis", "speed needs a basis (IAS/CAS/EAS/TAS/Mach)", ctx + "." + key);
            return std::nullopt;
        }
        const json wrap = {{"v", *it}};
        const auto v = read_quantity(wrap, "v", *basis == airdata::SpeedBasis::Mach ? Dimension::Dimensionless
                                                                                     : Dimension::Speed,
                                     d, ctx + "." + key);
        if (!v) return std::nullopt;
        return std::pair{*v, *basis};
    }

    std::optional<AltitudeWindow> altitude_window(const json& j, const std::string& ctx, double qnh) {
        AltitudeWindow w;
        const auto datum = parse_datum(j.value("datum", std::string("QNH")));
        if (!datum) {
            d.error("schema.datum", "unknown altitude datum", ctx);
            return std::nullopt;
        }
        w.datum = *datum;
        w.altimeter_setting = *datum == AltitudeDatum::Qnh ? qnh : phys::p0;
        if (auto v = q(j, "lower", Dimension::Length, ctx, true)) w.lower = *v;
        if (auto v = q(j, "upper", Dimension::Length, ctx, true)) w.upper = *v;
        if (!w.has_lower() && !w.has_upper()) {
            d.error("schema.window", "altitude window needs a lower and/or upper bound", ctx);
            return std::nullopt;
        }
        w.published = j.value("published", std::string());
        return w;
    }

    std::optional<SpeedWindow> speed_window(const json& j, const std::string& ctx) {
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
        return w;
    }
};

}  // namespace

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
    Reader rd{d};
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

    // Aircraft
    const std::string ac = root.value("aircraft", std::string("synthetic"));
    if (ac == "synthetic") {
        p.aircraft = make_synthetic_twinjet();
    } else if (ac == "b737-800-prior") {
        p.aircraft = make_b737_800_prior();
    } else if (auto a = load_aircraft_file(resolve(ac), d)) {
        p.aircraft = std::move(*a);
    }

    // Weather
    p.qnh = rd.q(root, "qnh", Dimension::Pressure, "scenario", true).value_or(phys::p0);
    {
        const json& w = root.contains("weather") ? root["weather"] : json::object();
        const double msl = rd.q(w, "msl_pressure", Dimension::Pressure, "weather", true).value_or(p.qnh);
        const double dt = rd.q(w, "isa_deviation", Dimension::TemperatureDelta, "weather", true).value_or(0.0);
        const double geoid = rd.q(w, "geoid_undulation", Dimension::Length, "weather", true).value_or(0.0);
        std::vector<WindLayer> layers;
        if (w.contains("wind") && w["wind"].is_array()) {
            for (const auto& l : w["wind"]) {
                const auto h = rd.q(l, "altitude", Dimension::Length, "weather.wind");
                const auto from = rd.q(l, "from", Dimension::Angle, "weather.wind");
                const auto spd = rd.q(l, "speed", Dimension::Speed, "weather.wind");
                if (h && from && spd) layers.push_back(wind_from(*h, *from / units::deg, *spd));
            }
        }
        auto cw = std::make_shared<ColumnWeather>(atmosphere::AtmosphereColumn(msl, dt), layers, geoid);
        cw->set_version("scenario-column-weather/1");
        p.weather = cw;
    }

    // Route
    FlightPlan plan;
    if (!root.contains("route") || !root["route"].is_object()) {
        d.error("schema.missing", "route section is required", "scenario.route");
        return std::nullopt;
    }
    const json& r = root["route"];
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
        req.qnh = p.qnh;
        if (auto ta = rd.q(r, "transition_altitude", Dimension::Length, "route", true)) {
            req.transition_altitude_ft = *ta / units::ft;
        }
        const auto db = airac::Database::load(resolve(r["airac"].get<std::string>()), d);
        if (!db) return std::nullopt;
        auto built = airac::build_flight_plan(*db, req, d);
        if (!built) return std::nullopt;
        plan = std::move(*built);
    } else if (r.contains("legs") && r["legs"].is_array()) {
        plan.id = sc.name;
        int i = 0;
        for (const auto& lj : r["legs"]) {
            PlanLeg leg;
            leg.fix_ident = lj.value("fix", std::string());
            leg.id = "LEG " + std::to_string(i) + " " + leg.fix_ident;
            leg.type = parse_leg_type(lj.value("type", std::string(i == 0 ? "IF" : "TF")));
            leg.fix = {lj.value("lat", 0.0), lj.value("lon", 0.0)};
            leg.fly_over = lj.value("fly_over", false);
            const std::string ctx = "route.legs[" + std::to_string(i) + "]";
            if (auto c = rd.q(lj, "corridor", Dimension::Length, ctx, true)) leg.corridor_half_width = *c;
            if (lj.contains("altitude")) leg.altitude = rd.altitude_window(lj["altitude"], ctx + ".altitude", p.qnh);
            if (lj.contains("speed")) leg.speed = rd.speed_window(lj["speed"], ctx + ".speed");
            plan.legs.push_back(std::move(leg));
            ++i;
        }
    } else {
        d.error("schema.route", "route needs either 'airac' with a route request or inline 'legs'", "scenario.route");
        return std::nullopt;
    }
    if (root.contains("rta") && root["rta"].is_array()) {
        for (const auto& rj : root["rta"]) {
            const std::string fix = rj.value("fix", std::string());
            bool found = false;
            for (auto& leg : plan.legs) {
                if (leg.fix_ident != fix) continue;
                TimeWindow w;
                if (auto v = rd.q(rj, "earliest", Dimension::Time, "rta." + fix, true)) w.earliest = *v;
                if (auto v = rd.q(rj, "latest", Dimension::Time, "rta." + fix, true)) w.latest = *v;
                leg.rta = w;
                found = true;
                break;
            }
            if (!found) d.error("schema.rta", "RTA fix " + fix + " is not on the route", "rta");
        }
    }
    CompileOptions co;
    if (root.contains("compile")) {
        const json& c = root["compile"];
        if (auto v = rd.q(c, "design_ground_speed", Dimension::Speed, "compile", true)) co.design_ground_speed = *v;
        if (auto v = rd.q(c, "design_bank", Dimension::Angle, "compile", true)) co.design_bank = *v;
    }
    if (failed()) return std::nullopt;
    auto route = compile_plan(plan, co, d);
    if (!route) return std::nullopt;
    p.route = std::move(*route);

    // Initial state
    if (!root.contains("initial")) {
        d.error("schema.missing", "initial section is required", "scenario.initial");
        return std::nullopt;
    }
    {
        const json& in = root["initial"];
        if (in.contains("position")) {
            p.initial.position = {in["position"].value("lat", 0.0), in["position"].value("lon", 0.0)};
        } else {
            p.initial.position = p.route.plan().legs.front().fix;
        }
        if (auto v = rd.q(in, "altitude", Dimension::Length, "initial")) p.initial.altitude = *v;
        if (const auto dt = parse_datum(in.value("altitude_datum", std::string("FL")))) p.initial.altitude_datum = *dt;
        if (auto s = rd.speed(in, "speed", "initial")) {
            p.initial.speed = s->first;
            p.initial.speed_basis = s->second;
        }
        if (auto v = rd.q(in, "zero_fuel_mass", Dimension::Mass, "initial")) p.initial.zero_fuel_mass = *v;
        if (auto v = rd.q(in, "fuel", Dimension::Mass, "initial")) p.initial.fuel = *v;
        if (auto v = rd.q(in, "heading", Dimension::Angle, "initial", true)) p.initial.heading_deg = *v / units::deg;
        if (auto v = rd.q(in, "vertical_speed", Dimension::Speed, "initial", true)) p.initial.vertical_speed = *v;
        const std::string flap = in.value("flap", p.aircraft.flaps.empty() ? std::string() : p.aircraft.flaps[0].name);
        p.initial.flap_detent = p.aircraft.detent_index(flap);
        p.initial.gear_down = in.value("gear_down", false);
    }

    // Gate
    if (root.contains("gate")) {
        const json& g = root["gate"];
        if (g.contains("altitude")) p.gate.altitude = rd.altitude_window(g["altitude"], "gate.altitude", p.qnh);
        if (g.contains("speed")) p.gate.speed = rd.speed_window(g["speed"], "gate.speed");
        if (g.contains("flap")) {
            p.gate.min_flap_detent = p.aircraft.detent_index(g["flap"].get<std::string>());
            if (p.gate.min_flap_detent < 0) d.error("schema.reference", "unknown gate flap detent", "gate.flap");
        }
        p.gate.gear_down = g.value("gear_down", false);
    }
    if (root.contains("reserve")) {
        const json& rv = root["reserve"];
        if (auto v = rd.q(rv, "final_reserve", Dimension::Mass, "reserve", true)) p.reserve.final_reserve = *v;
        if (auto v = rd.q(rv, "burn_gate_to_landing", Dimension::Mass, "reserve", true)) {
            p.reserve.burn_gate_to_landing = *v;
        }
    }
    p.config_sequences = default_config_sequences(p.aircraft);

    // Profile (baseline schedule)
    ProfileParams& base = sc.baseline;
    double tod_dist = -1, decel_dist = 30 * units::nm;
    if (root.contains("profile")) {
        const json& pr = root["profile"];
        if (auto v = rd.q(pr, "cruise_altitude", Dimension::Length, "profile", true)) base.cruise_pressure_altitude = *v;
        base.cruise_mach = pr.value("cruise_mach", base.cruise_mach);
        base.descent_mach = pr.value("descent_mach", base.cruise_mach);
        if (auto v = rd.q(pr, "descent_cas", Dimension::Speed, "profile", true)) base.descent_cas = *v;
        if (auto v = rd.q(pr, "climb_cas", Dimension::Speed, "profile", true)) base.climb_cas = *v;
        base.climb_mach = pr.value("climb_mach", base.cruise_mach);
        if (auto v = rd.q(pr, "approach_ias", Dimension::Speed, "profile", true)) base.approach_ias = *v;
        if (auto v = rd.q(pr, "tod_distance_to_gate", Dimension::Length, "profile", true)) tod_dist = *v;
        if (auto v = rd.q(pr, "decel_distance_to_gate", Dimension::Length, "profile", true)) decel_dist = *v;
        base.config_sequence = pr.value("config_sequence", 0);
    }
    if (failed()) return std::nullopt;
    const double s_gate = gate_station(p);
    base.tod_station = tod_dist >= 0 ? s_gate - tod_dist : estimate_tod_station(p, base) - 8 * units::nm;
    base.decel_station = s_gate - decel_dist;

    sc.optimizer = default_optimizer_settings();
    if (root.contains("optimizer")) {
        const json& o = root["optimizer"];
        sc.optimizer.bounds.mach_min = o.value("mach_min", sc.optimizer.bounds.mach_min);
        sc.optimizer.bounds.mach_max = o.value("mach_max", sc.optimizer.bounds.mach_max);
        sc.optimizer.bounds.mach_grid = o.value("mach_grid", sc.optimizer.bounds.mach_grid);
        if (auto v = rd.q(o, "time_cost", Dimension::MassFlow, "optimizer", true)) p.time_cost = *v;
        if (auto v = rd.q(o, "time_budget", Dimension::Time, "optimizer", true)) sc.optimizer.time_budget = *v;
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
