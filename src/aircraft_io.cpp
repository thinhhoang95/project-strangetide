// Aircraft package JSON I/O ("strangetide.aircraft/1"). Every dimensional
// number carries an explicit unit; dimensionless coefficients are plain numbers.

#include <fstream>
#include <nlohmann/json.hpp>
#include <sstream>

#include "strangetide/aircraft.hpp"
#include "strangetide/quantity.hpp"

namespace strangetide {

namespace {

using nlohmann::json;
constexpr const char* kSchema = "strangetide.aircraft/1";

std::optional<double> read_number(const json& j, const char* key, Diagnostics& d, const std::string& ctx,
                                  bool optional = false) {
    const auto it = j.find(key);
    if (it == j.end()) {
        if (!optional) d.error("schema.missing", "required number is missing", ctx + "." + key);
        return std::nullopt;
    }
    if (!it->is_number()) {
        d.error("schema.type", "expected a number", ctx + "." + key);
        return std::nullopt;
    }
    return it->get<double>();
}

std::string read_string(const json& j, const char* key, const std::string& fallback = {}) {
    const auto it = j.find(key);
    return (it != j.end() && it->is_string()) ? it->get<std::string>() : fallback;
}

std::optional<SpeedPlacard> read_placard(const json& j, const char* key, Diagnostics& d, const std::string& ctx,
                                         bool optional = false) {
    const std::string where = ctx + "." + key;
    const auto it = j.find(key);
    if (it == j.end()) {
        if (!optional) d.error("schema.missing", "required placard is missing", where);
        return std::nullopt;
    }
    if (!it->is_object() || !it->contains("basis") || !(*it)["basis"].is_string()) {
        d.error("schema.placard", "placard needs value, unit and basis (IAS/CAS/EAS/TAS/Mach)", where);
        return std::nullopt;
    }
    const auto basis = airdata::parse_speed_basis((*it)["basis"].get<std::string>());
    if (!basis || *basis == airdata::SpeedBasis::GroundSpeed) {
        d.error("schema.placard", "unknown or unsupported placard basis", where);
        return std::nullopt;
    }
    const json wrapper = {{"q", *it}};
    const auto v = read_quantity(wrapper, "q", *basis == airdata::SpeedBasis::Mach ? Dimension::Dimensionless
                                                                                   : Dimension::Speed,
                                 d, where);
    if (!v) return std::nullopt;
    return SpeedPlacard{*v, *basis};
}

json placard_json(const SpeedPlacard& p) {
    json j;
    if (p.basis == airdata::SpeedBasis::Mach) {
        j["value"] = p.value;
        j["unit"] = "mach";
    } else {
        j = quantity_json(p.value, Dimension::Speed, "kt");
    }
    j["basis"] = std::string(airdata::to_string(p.basis));
    return j;
}

}  // namespace

std::optional<AircraftModel> parse_aircraft_json(const std::string& text, Diagnostics& d) {
    json root;
    try {
        root = json::parse(text);
    } catch (const json::parse_error& e) {
        d.error("schema.parse", e.what(), "aircraft");
        return std::nullopt;
    }
    if (!root.is_object()) {
        d.error("schema.type", "aircraft package must be a JSON object", "aircraft");
        return std::nullopt;
    }
    if (read_string(root, "schema") != kSchema) {
        d.error("schema.version", std::string("expected schema '") + kSchema + "'", "aircraft");
        return std::nullopt;
    }

    AircraftModel ac;
    const std::size_t errors_before = d.items().size();
    ac.id = read_string(root, "id");
    ac.name = read_string(root, "name");
    ac.airframe = read_string(root, "airframe");
    ac.engine_variant = read_string(root, "engine_variant");
    ac.version = read_string(root, "version");
    ac.provenance = read_string(root, "provenance");
    ac.synthetic = root.value("synthetic", true);
    if (ac.id.empty()) d.error("schema.missing", "aircraft id is required", "aircraft.id");
    const std::string ctx = ac.id.empty() ? "aircraft" : ac.id;

    auto section = [&](const char* key) -> const json& {
        static const json kEmpty = json::object();
        const auto it = root.find(key);
        if (it == root.end() || !it->is_object()) {
            d.error("schema.missing", std::string("section '") + key + "' is required", ctx);
            return kEmpty;
        }
        return *it;
    };
    auto setq = [&](double& out, const json& j, const char* key, Dimension dim, const std::string& c) {
        if (auto v = read_quantity(j, key, dim, d, c)) out = *v;
    };
    auto setn = [&](double& out, const json& j, const char* key, const std::string& c) {
        if (auto v = read_number(j, key, d, c)) out = *v;
    };

    const json& geom = section("geometry");
    setq(ac.wing_area, geom, "wing_area", Dimension::Area, ctx + ".geometry");
    setq(ac.wing_span, geom, "wing_span", Dimension::Length, ctx + ".geometry");

    const json& mass = section("mass");
    for (auto [key, ptr] : {std::pair{"oew", &ac.oew}, {"mzfw", &ac.mzfw}, {"mtow", &ac.mtow}, {"mlw", &ac.mlw},
                            {"max_fuel", &ac.max_fuel}}) {
        setq(*ptr, mass, key, Dimension::Mass, ctx + ".mass");
    }

    const json& aero = section("aerodynamics");
    const std::string actx = ctx + ".aerodynamics";
    if (aero.contains("flaps") && aero["flaps"].is_array()) {
        for (const auto& fj : aero["flaps"]) {
            FlapDetent f;
            f.name = read_string(fj, "name");
            const std::string fctx = actx + ".flaps[" + f.name + "]";
            setn(f.cd_min, fj, "cd_min", fctx);
            setn(f.cl_at_cd_min, fj, "cl_at_cd_min", fctx);
            setn(f.k_induced, fj, "k_induced", fctx);
            setn(f.cl_max, fj, "cl_max", fctx);
            setn(f.min_speed_ratio, fj, "min_speed_ratio", fctx);
            setn(f.n_struct_max, fj, "n_struct_max", fctx);
            if (auto p = read_placard(fj, "vfe", d, fctx, true)) f.vfe = *p;
            if (auto v = read_quantity(fj, "extend_time", Dimension::Time, d, fctx, true)) f.extend_time = *v;
            if (auto v = read_quantity(fj, "retract_time", Dimension::Time, d, fctx, true)) f.retract_time = *v;
            if (fj.contains("ias_correction")) {
                if (auto t = read_table(fj, "ias_correction", Dimension::Speed, {Dimension::Speed}, d, fctx)) {
                    f.ias_correction = std::move(*t);
                }
            }
            ac.flaps.push_back(std::move(f));
        }
    } else {
        d.error("schema.missing", "flaps array is required", actx);
    }
    setn(ac.cd_gear, aero, "cd_gear", actx);
    setn(ac.cd_speedbrake, aero, "cd_speedbrake", actx);
    setn(ac.cl_speedbrake, aero, "cl_speedbrake", actx);
    {
        const std::string detent = read_string(aero, "speedbrake_max_flap_detent");
        ac.speedbrake_max_flap_detent = ac.detent_index(detent);
        if (ac.speedbrake_max_flap_detent < 0) {
            d.error("schema.reference", "speedbrake_max_flap_detent '" + detent + "' is not a flap detent", actx);
        }
    }
    if (aero.contains("wave_drag") && aero["wave_drag"].is_object()) {
        const json& w = aero["wave_drag"];
        setn(ac.mcrit_0, w, "mcrit_0", actx + ".wave_drag");
        setn(ac.mcrit_cl_slope, w, "mcrit_cl_slope", actx + ".wave_drag");
        setn(ac.wave_drag_factor, w, "factor", actx + ".wave_drag");
    }
    if (auto t = read_table(aero, "buffet_onset_cl", Dimension::Dimensionless, {Dimension::Dimensionless}, d, actx)) {
        ac.buffet_onset_cl = std::move(*t);
    }
    setn(ac.maneuver_reserve_g, aero, "maneuver_reserve_g", actx);

    const json& eng = section("engines");
    const std::string ectx = ctx + ".engines";
    if (auto v = read_number(eng, "count", d, ectx)) ac.engines.count = static_cast<int>(*v);
    const std::vector<Dimension> hm = {Dimension::Length, Dimension::Dimensionless};
    if (auto t = read_table(eng, "max_climb_thrust", Dimension::Force, hm, d, ectx)) ac.engines.max_climb_thrust = *t;
    if (auto t = read_table(eng, "idle_thrust", Dimension::Force, hm, d, ectx)) ac.engines.idle_thrust = *t;
    if (auto t = read_table(eng, "fuel_flow", Dimension::MassFlow,
                            {Dimension::Length, Dimension::Dimensionless, Dimension::Force}, d, ectx)) {
        ac.engines.fuel_flow = *t;
    }
    setq(ac.engines.flat_rating_isa_dev, eng, "flat_rating_isa_dev", Dimension::TemperatureDelta, ectx);
    setn(ac.engines.thrust_lapse_per_K, eng, "thrust_lapse_per_K", ectx);
    setq(ac.engines.spool_tau_up, eng, "spool_tau_up", Dimension::Time, ectx);
    setq(ac.engines.spool_tau_down, eng, "spool_tau_down", Dimension::Time, ectx);

    const json& lim = section("limits");
    const std::string lctx = ctx + ".limits";
    for (auto [key, ptr] : {std::pair{"vmo", &ac.vmo}, {"mmo", &ac.mmo}, {"vle", &ac.vle},
                            {"vlo_extend", &ac.vlo_extend}, {"vlo_retract", &ac.vlo_retract}}) {
        if (auto p = read_placard(lim, key, d, lctx)) *ptr = *p;
    }
    if (auto p = read_placard(lim, "vspeedbrake", d, lctx, true)) ac.vspeedbrake = *p;
    setq(ac.max_operating_pressure_altitude, lim, "max_operating_pressure_altitude", Dimension::Length, lctx);
    setq(ac.bank_max_cmd, lim, "bank_max_cmd", Dimension::Angle, lctx);
    setq(ac.bank_max_phys, lim, "bank_max_phys", Dimension::Angle, lctx);
    setq(ac.roll_rate_max, lim, "roll_rate_max", Dimension::AngularRate, lctx);
    setq(ac.tau_bank, lim, "tau_bank", Dimension::Time, lctx);
    setq(ac.tau_gamma, lim, "tau_gamma", Dimension::Time, lctx);
    setn(ac.n_cmd_min, lim, "n_cmd_min", lctx);
    setn(ac.n_cmd_max, lim, "n_cmd_max", lctx);
    setn(ac.n_struct_min, lim, "n_struct_min", lctx);

    const json& act = section("actuators");
    const std::string xctx = ctx + ".actuators";
    setq(ac.gear_extend_time, act, "gear_extend_time", Dimension::Time, xctx);
    setq(ac.gear_retract_time, act, "gear_retract_time", Dimension::Time, xctx);
    setq(ac.speedbrake_extend_rate, act, "speedbrake_extend_rate", Dimension::Rate, xctx);
    setq(ac.speedbrake_retract_rate, act, "speedbrake_retract_rate", Dimension::Rate, xctx);

    if (const auto it = root.find("approach_sequences"); it != root.end()) {
        if (!it->is_array()) {
            d.error("schema.type", "approach_sequences must be an array of arrays of step names", ctx);
        } else {
            for (const auto& seq : *it) {
                std::vector<std::string> steps;
                if (!seq.is_array()) {
                    d.error("schema.type", "each approach sequence must be an array of step names", ctx);
                    continue;
                }
                for (const auto& step : seq) {
                    if (step.is_string()) steps.push_back(step.get<std::string>());
                }
                ac.approach_sequences.push_back(std::move(steps));
            }
        }
    }

    // Schema errors first; physical validation only on a structurally complete package.
    for (std::size_t i = errors_before; i < d.items().size(); ++i) {
        if (d.items()[i].severity == Severity::Error) return std::nullopt;
    }
    Diagnostics physical;
    validate_aircraft(ac, physical);
    d.append(physical);
    if (physical.has_errors()) return std::nullopt;
    return ac;
}

std::optional<AircraftModel> load_aircraft_file(const std::string& path, Diagnostics& d) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        d.error("io.open", "cannot open aircraft package", path);
        return std::nullopt;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    return parse_aircraft_json(ss.str(), d);
}

std::string aircraft_to_json(const AircraftModel& ac) {
    json j;
    j["schema"] = kSchema;
    j["id"] = ac.id;
    j["name"] = ac.name;
    j["airframe"] = ac.airframe;
    j["engine_variant"] = ac.engine_variant;
    j["version"] = ac.version;
    j["provenance"] = ac.provenance;
    j["synthetic"] = ac.synthetic;
    j["geometry"] = {{"wing_area", quantity_json(ac.wing_area, Dimension::Area)},
                     {"wing_span", quantity_json(ac.wing_span, Dimension::Length)}};
    j["mass"] = {{"oew", quantity_json(ac.oew, Dimension::Mass)},
                 {"mzfw", quantity_json(ac.mzfw, Dimension::Mass)},
                 {"mtow", quantity_json(ac.mtow, Dimension::Mass)},
                 {"mlw", quantity_json(ac.mlw, Dimension::Mass)},
                 {"max_fuel", quantity_json(ac.max_fuel, Dimension::Mass)}};
    json flaps = json::array();
    for (const auto& f : ac.flaps) {
        json fj = {{"name", f.name},
                   {"cd_min", f.cd_min},
                   {"cl_at_cd_min", f.cl_at_cd_min},
                   {"k_induced", f.k_induced},
                   {"cl_max", f.cl_max},
                   {"min_speed_ratio", f.min_speed_ratio},
                   {"n_struct_max", f.n_struct_max}};
        if (f.vfe.active()) fj["vfe"] = placard_json(f.vfe);
        if (f.extend_time > 0) fj["extend_time"] = quantity_json(f.extend_time, Dimension::Time);
        if (f.retract_time > 0) fj["retract_time"] = quantity_json(f.retract_time, Dimension::Time);
        if (!f.ias_correction.empty()) {
            fj["ias_correction"] = table_json(f.ias_correction, Dimension::Speed, {Dimension::Speed});
        }
        flaps.push_back(std::move(fj));
    }
    j["aerodynamics"] = {
        {"flaps", flaps},
        {"cd_gear", ac.cd_gear},
        {"cd_speedbrake", ac.cd_speedbrake},
        {"cl_speedbrake", ac.cl_speedbrake},
        {"speedbrake_max_flap_detent", ac.flaps.at(static_cast<std::size_t>(ac.speedbrake_max_flap_detent)).name},
        {"wave_drag", {{"mcrit_0", ac.mcrit_0}, {"mcrit_cl_slope", ac.mcrit_cl_slope}, {"factor", ac.wave_drag_factor}}},
        {"buffet_onset_cl", table_json(ac.buffet_onset_cl, Dimension::Dimensionless, {Dimension::Dimensionless})},
        {"maneuver_reserve_g", ac.maneuver_reserve_g}};
    const std::vector<Dimension> hm = {Dimension::Length, Dimension::Dimensionless};
    j["engines"] = {
        {"count", ac.engines.count},
        {"max_climb_thrust", table_json(ac.engines.max_climb_thrust, Dimension::Force, hm)},
        {"idle_thrust", table_json(ac.engines.idle_thrust, Dimension::Force, hm)},
        {"fuel_flow", table_json(ac.engines.fuel_flow, Dimension::MassFlow,
                                 {Dimension::Length, Dimension::Dimensionless, Dimension::Force})},
        {"flat_rating_isa_dev", quantity_json(ac.engines.flat_rating_isa_dev, Dimension::TemperatureDelta)},
        {"thrust_lapse_per_K", ac.engines.thrust_lapse_per_K},
        {"spool_tau_up", quantity_json(ac.engines.spool_tau_up, Dimension::Time)},
        {"spool_tau_down", quantity_json(ac.engines.spool_tau_down, Dimension::Time)}};
    j["limits"] = {
        {"vmo", placard_json(ac.vmo)},
        {"mmo", placard_json(ac.mmo)},
        {"vle", placard_json(ac.vle)},
        {"vlo_extend", placard_json(ac.vlo_extend)},
        {"vlo_retract", placard_json(ac.vlo_retract)},
        {"max_operating_pressure_altitude", quantity_json(ac.max_operating_pressure_altitude, Dimension::Length, "ft")},
        {"bank_max_cmd", quantity_json(ac.bank_max_cmd, Dimension::Angle, "deg")},
        {"bank_max_phys", quantity_json(ac.bank_max_phys, Dimension::Angle, "deg")},
        {"roll_rate_max", quantity_json(ac.roll_rate_max, Dimension::AngularRate, "deg/s")},
        {"tau_bank", quantity_json(ac.tau_bank, Dimension::Time)},
        {"tau_gamma", quantity_json(ac.tau_gamma, Dimension::Time)},
        {"n_cmd_min", ac.n_cmd_min},
        {"n_cmd_max", ac.n_cmd_max},
        {"n_struct_min", ac.n_struct_min}};
    if (ac.vspeedbrake.active()) j["limits"]["vspeedbrake"] = placard_json(ac.vspeedbrake);
    j["actuators"] = {{"gear_extend_time", quantity_json(ac.gear_extend_time, Dimension::Time)},
                      {"gear_retract_time", quantity_json(ac.gear_retract_time, Dimension::Time)},
                      {"speedbrake_extend_rate", quantity_json(ac.speedbrake_extend_rate, Dimension::Rate)},
                      {"speedbrake_retract_rate", quantity_json(ac.speedbrake_retract_rate, Dimension::Rate)}};
    if (!ac.approach_sequences.empty()) j["approach_sequences"] = ac.approach_sequences;
    return j.dump(2);
}

}  // namespace strangetide
