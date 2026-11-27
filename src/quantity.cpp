#include "strangetide/quantity.hpp"

#include <cmath>
#include <cstdlib>
#include <string>
#include <nlohmann/json.hpp>

#include "strangetide/units.hpp"

namespace strangetide {

namespace {

struct UnitDef {
    std::string_view name;
    Dimension dim;
    double scale;  // SI = value * scale
};

constexpr UnitDef kUnits[] = {
    {"1", Dimension::Dimensionless, 1.0},
    {"", Dimension::Dimensionless, 1.0},
    {"mach", Dimension::Dimensionless, 1.0},
    {"m", Dimension::Length, 1.0},
    {"km", Dimension::Length, 1000.0},
    {"ft", Dimension::Length, units::ft},
    {"nm", Dimension::Length, units::nm},
    {"NM", Dimension::Length, units::nm},
    {"m/s", Dimension::Speed, 1.0},
    {"kt", Dimension::Speed, units::kt},
    {"km/h", Dimension::Speed, 1000.0 / 3600.0},
    {"ft/min", Dimension::Speed, units::fpm},
    {"kg", Dimension::Mass, 1.0},
    {"t", Dimension::Mass, 1000.0},
    {"lb", Dimension::Mass, units::lb},
    {"N", Dimension::Force, 1.0},
    {"kN", Dimension::Force, 1000.0},
    {"lbf", Dimension::Force, units::lbf},
    {"s", Dimension::Time, 1.0},
    {"min", Dimension::Time, 60.0},
    {"h", Dimension::Time, 3600.0},
    {"rad", Dimension::Angle, 1.0},
    {"deg", Dimension::Angle, units::deg},
    {"rad/s", Dimension::AngularRate, 1.0},
    {"deg/s", Dimension::AngularRate, units::deg},
    {"1/s", Dimension::Rate, 1.0},
    {"kg/s", Dimension::MassFlow, 1.0},
    {"kg/h", Dimension::MassFlow, 1.0 / 3600.0},
    {"lb/h", Dimension::MassFlow, units::lb / 3600.0},
    {"Pa", Dimension::Pressure, 1.0},
    {"hPa", Dimension::Pressure, units::hpa},
    {"inHg", Dimension::Pressure, units::inhg},
    {"K", Dimension::TemperatureDelta, 1.0},
    {"m2", Dimension::Area, 1.0},
    {"ft2", Dimension::Area, units::ft * units::ft},
};

const UnitDef* find_unit(std::string_view unit, Dimension dim) {
    for (const auto& u : kUnits) {
        if (u.name == unit && u.dim == dim) return &u;
    }
    return nullptr;
}

bool unit_known_any_dimension(std::string_view unit) {
    for (const auto& u : kUnits) {
        if (u.name == unit) return true;
    }
    return false;
}

std::string ctx_key(std::string_view context, std::string_view key) {
    std::string s(context);
    if (!s.empty()) s += '.';
    s += key;
    return s;
}

}  // namespace

std::string_view si_unit(Dimension dim) {
    switch (dim) {
        case Dimension::Dimensionless: return "1";
        case Dimension::Length: return "m";
        case Dimension::Speed: return "m/s";
        case Dimension::Mass: return "kg";
        case Dimension::Force: return "N";
        case Dimension::Time: return "s";
        case Dimension::Angle: return "rad";
        case Dimension::AngularRate: return "rad/s";
        case Dimension::Rate: return "1/s";
        case Dimension::MassFlow: return "kg/s";
        case Dimension::Pressure: return "Pa";
        case Dimension::TemperatureDelta: return "K";
        case Dimension::Area: return "m2";
    }
    return "?";
}

std::optional<double> to_si(double value, std::string_view unit, Dimension dim) {
    const UnitDef* u = find_unit(unit, dim);
    if (!u) return std::nullopt;
    return value * u->scale;
}

std::optional<double> from_si(double si_value, std::string_view unit, Dimension dim) {
    const UnitDef* u = find_unit(unit, dim);
    if (!u) return std::nullopt;
    return si_value / u->scale;
}

std::optional<double> read_quantity(const nlohmann::json& j, std::string_view key, Dimension dim,
                                    Diagnostics& diags, std::string_view context, bool optional) {
    const std::string where = ctx_key(context, key);
    const auto it = j.find(std::string(key));
    if (it == j.end()) {
        if (!optional) diags.error("schema.missing", "required quantity is missing", where);
        return std::nullopt;
    }
    const nlohmann::json& q = *it;
    double v = 0;
    std::string unit;
    if (q.is_string()) {
        // Compact form "20 NM", "1015 hPa", "58 t": a number and a unit, both required.
        const std::string s = q.get<std::string>();
        const char* begin = s.c_str();
        char* end = nullptr;
        v = std::strtod(begin, &end);
        unit = std::string(end);
        const auto b = unit.find_first_not_of(" \t");
        const auto e = unit.find_last_not_of(" \t");
        unit = b == std::string::npos ? std::string() : unit.substr(b, e - b + 1);
        if (end == begin || (unit.empty() && dim != Dimension::Dimensionless)) {
            diags.error("units.malformed", "expected \"<number> <unit>\", got '" + s + "'", where);
            return std::nullopt;
        }
    } else {
        if (!q.is_object() || !q.contains("value") || !q.contains("unit")) {
            diags.error("units.malformed", "expected {\"value\": number, \"unit\": string} or \"<number> <unit>\"",
                        where);
            return std::nullopt;
        }
        if (!q["value"].is_number() || !q["unit"].is_string()) {
            diags.error("units.malformed", "value must be a number and unit a string", where);
            return std::nullopt;
        }
        v = q["value"].get<double>();
        unit = q["unit"].get<std::string>();
    }
    if (!std::isfinite(v)) {
        diags.error("units.nonfinite", "quantity is not finite", where);
        return std::nullopt;
    }
    const auto si = to_si(v, unit, dim);
    if (!si) {
        if (unit_known_any_dimension(unit)) {
            diags.error("units.wrong_dimension",
                        "unit '" + unit + "' has the wrong dimension; expected " + std::string(si_unit(dim)), where);
        } else {
            diags.error("units.unknown", "unknown unit '" + unit + "'", where);
        }
        return std::nullopt;
    }
    return si;
}

std::optional<Table> read_table(const nlohmann::json& j, std::string_view key, Dimension value_dim,
                                const std::vector<Dimension>& axis_dims, Diagnostics& diags,
                                std::string_view context) {
    const std::string where = ctx_key(context, key);
    const auto it = j.find(std::string(key));
    if (it == j.end()) {
        diags.error("schema.missing", "required table is missing", where);
        return std::nullopt;
    }
    const nlohmann::json& t = *it;
    if (!t.is_object() || !t.contains("axes") || !t.contains("values") || !t.contains("unit") ||
        !t["axes"].is_array() || !t["values"].is_array() || !t["unit"].is_string()) {
        diags.error("schema.table", "table needs 'unit', 'axes' and 'values'", where);
        return std::nullopt;
    }
    if (t["axes"].size() != axis_dims.size()) {
        diags.error("schema.table_axes", "expected " + std::to_string(axis_dims.size()) + " axes", where);
        return std::nullopt;
    }
    const std::string vunit = t["unit"].get<std::string>();
    const auto vscale = to_si(1.0, vunit, value_dim);
    if (!vscale) {
        diags.error("units.unknown", "table unit '" + vunit + "' is unknown or has the wrong dimension", where);
        return std::nullopt;
    }
    std::vector<TableAxis> axes;
    for (std::size_t k = 0; k < axis_dims.size(); ++k) {
        const auto& a = t["axes"][k];
        if (!a.is_object() || !a.contains("name") || !a.contains("unit") || !a.contains("values") ||
            !a["values"].is_array()) {
            diags.error("schema.table_axis", "axis needs 'name', 'unit' and 'values'", where);
            return std::nullopt;
        }
        const std::string aunit = a["unit"].get<std::string>();
        const auto ascale = to_si(1.0, aunit, axis_dims[k]);
        if (!ascale) {
            diags.error("units.unknown", "axis unit '" + aunit + "' is unknown or has the wrong dimension", where);
            return std::nullopt;
        }
        TableAxis ax;
        ax.name = a["name"].get<std::string>();
        ax.unit = std::string(si_unit(axis_dims[k]));
        for (const auto& v : a["values"]) {
            if (!v.is_number()) {
                diags.error("schema.table_axis", "axis values must be numbers", where);
                return std::nullopt;
            }
            ax.values.push_back(v.get<double>() * *ascale);
        }
        axes.push_back(std::move(ax));
    }
    std::vector<double> values;
    values.reserve(t["values"].size());
    for (const auto& v : t["values"]) {
        if (!v.is_number()) {
            diags.error("schema.table", "table values must be numbers", where);
            return std::nullopt;
        }
        values.push_back(v.get<double>() * *vscale);
    }
    Table table(where, std::string(si_unit(value_dim)), std::move(axes), std::move(values));
    Diagnostics local;
    table.validate(local);
    diags.append(local);
    if (local.has_errors()) return std::nullopt;
    return table;
}

nlohmann::json quantity_json(double si_value, Dimension dim, std::string_view unit) {
    nlohmann::json q;
    if (!unit.empty()) {
        if (const auto v = from_si(si_value, unit, dim)) {
            q["value"] = *v;
            q["unit"] = std::string(unit);
            return q;
        }
    }
    q["value"] = si_value;
    q["unit"] = std::string(si_unit(dim));
    return q;
}

nlohmann::json table_json(const Table& table, Dimension value_dim, const std::vector<Dimension>& axis_dims) {
    nlohmann::json t;
    t["unit"] = std::string(si_unit(value_dim));
    t["axes"] = nlohmann::json::array();
    for (std::size_t k = 0; k < table.axes().size(); ++k) {
        nlohmann::json a;
        a["name"] = table.axes()[k].name;
        a["unit"] = std::string(si_unit(k < axis_dims.size() ? axis_dims[k] : Dimension::Dimensionless));
        a["values"] = table.axes()[k].values;
        t["axes"].push_back(std::move(a));
    }
    t["values"] = table.values();
    return t;
}

}  // namespace strangetide
