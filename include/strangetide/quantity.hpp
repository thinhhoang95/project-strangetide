#pragma once

// Unit-explicit JSON quantities: every physical number in an input file is
// written as {"value": 230, "unit": "kt"}. A missing or unknown unit, or a
// unit of the wrong dimension, is a diagnostic - never a silent assumption.

#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json_fwd.hpp>

#include "strangetide/diagnostics.hpp"
#include "strangetide/table.hpp"

namespace strangetide {

enum class Dimension {
    Dimensionless,
    Length,
    Speed,
    Mass,
    Force,
    Time,
    Angle,
    AngularRate,
    Rate,         // 1/s (normalized actuator travel)
    MassFlow,
    Pressure,
    TemperatureDelta,
    Area,
};

std::string_view si_unit(Dimension dim);

// Convert value in `unit` to SI; nullopt if the unit is unknown or has the wrong dimension.
std::optional<double> to_si(double value, std::string_view unit, Dimension dim);
// Convert an SI value to `unit`; nullopt if unknown.
std::optional<double> from_si(double si_value, std::string_view unit, Dimension dim);

// Read j[key] as {"value": v, "unit": u}. Reports "units.*" diagnostics with
// `context` and returns nullopt on failure (or when optional and absent).
std::optional<double> read_quantity(const nlohmann::json& j, std::string_view key, Dimension dim,
                                    Diagnostics& diags, std::string_view context, bool optional = false);

// Read a table: {"unit": u, "axes": [{"name","unit","values"}...], "values": [...]}.
std::optional<Table> read_table(const nlohmann::json& j, std::string_view key, Dimension value_dim,
                                const std::vector<Dimension>& axis_dims, Diagnostics& diags,
                                std::string_view context);

// Serialize helpers (SI value written with its SI unit name, or a preferred unit).
nlohmann::json quantity_json(double si_value, Dimension dim, std::string_view unit = {});
nlohmann::json table_json(const Table& table, Dimension value_dim, const std::vector<Dimension>& axis_dims);

}  // namespace strangetide
