#pragma once

// Gridded data with declared axes and units, evaluated by multilinear
// interpolation (1-3 dimensions). Values outside the declared domain are
// clamped to the edge and reported, never silently extrapolated.
//
// Multilinear interpolation is C0; it suits the forward simulator. A smooth
// (C2) representation for a gradient-based NLP is a separate, later concern.

#include <span>
#include <string>
#include <vector>

#include "strangetide/diagnostics.hpp"

namespace strangetide {

struct TableAxis {
    std::string name;
    std::string unit;              // SI unit after import, e.g. "m", "1", "N"
    std::vector<double> values;    // strictly increasing
};

class Table {
public:
    Table() = default;
    Table(std::string name, std::string unit, std::vector<TableAxis> axes, std::vector<double> values);

    [[nodiscard]] const std::string& name() const { return name_; }
    [[nodiscard]] const std::string& unit() const { return unit_; }
    [[nodiscard]] const std::vector<TableAxis>& axes() const { return axes_; }
    [[nodiscard]] const std::vector<double>& values() const { return values_; }
    [[nodiscard]] bool empty() const { return values_.empty(); }
    [[nodiscard]] std::size_t dimensions() const { return axes_.size(); }

    // Evaluate at x (size == dimensions()). Sets *out_of_domain when any
    // coordinate was clamped to the declared domain.
    [[nodiscard]] double eval(std::span<const double> x, bool* out_of_domain = nullptr) const;
    [[nodiscard]] double operator()(double x0, bool* ood = nullptr) const;
    [[nodiscard]] double operator()(double x0, double x1, bool* ood = nullptr) const;
    [[nodiscard]] double operator()(double x0, double x1, double x2, bool* ood = nullptr) const;

    // Structural checks: 1-3 axes, strictly increasing finite axes with >= 2
    // points, value count matching the axes, finite values.
    void validate(Diagnostics& diags) const;

    // Physical checks used by the aircraft schema.
    void require_positive(Diagnostics& diags) const;
    void require_nonnegative(Diagnostics& diags) const;
    // Values non-decreasing along the given axis for every other coordinate.
    void require_monotone_increasing(std::size_t axis, Diagnostics& diags) const;

private:
    std::string name_;
    std::string unit_;
    std::vector<TableAxis> axes_;
    std::vector<double> values_;  // row-major, last axis fastest
};

}  // namespace strangetide
