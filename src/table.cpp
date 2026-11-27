#include "strangetide/table.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace strangetide {

Table::Table(std::string name, std::string unit, std::vector<TableAxis> axes, std::vector<double> values)
    : name_(std::move(name)), unit_(std::move(unit)), axes_(std::move(axes)), values_(std::move(values)) {}

namespace {

// Locate x on an increasing axis: index i of the lower node and weight w in [0,1].
void locate(const std::vector<double>& ax, double x, std::size_t& i, double& w, bool& clamped) {
    const std::size_t n = ax.size();
    if (x <= ax.front()) {
        clamped = clamped || x < ax.front();
        i = 0;
        w = 0.0;
        return;
    }
    if (x >= ax.back()) {
        clamped = clamped || x > ax.back();
        i = n - 2;
        w = 1.0;
        return;
    }
    const auto it = std::upper_bound(ax.begin(), ax.end(), x);
    i = static_cast<std::size_t>(it - ax.begin()) - 1;
    w = (x - ax[i]) / (ax[i + 1] - ax[i]);
}

}  // namespace

double Table::eval(std::span<const double> x, bool* out_of_domain) const {
    const std::size_t d = axes_.size();
    std::size_t idx[3] = {0, 0, 0};
    double w[3] = {0, 0, 0};
    bool clamped = false;
    for (std::size_t k = 0; k < d; ++k) locate(axes_[k].values, x[k], idx[k], w[k], clamped);
    if (out_of_domain && clamped) *out_of_domain = true;

    std::size_t stride[3] = {1, 1, 1};
    for (std::size_t k = d; k-- > 1;) stride[k - 1] = stride[k] * axes_[k].values.size();

    double result = 0.0;
    const std::size_t corners = std::size_t{1} << d;
    for (std::size_t c = 0; c < corners; ++c) {
        double weight = 1.0;
        std::size_t offset = 0;
        for (std::size_t k = 0; k < d; ++k) {
            const bool upper = ((c >> k) & 1U) != 0;
            weight *= upper ? w[k] : 1.0 - w[k];
            offset += (idx[k] + (upper ? 1 : 0)) * stride[k];
        }
        if (weight != 0.0) result += weight * values_[offset];
    }
    return result;
}

double Table::operator()(double x0, bool* ood) const {
    const double x[1] = {x0};
    return eval(x, ood);
}

double Table::operator()(double x0, double x1, bool* ood) const {
    const double x[2] = {x0, x1};
    return eval(x, ood);
}

double Table::operator()(double x0, double x1, double x2, bool* ood) const {
    const double x[3] = {x0, x1, x2};
    return eval(x, ood);
}

void Table::validate(Diagnostics& diags) const {
    if (axes_.empty() || axes_.size() > 3) {
        diags.error("table.dimensions", "table must have 1 to 3 axes", name_);
        return;
    }
    std::size_t expected = 1;
    for (const auto& ax : axes_) {
        if (ax.values.size() < 2) {
            diags.error("table.axis_size", "axis '" + ax.name + "' needs at least 2 points", name_);
            return;
        }
        for (std::size_t i = 0; i < ax.values.size(); ++i) {
            if (!std::isfinite(ax.values[i])) {
                diags.error("table.axis_nonfinite", "axis '" + ax.name + "' has a non-finite value", name_);
                return;
            }
            if (i > 0 && !(ax.values[i] > ax.values[i - 1])) {
                diags.error("table.axis_order", "axis '" + ax.name + "' must be strictly increasing", name_);
                return;
            }
        }
        expected *= ax.values.size();
    }
    if (values_.size() != expected) {
        std::ostringstream os;
        os << "expected " << expected << " values from the axes, found " << values_.size();
        diags.error("table.value_count", os.str(), name_);
        return;
    }
    for (double v : values_) {
        if (!std::isfinite(v)) {
            diags.error("table.value_nonfinite", "table contains a non-finite value", name_);
            return;
        }
    }
}

void Table::require_positive(Diagnostics& diags) const {
    for (double v : values_) {
        if (!(v > 0.0)) {
            diags.error("table.not_positive", "all values must be positive", name_);
            return;
        }
    }
}

void Table::require_nonnegative(Diagnostics& diags) const {
    for (double v : values_) {
        if (v < 0.0) {
            diags.error("table.negative", "values must be non-negative", name_);
            return;
        }
    }
}

void Table::require_monotone_increasing(std::size_t axis, Diagnostics& diags) const {
    if (axis >= axes_.size()) return;
    const std::size_t d = axes_.size();
    std::vector<std::size_t> size(d), stride(d, 1);
    for (std::size_t k = 0; k < d; ++k) size[k] = axes_[k].values.size();
    for (std::size_t k = d; k-- > 1;) stride[k - 1] = stride[k] * size[k];
    for (std::size_t flat = 0; flat < values_.size(); ++flat) {
        const std::size_t coord = (flat / stride[axis]) % size[axis];
        if (coord + 1 >= size[axis]) continue;
        if (values_[flat + stride[axis]] < values_[flat]) {
            diags.error("table.not_monotone",
                        "values must not decrease along axis '" + axes_[axis].name + "'", name_);
            return;
        }
    }
}

}  // namespace strangetide
