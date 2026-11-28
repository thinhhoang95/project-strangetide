#pragma once

// Smooth (C2) table surrogates for the sparse NLP (plan section 3, "Smooth
// functions"). A tensor-product cubic B-spline interpolates gridded data
// (not-a-knot end conditions), after padding every axis with linearly
// extrapolated points so trial iterates near an edge still get a finite,
// differentiable value. The declared (data) domain is kept: evaluation beyond
// it is reported, and replay rejects a final extrapolation.
//
// The knots and coefficients use exactly the layout of
// casadi::Function::bspline (first dimension fastest, the m outputs interleaved
// fastest), so the native evaluator here and the CasADi function evaluate the
// same spline. This file has no CasADi dependency.

#include <span>
#include <string>
#include <vector>

#include "strangetide/diagnostics.hpp"
#include "strangetide/table.hpp"

namespace strangetide::nlp {

class SmoothTable {
public:
    struct Axis {
        std::vector<double> knots;  // non-decreasing, repeated end knots
        int degree = 3;
        double data_lo = 0, data_hi = 0;  // declared domain (the source grid)
        double eval_lo = 0, eval_hi = 0;  // evaluable domain (the padded knot range)
        [[nodiscard]] std::size_t coefficient_count() const { return knots.size() - static_cast<std::size_t>(degree) - 1; }
    };

    SmoothTable() = default;

    // Interpolate gridded data. `grid[d]` strictly increasing (>= 2 points);
    // `values` row-major with the last axis fastest and the `outputs` values of
    // one grid point contiguous (values[(((i0 * n1) + i1) * n2 + i2) * m + o]).
    // `pad` points with the end spacing are added on both sides of every axis,
    // valued by the unpadded spline's own end polynomials: inside the data
    // domain the padded spline equals the unpadded not-a-knot interpolant, and
    // it continues smoothly (C2 and beyond) across the domain edge. `max_degree`
    // 1 gives the piecewise-linear interpolant (an exact table of breakpoints).
    static SmoothTable fit(std::string name, const std::vector<std::vector<double>>& grid,
                           const std::vector<double>& values, int outputs = 1, int pad = 2, int max_degree = 3);
    static SmoothTable fit(std::string name, const std::vector<std::vector<double>>& grid,
                           const std::vector<double>& values, int outputs, int pad,
                           const std::vector<int>& max_degrees);
    // From a strangetide::Table (multilinear source), same domain. With
    // `subdivisions` > 1 the spline interpolates the multilinear interpolant
    // sampled that many times per cell, so it tracks what the native model
    // evaluates between the nodes (not only at them): the native and symbolic
    // backends then differ by the kink smoothing alone.
    static SmoothTable from_table(const Table& table, int pad = 2, int subdivisions = 1);

    [[nodiscard]] const std::string& name() const { return name_; }
    [[nodiscard]] std::size_t dimensions() const { return axes_.size(); }
    [[nodiscard]] int outputs() const { return outputs_; }
    [[nodiscard]] const std::vector<Axis>& axes() const { return axes_; }
    [[nodiscard]] const std::vector<double>& coefficients() const { return coeffs_; }
    [[nodiscard]] bool empty() const { return axes_.empty(); }

    // Knot vectors and degrees in casadi::Function::bspline form.
    [[nodiscard]] std::vector<std::vector<double>> knot_vectors() const;
    [[nodiscard]] std::vector<long long> degrees() const;

    // Value of every output at x (size dimensions()). Coordinates beyond the
    // evaluable range are clamped to it; *out_of_domain is set when any
    // coordinate lies outside the declared data domain.
    void eval(std::span<const double> x, std::span<double> out, bool* out_of_domain = nullptr) const;
    // Like eval, but beyond the knot range the end polynomials are continued.
    void eval_extrapolated(std::span<const double> x, std::span<double> out) const;
    [[nodiscard]] double eval1(std::span<const double> x, int output = 0) const;

    // The derivative along `dim`: again a B-spline (degree one lower in that
    // dimension), with the same layout. Exact derivative of this spline.
    [[nodiscard]] SmoothTable derivative(std::size_t dim) const;
    // A table with only the listed outputs (same knots).
    [[nodiscard]] SmoothTable select_outputs(const std::vector<int>& which) const;

private:
    static SmoothTable fit_raw(std::string name, const std::vector<std::vector<double>>& grid,
                               const std::vector<double>& values, int outputs, int pad,
                               const std::vector<int>& max_degrees);
    void eval_impl(std::span<const double> x, std::span<double> out, bool* out_of_domain, bool clamp) const;

    std::string name_;
    std::vector<Axis> axes_;
    std::vector<double> coeffs_;  // column-major, outputs fastest
    int outputs_ = 1;
};

// Shape checks of a surrogate against its multilinear source (plan: "check
// positivity, monotonicity where physically expected, end behavior and extrema
// before use"). The source is sampled at its nodes and cell midpoints (every
// axis subdivided `subdivisions` times).
struct SmoothCheck {
    std::string name;
    double max_abs_error = 0;       // |spline - source| at the source nodes (interpolation error, ~0)
    double max_abs_deviation = 0;   // |spline - multilinear source| at interior sample points
    double max_rel_deviation = 0;   // relative to max(|source|, floor)
    double min_value = 0;           // smallest spline value on the samples
    bool positive = true;           // spline > 0 wherever the source is > 0 (when the source is positive)
    bool monotone = true;           // along `monotone_axis` (when the source is monotone there)
    double overshoot = 0;           // largest excess above the max (or below the min) of the cell's corner values
    std::string note;
};

// `monotone_axis` < 0: no monotonicity check. `positive_required`: report a
// non-positive spline value where the source is positive as an error.
SmoothCheck check_surrogate(const SmoothTable& spline, const Table& source, int monotone_axis, bool positive_required,
                            int subdivisions = 4, Diagnostics* diags = nullptr);

}  // namespace strangetide::nlp
