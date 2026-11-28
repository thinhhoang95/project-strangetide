#include "strangetide/nlp/smooth_table.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace strangetide::nlp {

namespace {

// Dense LU with partial pivoting (the collocation matrices are small and banded).
struct Lu {
    std::size_t n = 0;
    std::vector<double> a;
    std::vector<std::size_t> piv;

    explicit Lu(std::vector<double> m, std::size_t size) : n(size), a(std::move(m)), piv(size) {
        for (std::size_t k = 0; k < n; ++k) {
            std::size_t p = k;
            for (std::size_t i = k + 1; i < n; ++i) {
                if (std::abs(a[i * n + k]) > std::abs(a[p * n + k])) p = i;
            }
            piv[k] = p;
            if (p != k) {
                for (std::size_t j = 0; j < n; ++j) std::swap(a[k * n + j], a[p * n + j]);
            }
            const double d = a[k * n + k];
            if (d == 0.0) throw std::runtime_error("smooth table: singular collocation matrix");
            for (std::size_t i = k + 1; i < n; ++i) {
                const double f = a[i * n + k] / d;
                a[i * n + k] = f;
                for (std::size_t j = k + 1; j < n; ++j) a[i * n + j] -= f * a[k * n + j];
            }
        }
    }

    void solve(std::vector<double>& b) const {
        // Whole rows (with their L multipliers) were swapped during the
        // factorization, so P A = L U: apply every interchange first, then
        // forward-substitute (interleaving them would mix row positions).
        for (std::size_t k = 0; k < n; ++k) {
            if (piv[k] != k) std::swap(b[k], b[piv[k]]);
        }
        for (std::size_t k = 0; k < n; ++k) {
            for (std::size_t i = k + 1; i < n; ++i) b[i] -= a[i * n + k] * b[k];
        }
        for (std::size_t k = n; k-- > 0;) {
            double s = b[k];
            for (std::size_t j = k + 1; j < n; ++j) s -= a[k * n + j] * b[j];
            b[k] = s / a[k * n + k];
        }
    }
};

// Knot span index mu with U[mu] <= x < U[mu+1] (x clamped to the knot range).
std::size_t find_span(const std::vector<double>& U, int p, std::size_t nc, double x) {
    const auto pp = static_cast<std::size_t>(p);
    if (x >= U[nc]) return nc - 1;
    if (x <= U[pp]) return pp;
    std::size_t lo = pp, hi = nc;
    while (hi - lo > 1) {
        const std::size_t mid = (lo + hi) / 2;
        if (x < U[mid]) hi = mid; else lo = mid;
    }
    return lo;
}

// Non-zero basis functions N_{mu-p..mu}(x) (The NURBS Book, A2.2).
void basis(const std::vector<double>& U, int p, std::size_t mu, double x, double* N) {
    double left[8], right[8];
    N[0] = 1.0;
    for (int j = 1; j <= p; ++j) {
        left[j] = x - U[mu + 1 - static_cast<std::size_t>(j)];
        right[j] = U[mu + static_cast<std::size_t>(j)] - x;
        double saved = 0.0;
        for (int r = 0; r < j; ++r) {
            const double den = right[r + 1] + left[j - r];
            const double temp = den != 0.0 ? N[r] / den : 0.0;
            N[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        N[j] = saved;
    }
}

std::vector<double> make_knots(const std::vector<double>& x, int p) {
    const std::size_t n = x.size();
    std::vector<double> U;
    for (int i = 0; i <= p; ++i) U.push_back(x.front());
    if (p == 3) {
        for (std::size_t i = 2; i + 2 < n; ++i) U.push_back(x[i]);  // not-a-knot: x_2 .. x_{n-3}
    } else if (p == 2) {
        for (std::size_t i = 1; i + 2 < n; ++i) U.push_back(0.5 * (x[i] + x[i + 1]));
    } else if (p == 1) {
        for (std::size_t i = 1; i + 1 < n; ++i) U.push_back(x[i]);
    }
    for (int i = 0; i <= p; ++i) U.push_back(x.back());
    return U;
}

}  // namespace

SmoothTable SmoothTable::fit(std::string name, const std::vector<std::vector<double>>& grid,
                             const std::vector<double>& values, int outputs, int pad, int max_degree) {
    return fit(std::move(name), grid, values, outputs, pad, std::vector<int>(grid.size(), max_degree));
}

SmoothTable SmoothTable::fit(std::string name, const std::vector<std::vector<double>>& grid,
                             const std::vector<double>& values, int outputs, int pad,
                             const std::vector<int>& max_degrees) {
    if (max_degrees.size() != grid.size()) {
        throw std::invalid_argument("smooth table '" + name + "': max_degrees size mismatch");
    }
    SmoothTable base = fit_raw(name, grid, values, outputs, 0, max_degrees);
    if (pad <= 0) return base;
    // Padded grid, valued by the unpadded spline's end polynomials.
    const std::size_t d = grid.size();
    const auto P = static_cast<std::size_t>(pad);
    std::vector<std::vector<double>> xg(d);
    for (std::size_t k = 0; k < d; ++k) {
        const std::vector<double>& x = grid[k];
        const std::size_t n = x.size();
        const double h0 = x[1] - x[0], h1 = x[n - 1] - x[n - 2];
        for (std::size_t i = P; i >= 1; --i) xg[k].push_back(x[0] - static_cast<double>(i) * h0);
        xg[k].insert(xg[k].end(), x.begin(), x.end());
        for (std::size_t i = 1; i <= P; ++i) xg[k].push_back(x.back() + static_cast<double>(i) * h1);
    }
    const auto m = static_cast<std::size_t>(outputs);
    std::size_t points = 1;
    for (const auto& x : xg) points *= x.size();
    std::vector<double> v(points * m);
    std::vector<std::size_t> idx(d, 0);
    std::vector<double> xp(d), out(m);
    for (std::size_t flat = 0; flat < points; ++flat) {
        // Row-major: the last axis fastest.
        std::size_t rem = flat;
        for (std::size_t k = d; k-- > 0;) {
            idx[k] = rem % xg[k].size();
            rem /= xg[k].size();
            xp[k] = xg[k][idx[k]];
        }
        base.eval_extrapolated(xp, out);
        for (std::size_t o = 0; o < m; ++o) v[flat * m + o] = out[o];
    }
    SmoothTable t = fit_raw(std::move(name), xg, v, outputs, 0, max_degrees);
    for (std::size_t k = 0; k < d; ++k) {
        t.axes_[k].data_lo = grid[k].front();
        t.axes_[k].data_hi = grid[k].back();
    }
    return t;
}

SmoothTable SmoothTable::fit_raw(std::string name, const std::vector<std::vector<double>>& grid,
                                 const std::vector<double>& values, int outputs, int pad,
                                 const std::vector<int>& max_degrees) {
    const std::size_t d = grid.size();
    if (d == 0 || d > 4) throw std::invalid_argument("smooth table '" + name + "': 1 to 4 dimensions");
    const auto m = static_cast<std::size_t>(outputs);
    std::vector<std::size_t> n(d);
    std::size_t total = m;
    for (std::size_t k = 0; k < d; ++k) {
        n[k] = grid[k].size();
        if (n[k] < 2) throw std::invalid_argument("smooth table '" + name + "': every axis needs >= 2 points");
        for (std::size_t i = 1; i < n[k]; ++i) {
            if (!(grid[k][i] > grid[k][i - 1])) throw std::invalid_argument("smooth table '" + name + "': axis not increasing");
        }
        total *= n[k];
    }
    if (values.size() != total) throw std::invalid_argument("smooth table '" + name + "': value count mismatch");

    // Working array: column-major, outputs fastest: o + m (i0 + n0 (i1 + ...)).
    auto strides = [&](const std::vector<std::size_t>& dims) {
        std::vector<std::size_t> st(d);
        std::size_t s = m;
        for (std::size_t k = 0; k < d; ++k) {
            st[k] = s;
            s *= dims[k];
        }
        return st;
    };
    std::vector<double> w(total);
    {
        // Source: row-major, last axis fastest, outputs innermost.
        std::vector<std::size_t> rs(d);
        std::size_t s = m;
        for (std::size_t k = d; k-- > 0;) {
            rs[k] = s;
            s *= n[k];
        }
        const auto cs = strides(n);
        std::vector<std::size_t> idx(d, 0);
        for (std::size_t flat = 0; flat < total / m; ++flat) {
            std::size_t src = 0, dst = 0;
            for (std::size_t k = 0; k < d; ++k) {
                src += idx[k] * rs[k];
                dst += idx[k] * cs[k];
            }
            for (std::size_t o = 0; o < m; ++o) w[dst + o] = values[src + o];
            for (std::size_t k = 0; k < d; ++k) {
                if (++idx[k] < n[k]) break;
                idx[k] = 0;
            }
        }
    }

    SmoothTable t;
    t.name_ = std::move(name);
    t.outputs_ = outputs;
    t.axes_.resize(d);
    std::vector<std::vector<double>> xg = grid;
    // Pad axis by axis (linear extrapolation of the data along that axis).
    const auto P = static_cast<std::size_t>(std::max(pad, 0));
    for (std::size_t k = 0; k < d; ++k) {
        t.axes_[k].data_lo = grid[k].front();
        t.axes_[k].data_hi = grid[k].back();
        if (P == 0) continue;
        std::vector<double>& x = xg[k];
        const double h0 = x[1] - x[0], h1 = x[n[k] - 1] - x[n[k] - 2];
        std::vector<double> xp;
        for (std::size_t i = P; i >= 1; --i) xp.push_back(x[0] - static_cast<double>(i) * h0);
        xp.insert(xp.end(), x.begin(), x.end());
        for (std::size_t i = 1; i <= P; ++i) xp.push_back(x.back() + static_cast<double>(i) * h1);
        std::vector<std::size_t> np = n;
        np[k] = n[k] + 2 * P;
        const auto so = strides(n), sn = strides(np);
        std::size_t total_new = m;
        for (std::size_t j = 0; j < d; ++j) total_new *= np[j];
        std::vector<double> wn(total_new, 0.0);
        // Iterate over every fiber along axis k.
        std::vector<std::size_t> idx(d, 0);
        const std::size_t fibers = total / (m * n[k]);
        for (std::size_t f = 0; f < fibers; ++f) {
            std::size_t base_o = 0, base_n = 0;
            for (std::size_t j = 0; j < d; ++j) {
                if (j == k) continue;
                base_o += idx[j] * so[j];
                base_n += idx[j] * sn[j];
            }
            for (std::size_t o = 0; o < m; ++o) {
                auto at = [&](std::size_t i) { return w[base_o + o + i * so[k]]; };
                for (std::size_t i = 0; i < n[k]; ++i) wn[base_n + o + (i + P) * sn[k]] = at(i);
                const double d0 = at(1) - at(0), d1 = at(n[k] - 1) - at(n[k] - 2);
                for (std::size_t i = 1; i <= P; ++i) {
                    wn[base_n + o + (P - i) * sn[k]] = at(0) - static_cast<double>(i) * d0;
                    wn[base_n + o + (n[k] - 1 + P + i) * sn[k]] = at(n[k] - 1) + static_cast<double>(i) * d1;
                }
            }
            for (std::size_t j = 0; j < d; ++j) {
                if (j == k) continue;
                if (++idx[j] < n[j]) break;
                idx[j] = 0;
            }
        }
        x = xp;
        n = np;
        w = std::move(wn);
        total = total_new;
    }

    // Interpolation along each axis: solve the collocation system on every fiber.
    for (std::size_t k = 0; k < d; ++k) {
        Axis& ax = t.axes_[k];
        const std::vector<double>& x = xg[k];
        ax.degree =
            static_cast<int>(std::min<std::size_t>(static_cast<std::size_t>(std::clamp(max_degrees[k], 1, 3)), n[k] - 1));
        ax.knots = make_knots(x, ax.degree);
        ax.eval_lo = x.front();
        ax.eval_hi = x.back();
        const std::size_t nc = n[k];
        std::vector<double> A(nc * nc, 0.0);
        double N[8];
        for (std::size_t i = 0; i < nc; ++i) {
            const std::size_t mu = find_span(ax.knots, ax.degree, nc, x[i]);
            basis(ax.knots, ax.degree, mu, x[i], N);
            for (int r = 0; r <= ax.degree; ++r) A[i * nc + mu - static_cast<std::size_t>(ax.degree) + static_cast<std::size_t>(r)] = N[r];
        }
        const Lu lu(std::move(A), nc);
        const auto st = strides(n);
        std::vector<std::size_t> idx(d, 0);
        const std::size_t fibers = total / (m * n[k]);
        std::vector<double> b(nc);
        for (std::size_t f = 0; f < fibers; ++f) {
            std::size_t base = 0;
            for (std::size_t j = 0; j < d; ++j) {
                if (j != k) base += idx[j] * st[j];
            }
            for (std::size_t o = 0; o < m; ++o) {
                for (std::size_t i = 0; i < nc; ++i) b[i] = w[base + o + i * st[k]];
                lu.solve(b);
                for (std::size_t i = 0; i < nc; ++i) w[base + o + i * st[k]] = b[i];
            }
            for (std::size_t j = 0; j < d; ++j) {
                if (j == k) continue;
                if (++idx[j] < n[j]) break;
                idx[j] = 0;
            }
        }
    }
    t.coeffs_ = std::move(w);
    return t;
}

SmoothTable SmoothTable::from_table(const Table& table, int pad, int subdivisions) {
    std::vector<std::vector<double>> grid;
    for (const TableAxis& ax : table.axes()) grid.push_back(ax.values);
    if (subdivisions <= 1) return fit(table.name(), grid, table.values(), 1, pad);
    // Dense samples of the multilinear interpolant (row-major, last axis fastest).
    const auto sub = static_cast<std::size_t>(subdivisions);
    std::vector<std::vector<double>> dense(grid.size());
    for (std::size_t k = 0; k < grid.size(); ++k) {
        for (std::size_t i = 0; i + 1 < grid[k].size(); ++i) {
            for (std::size_t j = 0; j < sub; ++j) {
                dense[k].push_back(grid[k][i] + (grid[k][i + 1] - grid[k][i]) * static_cast<double>(j) / static_cast<double>(sub));
            }
        }
        dense[k].push_back(grid[k].back());
    }
    std::size_t points = 1;
    for (const auto& x : dense) points *= x.size();
    std::vector<double> v(points), xp(dense.size());
    for (std::size_t flat = 0; flat < points; ++flat) {
        std::size_t rem = flat;
        for (std::size_t k = dense.size(); k-- > 0;) {
            xp[k] = dense[k][rem % dense[k].size()];
            rem /= dense[k].size();
        }
        v[flat] = table.eval(xp);
    }
    return fit(table.name(), dense, v, 1, pad);
}

std::vector<std::vector<double>> SmoothTable::knot_vectors() const {
    std::vector<std::vector<double>> k;
    for (const Axis& a : axes_) k.push_back(a.knots);
    return k;
}

std::vector<long long> SmoothTable::degrees() const {
    std::vector<long long> p;
    for (const Axis& a : axes_) p.push_back(a.degree);
    return p;
}

void SmoothTable::eval(std::span<const double> x, std::span<double> out, bool* out_of_domain) const {
    eval_impl(x, out, out_of_domain, true);
}

void SmoothTable::eval_extrapolated(std::span<const double> x, std::span<double> out) const {
    eval_impl(x, out, nullptr, false);
}

void SmoothTable::eval_impl(std::span<const double> x, std::span<double> out, bool* out_of_domain, bool clamp) const {
    const std::size_t d = axes_.size();
    const auto m = static_cast<std::size_t>(outputs_);
    std::size_t mu[4];
    double N[4][8];
    std::size_t stride[4];
    std::size_t s = m;
    for (std::size_t k = 0; k < d; ++k) {
        const Axis& ax = axes_[k];
        const std::size_t nc = ax.coefficient_count();
        double xv = x[k];
        if (out_of_domain && (xv < ax.data_lo - 1e-9 * (1 + std::abs(ax.data_lo)) ||
                              xv > ax.data_hi + 1e-9 * (1 + std::abs(ax.data_hi)))) {
            *out_of_domain = true;
        }
        if (clamp) xv = std::clamp(xv, ax.eval_lo, ax.eval_hi);
        mu[k] = find_span(ax.knots, ax.degree, nc, xv);
        basis(ax.knots, ax.degree, mu[k], xv, N[k]);
        stride[k] = s;
        s *= nc;
    }
    for (std::size_t o = 0; o < m; ++o) out[o] = 0.0;
    // Tensor contraction over the (p+1)^d non-zero coefficients.
    std::size_t cnt[4] = {0, 0, 0, 0};
    for (;;) {
        double wgt = 1.0;
        std::size_t off = 0;
        for (std::size_t k = 0; k < d; ++k) {
            wgt *= N[k][cnt[k]];
            off += (mu[k] - static_cast<std::size_t>(axes_[k].degree) + cnt[k]) * stride[k];
        }
        if (wgt != 0.0) {
            for (std::size_t o = 0; o < m; ++o) out[o] += wgt * coeffs_[off + o];
        }
        std::size_t k = 0;
        for (; k < d; ++k) {
            if (++cnt[k] <= static_cast<std::size_t>(axes_[k].degree)) break;
            cnt[k] = 0;
        }
        if (k == d) break;
    }
}

double SmoothTable::eval1(std::span<const double> x, int output) const {
    std::vector<double> out(static_cast<std::size_t>(outputs_));
    eval(x, out);
    return out[static_cast<std::size_t>(output)];
}

SmoothTable SmoothTable::derivative(std::size_t dim) const {
    SmoothTable r = *this;
    r.name_ = name_ + "/d" + std::to_string(dim);
    const Axis& ax = axes_[dim];
    const std::size_t d = axes_.size();
    const auto m = static_cast<std::size_t>(outputs_);
    const std::size_t nc = ax.coefficient_count();
    const int p = ax.degree;
    Axis& nax = r.axes_[dim];
    if (p == 0) {  // piecewise constant: derivative zero
        std::fill(r.coeffs_.begin(), r.coeffs_.end(), 0.0);
        return r;
    }
    nax.degree = p - 1;
    nax.knots.assign(ax.knots.begin() + 1, ax.knots.end() - 1);
    std::vector<std::size_t> n(d);
    for (std::size_t k = 0; k < d; ++k) n[k] = axes_[k].coefficient_count();
    std::vector<std::size_t> nn = n;
    nn[dim] = nc - 1;
    auto strides = [&](const std::vector<std::size_t>& dims) {
        std::vector<std::size_t> st(d);
        std::size_t s = m;
        for (std::size_t k = 0; k < d; ++k) {
            st[k] = s;
            s *= dims[k];
        }
        return std::pair{st, s};
    };
    const auto [so, total_o] = strides(n);
    const auto [sn, total_n] = strides(nn);
    std::vector<double> q(total_n, 0.0);
    std::vector<std::size_t> idx(d, 0);
    const std::size_t fibers = total_o / (m * nc);
    for (std::size_t f = 0; f < fibers; ++f) {
        std::size_t bo = 0, bn = 0;
        for (std::size_t j = 0; j < d; ++j) {
            if (j == dim) continue;
            bo += idx[j] * so[j];
            bn += idx[j] * sn[j];
        }
        for (std::size_t o = 0; o < m; ++o) {
            for (std::size_t i = 0; i + 1 < nc; ++i) {
                const double den = ax.knots[i + static_cast<std::size_t>(p) + 1] - ax.knots[i + 1];
                const double c1 = coeffs_[bo + o + (i + 1) * so[dim]], c0 = coeffs_[bo + o + i * so[dim]];
                q[bn + o + i * sn[dim]] = den > 0.0 ? p * (c1 - c0) / den : 0.0;
            }
        }
        for (std::size_t j = 0; j < d; ++j) {
            if (j == dim) continue;
            if (++idx[j] < n[j]) break;
            idx[j] = 0;
        }
    }
    r.coeffs_ = std::move(q);
    return r;
}

SmoothTable SmoothTable::select_outputs(const std::vector<int>& which) const {
    SmoothTable r = *this;
    const auto m = static_cast<std::size_t>(outputs_);
    const std::size_t blocks = coeffs_.size() / m;
    r.outputs_ = static_cast<int>(which.size());
    r.coeffs_.assign(blocks * which.size(), 0.0);
    for (std::size_t b = 0; b < blocks; ++b) {
        for (std::size_t j = 0; j < which.size(); ++j) {
            r.coeffs_[b * which.size() + j] = coeffs_[b * m + static_cast<std::size_t>(which[j])];
        }
    }
    return r;
}

SmoothCheck check_surrogate(const SmoothTable& spline, const Table& source, int monotone_axis, bool positive_required,
                            int subdivisions, Diagnostics* diags) {
    SmoothCheck c;
    c.name = source.name();
    const std::size_t d = source.dimensions();
    const auto& vals = source.values();
    double vmax = 0;
    bool src_positive = true;
    for (double v : vals) {
        vmax = std::max(vmax, std::abs(v));
        if (!(v > 0)) src_positive = false;
    }
    const double floor = std::max(1e-12, 1e-6 * vmax);
    // Is the source monotone along the axis?
    bool src_monotone = false;
    if (monotone_axis >= 0 && static_cast<std::size_t>(monotone_axis) < d) {
        Diagnostics local;
        source.require_monotone_increasing(static_cast<std::size_t>(monotone_axis), local);
        src_monotone = !local.has_errors();
    }
    const SmoothTable deriv = src_monotone ? spline.derivative(static_cast<std::size_t>(monotone_axis)) : SmoothTable{};

    std::vector<std::size_t> n(d);
    for (std::size_t k = 0; k < d; ++k) n[k] = source.axes()[k].values.size();
    const auto sub = static_cast<std::size_t>(std::max(subdivisions, 1));
    // Sample index per axis: cell i, fraction j/sub (j < sub), plus the last node.
    std::vector<std::size_t> m(d);
    for (std::size_t k = 0; k < d; ++k) m[k] = (n[k] - 1) * sub + 1;
    std::vector<std::size_t> idx(d, 0);
    c.min_value = 1e300;
    std::vector<double> x(d);
    for (;;) {
        bool node = true;
        std::vector<std::size_t> cell(d);
        for (std::size_t k = 0; k < d; ++k) {
            const auto& ax = source.axes()[k].values;
            const std::size_t i = std::min(idx[k] / sub, n[k] - 2);
            const double f = static_cast<double>(idx[k] - i * sub) / static_cast<double>(sub);
            cell[k] = i;
            x[k] = ax[i] + f * (ax[i + 1] - ax[i]);
            if (idx[k] % sub != 0) node = false;
        }
        const double vs = spline.eval1(x);
        const double vt = source.eval(x);
        const double dev = std::abs(vs - vt);
        if (node) {
            c.max_abs_error = std::max(c.max_abs_error, dev);
        } else {
            c.max_abs_deviation = std::max(c.max_abs_deviation, dev);
            c.max_rel_deviation = std::max(c.max_rel_deviation, dev / std::max(std::abs(vt), floor));
            // Overshoot against the corner values of the enclosing cell.
            double lo = 1e300, hi = -1e300;
            const std::size_t corners = std::size_t{1} << d;
            for (std::size_t cc = 0; cc < corners; ++cc) {
                std::vector<double> xc(d);
                for (std::size_t k = 0; k < d; ++k) {
                    xc[k] = source.axes()[k].values[cell[k] + (((cc >> k) & 1U) != 0 ? 1 : 0)];
                }
                const double v = source.eval(xc);
                lo = std::min(lo, v);
                hi = std::max(hi, v);
            }
            c.overshoot = std::max({c.overshoot, vs - hi, lo - vs});
        }
        c.min_value = std::min(c.min_value, vs);
        if (src_positive && !(vs > 0)) c.positive = false;
        if (src_monotone && deriv.eval1(x) < -1e-9 * std::max(1.0, vmax)) c.monotone = false;
        std::size_t k = 0;
        for (; k < d; ++k) {
            if (++idx[k] < m[k]) break;
            idx[k] = 0;
        }
        if (k == d) break;
    }
    std::ostringstream os;
    os << "max |spline - multilinear| " << c.max_abs_deviation << " (" << 100.0 * c.max_rel_deviation
       << " %), overshoot " << c.overshoot << (src_monotone ? (c.monotone ? ", monotone" : ", NOT monotone") : "")
       << (src_positive ? (c.positive ? ", positive" : ", NOT positive") : "");
    c.note = os.str();
    if (diags) {
        if (positive_required && src_positive && !c.positive) {
            diags->error("nlp.surrogate.positivity", "smooth surrogate is not positive where the source is: " + c.note,
                         c.name);
        }
        if (src_monotone && !c.monotone) {
            diags->warning("nlp.surrogate.monotonicity", "smooth surrogate is not monotone: " + c.note, c.name);
        }
    }
    return c;
}

}  // namespace strangetide::nlp
