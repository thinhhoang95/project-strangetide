#include "strangetide/nlp/warm_start.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace strangetide::nlp {

const PhaseRecord* WarmStart::find(const std::string& id) const {
    for (const PhaseRecord& p : phases) {
        if (p.id == id) return &p;
    }
    return nullptr;
}

namespace {

// Interval i and fraction f of tau on a mesh.
void locate(const std::vector<double>& mesh, double tau, std::size_t& i, double& f) {
    const std::size_t n = mesh.size() - 1;
    if (tau <= mesh.front()) {
        i = 0;
        f = 0;
        return;
    }
    if (tau >= mesh.back()) {
        i = n - 1;
        f = 1;
        return;
    }
    const auto it = std::upper_bound(mesh.begin(), mesh.end(), tau);
    i = static_cast<std::size_t>(it - mesh.begin()) - 1;
    i = std::min(i, n - 1);
    f = (tau - mesh[i]) / (mesh[i + 1] - mesh[i]);
}

template <class A>
A lerp(const A& a, const A& b, double f) {
    A r{};
    for (std::size_t k = 0; k < a.size(); ++k) r[k] = a[k] + f * (b[k] - a[k]);
    return r;
}

// Piecewise-linear interpolation of values given at positions (increasing).
template <class A>
A interp(const std::vector<double>& pos, const std::vector<A>& v, double at) {
    if (v.empty()) return A{};
    if (at <= pos.front()) return v.front();
    if (at >= pos.back()) return v.back();
    const auto it = std::upper_bound(pos.begin(), pos.end(), at);
    const std::size_t j = static_cast<std::size_t>(it - pos.begin());
    const double f = (at - pos[j - 1]) / (pos[j] - pos[j - 1]);
    return lerp(v[j - 1], v[j], f);
}

double interp1(const std::vector<double>& pos, const std::vector<double>& v, double at) {
    if (v.empty()) return 0.0;
    if (at <= pos.front()) return v.front();
    if (at >= pos.back()) return v.back();
    const auto it = std::upper_bound(pos.begin(), pos.end(), at);
    const std::size_t j = static_cast<std::size_t>(it - pos.begin());
    const double f = (at - pos[j - 1]) / (pos[j] - pos[j - 1]);
    return v[j - 1] + f * (v[j] - v[j - 1]);
}

std::vector<double> mids(const std::vector<double>& tau) {
    std::vector<double> m;
    for (std::size_t i = 0; i + 1 < tau.size(); ++i) m.push_back(0.5 * (tau[i] + tau[i + 1]));
    return m;
}

// Trapezoidal node weights of a mesh.
std::vector<double> node_weights(const std::vector<double>& tau) {
    const std::size_t n = tau.size();
    std::vector<double> w(n, 0.0);
    for (std::size_t i = 0; i + 1 < n; ++i) {
        const double h = tau[i + 1] - tau[i];
        w[i] += 0.5 * h;
        w[i + 1] += 0.5 * h;
    }
    return w;
}

void clear_duals(PhaseRecord& r) {
    r.has_duals = false;
    r.lam_duration = 0;
    r.lam_x.assign(r.x.size(), NlpX{});
    r.lam_xm.assign(r.xm.size(), NlpX{});
    r.lam_u.assign(r.u.size(), NlpU{});
    r.lam_defect.assign(r.u.size(), NlpX{});
    r.lam_defect_mid.clear();
    r.lam_link = NlpX{};
    r.lam_path.clear();
    r.lam_event.clear();
}

}  // namespace

PhaseRecord remesh(const PhaseRecord& r, const std::vector<double>& tau) {
    if (r.tau == tau) return r;
    PhaseRecord o = r;
    o.tau = tau;
    const std::size_t n_new = tau.size() - 1;
    const std::vector<double> m_old = mids(r.tau), m_new = mids(tau);
    o.x.resize(n_new + 1);
    for (std::size_t j = 0; j <= n_new; ++j) o.x[j] = interp(r.tau, r.x, tau[j]);
    if (!r.xm.empty()) {
        // Piecewise linear through nodes and midpoints.
        std::vector<double> pos;
        std::vector<NlpX> val;
        for (std::size_t i = 0; i < r.u.size(); ++i) {
            pos.push_back(r.tau[i]);
            val.push_back(r.x[i]);
            pos.push_back(m_old[i]);
            val.push_back(r.xm[i]);
        }
        pos.push_back(r.tau.back());
        val.push_back(r.x.back());
        o.xm.resize(n_new);
        for (std::size_t j = 0; j < n_new; ++j) o.xm[j] = interp(pos, val, m_new[j]);
    }
    o.u.resize(n_new);
    std::vector<double> hratio(n_new, 1.0);
    std::vector<std::size_t> src(n_new, 0);
    for (std::size_t j = 0; j < n_new; ++j) {
        std::size_t i = 0;
        double f = 0;
        locate(r.tau, m_new[j], i, f);
        src[j] = i;
        o.u[j] = r.u[i];
        hratio[j] = (tau[j + 1] - tau[j]) / (r.tau[i + 1] - r.tau[i]);
    }
    if (!r.has_duals) {
        clear_duals(o);
        return o;
    }
    o.lam_x.resize(n_new + 1);
    for (std::size_t j = 0; j <= n_new; ++j) o.lam_x[j] = interp(r.tau, r.lam_x, tau[j]);
    o.lam_u.resize(n_new);
    for (std::size_t j = 0; j < n_new; ++j) {
        for (std::size_t k = 0; k < kNu; ++k) o.lam_u[j][k] = r.lam_u[src[j]][k] * hratio[j];
    }
    if (!r.lam_xm.empty()) {
        o.lam_xm.resize(n_new);
        for (std::size_t j = 0; j < n_new; ++j) {
            const NlpX v = interp(m_old, r.lam_xm, m_new[j]);
            for (std::size_t k = 0; k < kNx; ++k) o.lam_xm[j][k] = v[k] * hratio[j];
        }
    }
    // Defect multipliers (costates at the interval ends).
    {
        std::vector<double> ends(r.tau.begin() + 1, r.tau.end());
        o.lam_defect.resize(n_new);
        for (std::size_t j = 0; j < n_new; ++j) o.lam_defect[j] = interp(ends, r.lam_defect, tau[j + 1]);
    }
    if (!r.lam_defect_mid.empty()) {
        o.lam_defect_mid.resize(n_new);
        for (std::size_t j = 0; j < n_new; ++j) {
            const NlpX v = interp(m_old, r.lam_defect_mid, m_new[j]);
            for (std::size_t k = 0; k < kNx; ++k) o.lam_defect_mid[j][k] = v[k] * hratio[j];
        }
    }
    // Path multipliers: density (per trapezoidal weight), re-weighted.
    const std::vector<double> w_old = node_weights(r.tau), w_new = node_weights(tau);
    for (const auto& [name, lam] : r.lam_path) {
        std::vector<double> density(lam.size());
        for (std::size_t i = 0; i < lam.size(); ++i) density[i] = w_old[i] > 0 ? lam[i] / w_old[i] : 0.0;
        std::vector<double> out(n_new + 1);
        for (std::size_t j = 0; j <= n_new; ++j) out[j] = interp1(r.tau, density, tau[j]) * w_new[j];
        o.lam_path[name] = std::move(out);
    }
    return o;
}

bool compatible(const WarmStart& w, const ArrivalSpec& spec, std::string* why) {
    auto fail = [&](const std::string& m) {
        if (why) *why = m;
        return false;
    };
    if (w.phases.size() != spec.phases.size()) return fail("phase count differs");
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        const PhaseSpec& p = spec.phases[k];
        const PhaseRecord& r = w.phases[k];
        if (r.id != p.id) return fail("phase " + std::to_string(k) + " is " + r.id + ", expected " + p.id);
        if (r.tau.size() != p.tau.size()) return fail("mesh of " + p.id + " differs");
        for (std::size_t i = 0; i < p.tau.size(); ++i) {
            if (std::abs(r.tau[i] - p.tau[i]) > 1e-12) return fail("mesh of " + p.id + " differs");
        }
        if (r.x.size() != p.tau.size() || r.u.size() + 1 != p.tau.size()) return fail("node count of " + p.id);
    }
    return true;
}

std::string SpliceReport::summary() const {
    std::ostringstream os;
    auto list = [&](const char* what, const std::vector<std::string>& v) {
        os << what << " " << v.size();
        if (!v.empty()) {
            os << " (";
            for (std::size_t i = 0; i < v.size(); ++i) os << (i ? ", " : "") << v[i];
            os << ")";
        }
        os << "; ";
    };
    list("matched", matched);
    list("remapped", remapped);
    list("filled", filled);
    list("dropped", dropped);
    return os.str();
}

WarmStart primal_only(const WarmStart& w) {
    WarmStart o = w;
    o.has_duals = false;
    o.duals_optimal = false;
    for (PhaseRecord& r : o.phases) clear_duals(r);
    return o;
}

WarmStart splice_warm_start(const WarmStart& prev, const ArrivalSpec& spec, const WarmStart& guess,
                            const SpliceOptions& opt, SpliceReport* report) {
    SpliceReport rep;
    WarmStart out;
    out.transcription = prev.transcription;
    out.source = "splice";
    out.duals_optimal = prev.duals_optimal;
    out.gate_station = spec.gate_station;
    out.t0 = spec.t0;

    // The previous trajectory as a function of the distance to its gate.
    std::vector<double> d_old, t_old;
    std::vector<NlpX> x_old;
    std::vector<NlpU> u_old;
    for (std::size_t k = 0; k < prev.phases.size(); ++k) {
        const PhaseRecord& r = prev.phases[k];
        for (std::size_t i = k == 0 ? 0 : 1; i < r.x.size(); ++i) {
            const double d = prev.gate_station - r.x[i][kS];
            if (!d_old.empty() && d >= d_old.back()) continue;  // keep it strictly decreasing
            d_old.push_back(d);
            t_old.push_back(r.t0 + r.tau[i] * r.duration);
            x_old.push_back(r.x[i]);
            u_old.push_back(r.u[std::min(i, r.u.size() - 1)]);
        }
    }
    // As increasing positions for the interpolation helpers.
    std::vector<double> pos(d_old.size());
    std::vector<NlpX> xs(d_old.size());
    std::vector<NlpU> us(d_old.size());
    std::vector<double> ts(d_old.size());
    for (std::size_t j = 0; j < d_old.size(); ++j) {
        const std::size_t r = d_old.size() - 1 - j;
        pos[j] = d_old[r];
        xs[j] = x_old[r];
        us[j] = u_old[r];
        ts[j] = t_old[r];
    }

    double last_e = spec.x0[kS];
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        const PhaseSpec& P = spec.phases[k];
        const PhaseRecord* R = prev.find(P.id);
        const PhaseRecord* G = guess.find(P.id);
        PhaseRecord r;
        const double b = last_e;
        if (R) {
            r = remesh(*R, P.tau);
            double e = 0;
            if (P.end == PhaseSpec::End::Station) {
                e = P.end_station;
            } else {
                const double shift = R->anchor_label == P.anchor_label ? P.anchor_station - R->anchor_station
                                                                       : spec.gate_station - prev.gate_station;
                e = R->s_end + shift;
            }
            if (!(e > b) && G) e = std::max(G->s_end, b + 1.0);
            const double old_len = R->s_end - R->s_begin;
            const double ratio = old_len > 1.0 ? (e - b) / old_len : 1.0;
            for (NlpX& x : r.x) x[kS] = b + (x[kS] - R->s_begin) * ratio;
            for (NlpX& x : r.xm) x[kS] = b + (x[kS] - R->s_begin) * ratio;
            r.duration = P.kind == PhaseKind::Transit ? P.duration_guess
                                                      : std::clamp(R->duration * ratio, P.duration_lb, P.duration_ub);
            if (!opt.keep_duals) clear_duals(r);
            rep.matched.push_back(P.id);
        } else if (opt.unmatched == SpliceOptions::Unmatched::DistanceToGate && P.kind != PhaseKind::Hold &&
                   pos.size() >= 2 && G) {
            r = *G;
            const double e = P.end == PhaseSpec::End::Station ? P.end_station : std::max(G->s_end, b + 1.0);
            auto at = [&](double s) {
                NlpX x = interp(pos, xs, spec.gate_station - s);
                x[kS] = s;
                return x;
            };
            for (std::size_t i = 0; i < r.x.size(); ++i) r.x[i] = at(b + P.tau[i] * (e - b));
            for (std::size_t i = 0; i < r.u.size(); ++i) {
                const double tm = 0.5 * (P.tau[i] + P.tau[i + 1]);
                r.u[i] = interp(pos, us, spec.gate_station - (b + tm * (e - b)));
                if (!r.xm.empty()) r.xm[i] = at(b + tm * (e - b));
            }
            const double dur = interp1(pos, ts, spec.gate_station - e) - interp1(pos, ts, spec.gate_station - b);
            r.duration = P.kind == PhaseKind::Transit ? P.duration_guess
                         : dur > P.duration_lb        ? std::min(dur, P.duration_ub)
                                                      : G->duration;
            clear_duals(r);
            rep.remapped.push_back(P.id);
        } else if (G) {
            r = *G;
            clear_duals(r);
            rep.filled.push_back(P.id);
        } else {
            continue;  // no source at all: the caller's compatible() check will report it
        }
        r.id = P.id;
        r.kind = P.kind;
        r.tau = P.tau;
        r.anchor_label = P.anchor_label;
        r.anchor_station = P.anchor_station;
        r.s_begin = r.x.front()[kS];
        r.s_end = r.x.back()[kS];
        last_e = P.end == PhaseSpec::End::Station ? P.end_station : r.s_end;
        out.phases.push_back(std::move(r));
    }
    for (const PhaseRecord& r : prev.phases) {
        if (spec.find(r.id) < 0) rep.dropped.push_back(r.id);
    }
    double t = spec.t0;
    for (PhaseRecord& r : out.phases) {
        r.t0 = t;
        t += r.duration;
        if (r.has_duals) out.has_duals = true;
    }
    out.t_end = t;
    if (!out.phases.empty() && !out.phases.front().x.empty()) out.phases.front().x.front() = spec.x0;
    if (report) *report = rep;
    return out;
}

}  // namespace strangetide::nlp
