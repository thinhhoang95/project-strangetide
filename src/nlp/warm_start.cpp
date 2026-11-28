#include "strangetide/nlp/warm_start.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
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
    r.lam_t0 = 0;
    r.lam_tlink = 0;
    r.lam_x.assign(r.x.size(), NlpX{});
    r.lam_xm.assign(r.xm.size(), NlpX{});
    r.lam_u.assign(r.u.size(), NlpU{});
    r.lam_defect.assign(r.u.size(), NlpX{});
    r.lam_defect_mid.clear();
    r.lam_link = NlpX{};
    r.lam_path.clear();
    r.lam_path_mid.clear();
    r.lam_event.clear();
}

// Node multipliers on a new mesh: interior values as densities per trapezoidal
// weight (re-weighted); the two end nodes copied unscaled (an O(1) impulse such
// as a level-off or a fixed state); the end densities taken from their
// neighbours for the interpolation (an end value is no density, and it is 0
// where the constraint starts at node 1).
template <class Get, class Set>
void remesh_nodes(const std::vector<double>& tau_old, const std::vector<double>& tau_new, std::size_t count, Get get,
                  Set set) {
    const std::size_t n_old = tau_old.size() - 1, n_new = tau_new.size() - 1;
    const std::vector<double> w_old = node_weights(tau_old), w_new = node_weights(tau_new);
    std::vector<double> density(n_old + 1, 0.0);
    for (std::size_t c = 0; c < count; ++c) {
        for (std::size_t i = 0; i <= n_old; ++i) density[i] = w_old[i] > 0 ? get(i, c) / w_old[i] : 0.0;
        if (n_old >= 2) {
            density[0] = density[1];
            density[n_old] = density[n_old - 1];
        }
        for (std::size_t j = 0; j <= n_new; ++j) {
            const double v = j == 0 ? get(0, c) : j == n_new ? get(n_old, c) : interp1(tau_old, density, tau_new[j]) * w_new[j];
            set(j, c, v);
        }
    }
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
    o.lam_x.assign(n_new + 1, NlpX{});
    if (r.lam_x.size() == r.tau.size()) {
        remesh_nodes(
            r.tau, tau, kNx, [&](std::size_t i, std::size_t c) { return r.lam_x[i][c]; },
            [&](std::size_t j, std::size_t c, double v) { o.lam_x[j][c] = v; });
    }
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
    // Node path multipliers (see remesh_nodes).
    o.lam_path.clear();
    for (const auto& [name, lam] : r.lam_path) {
        std::vector<double> out(n_new + 1, 0.0);
        if (lam.size() == r.tau.size()) {
            remesh_nodes(
                r.tau, tau, 1, [&](std::size_t i, std::size_t) { return lam[i]; },
                [&](std::size_t j, std::size_t, double v) { out[j] = v; });
        }
        o.lam_path[name] = std::move(out);
    }
    // Midpoint path multipliers (collocation): interpolated, scaled with the interval.
    o.lam_path_mid.clear();
    for (const auto& [name, lam] : r.lam_path_mid) {
        std::vector<double> out(n_new, 0.0);
        if (lam.size() == m_old.size()) {
            for (std::size_t j = 0; j < n_new; ++j) out[j] = interp1(m_old, lam, m_new[j]) * hratio[j];
        }
        o.lam_path_mid[name] = std::move(out);
    }
    return o;
}

bool compatible(const WarmStart& w, const ArrivalSpec& spec, std::string* why) {
    auto fail = [&](const std::string& m) {
        if (why) *why = m;
        return false;
    };
    if (spec.phases.empty()) return fail("the spec has no phases");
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
    o.lam_soft_slack.clear();
    for (PhaseRecord& r : o.phases) clear_duals(r);
    return o;
}

namespace {

// Total station length of the holds lying beyond station s (their laps do not
// bring the gate closer). `holds`: (begin, end) station spans.
double hold_length_after(const std::vector<std::pair<double, double>>& holds, double s) {
    double sum = 0;
    for (const auto& [a, b] : holds) {
        if (a >= s - 1e-6) sum += b - a;
    }
    return sum;
}

// Every length-proportional multiplier of a record scaled by r (the interval
// lengths scale with the phase duration).
void scale_interval_duals(PhaseRecord& r, double ratio) {
    if (!r.has_duals || std::abs(ratio - 1.0) < 1e-12) return;
    for (NlpU& l : r.lam_u) {
        for (double& v : l) v *= ratio;
    }
    for (NlpX& l : r.lam_xm) {
        for (double& v : l) v *= ratio;
    }
    for (NlpX& l : r.lam_defect_mid) {
        for (double& v : l) v *= ratio;
    }
    for (auto& [name, lam] : r.lam_path) {
        // Interior nodes: densities x weights; the end nodes are impulses.
        for (std::size_t i = 1; i + 1 < lam.size(); ++i) lam[i] *= ratio;
    }
    for (auto& [name, lam] : r.lam_path_mid) {
        for (double& v : lam) v *= ratio;
    }
    for (std::size_t i = 1; i + 1 < r.lam_x.size(); ++i) {
        for (double& v : r.lam_x[i]) v *= ratio;
    }
}

// Stations of a record mapped affinely from [a0, a1] onto [b, e].
void map_stations(PhaseRecord& r, double a0, double a1, double b, double e) {
    const double ratio = a1 - a0 > 1.0 ? (e - b) / (a1 - a0) : 1.0;
    for (NlpX& x : r.x) x[kS] = b + (x[kS] - a0) * ratio;
    for (NlpX& x : r.xm) x[kS] = b + (x[kS] - a0) * ratio;
}

}  // namespace

WarmStart splice_warm_start(const WarmStart& prev, const ArrivalSpec& spec, const WarmStart& guess,
                            const SpliceOptions& opt, SpliceReport* report) {
    SpliceReport rep;
    WarmStart out;
    out.transcription = prev.transcription;
    out.source = "splice";
    out.duals_optimal = prev.duals_optimal;
    out.gate_station = spec.gate_station;
    out.t0 = spec.t0;
    bool rescaled = false;

    // Holding spans of both structures (distances to the gate exclude them).
    std::vector<std::pair<double, double>> holds_old, holds_new;
    for (const PhaseRecord& r : prev.phases) {
        if (r.kind == PhaseKind::Hold) holds_old.emplace_back(r.s_begin, r.s_end);
    }
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        const PhaseSpec& p = spec.phases[k];
        if (p.kind != PhaseKind::Hold || p.end != PhaseSpec::End::Station) continue;
        const double b = k > 0 && spec.phases[k - 1].end == PhaseSpec::End::Station ? spec.phases[k - 1].end_station
                                                                                   : p.s_begin_guess;
        holds_new.emplace_back(b, p.end_station);
    }
    auto dist_old = [&](double s) { return prev.gate_station - s - hold_length_after(holds_old, s); };
    auto dist_new = [&](double s) { return spec.gate_station - s - hold_length_after(holds_new, s); };

    // The previous trajectory as a function of the distance to its gate (holds
    // left out).
    std::vector<double> d_old, t_old;
    std::vector<NlpX> x_old;
    std::vector<NlpU> u_old;
    for (std::size_t k = 0; k < prev.phases.size(); ++k) {
        const PhaseRecord& r = prev.phases[k];
        if (r.kind == PhaseKind::Hold) continue;
        for (std::size_t i = k == 0 ? 0 : 1; i < r.x.size(); ++i) {
            const double d = dist_old(r.x[i][kS]);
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
    std::string last_matched;  // id of the previous output phase when it was matched
    for (std::size_t k = 0; k < spec.phases.size(); ++k) {
        const PhaseSpec& P = spec.phases[k];
        const PhaseRecord* R = prev.find(P.id);
        const PhaseRecord* G = guess.find(P.id);
        PhaseRecord r;
        const double b = last_e;
        // A floating end stays short of the next fixed station (its anchor).
        auto floating_end = [&](double e) {
            if (P.anchor_station > b + 2.0) e = std::min(e, P.anchor_station - 1.0);
            return std::max(e, b + 1.0);
        };
        if (R) {
            r = remesh(*R, P.tau);
            double e = 0;
            if (P.end == PhaseSpec::End::Station) {
                e = P.end_station;
            } else {
                const double shift = R->anchor_label == P.anchor_label ? P.anchor_station - R->anchor_station
                                                                       : spec.gate_station - prev.gate_station;
                e = R->s_end + shift;
                if (!(e > b) && G) e = G->s_end;
                e = floating_end(e);
            }
            const double old_len = R->s_end - R->s_begin;
            const double span = old_len > 1.0 && e > b ? (e - b) / old_len : 1.0;
            map_stations(r, R->s_begin, R->s_end, b, b + (R->s_end - R->s_begin) * span);
            r.duration = P.kind == PhaseKind::Transit ? P.duration_guess
                                                      : std::clamp(R->duration * span, P.duration_lb, P.duration_ub);
            const double ratio = R->duration > 0 ? r.duration / R->duration : 1.0;
            if (std::abs(ratio - 1.0) > 0.02) rescaled = true;
            if (!opt.keep_duals) {
                clear_duals(r);
            } else {
                scale_interval_duals(r, ratio);
                // The linkage multiplier pairs this phase with its predecessor: kept
                // only when that predecessor is the same phase, matched as well.
                const auto it = std::find_if(prev.phases.begin(), prev.phases.end(),
                                             [&](const PhaseRecord& q) { return q.id == P.id; });
                const bool same_pred = k > 0 && !last_matched.empty() && last_matched == spec.phases[k - 1].id &&
                                       it != prev.phases.begin() && std::prev(it)->id == last_matched;
                if (!same_pred) {
                    r.lam_link = NlpX{};
                    r.lam_tlink = 0.0;
                }
            }
            rep.matched.push_back(P.id);
        } else if (opt.unmatched == SpliceOptions::Unmatched::DistanceToGate && P.kind != PhaseKind::Hold &&
                   pos.size() >= 2 && G) {
            r = *G;
            const double e = P.end == PhaseSpec::End::Station ? P.end_station : floating_end(G->s_end);
            auto at = [&](double s) {
                NlpX x = interp(pos, xs, dist_new(s));
                x[kS] = s;
                return x;
            };
            for (std::size_t i = 0; i < r.x.size(); ++i) r.x[i] = at(b + P.tau[i] * (e - b));
            for (std::size_t i = 0; i < r.u.size(); ++i) {
                const double tm = 0.5 * (P.tau[i] + P.tau[i + 1]);
                r.u[i] = interp(pos, us, dist_new(b + tm * (e - b)));
                // Within this phase's control bounds (a cruise state mapped into a
                // descent, a speedbrake into a cruise).
                r.u[i][kGammaU] = std::clamp(r.u[i][kGammaU], P.gamma_min, P.gamma_max);
                r.u[i][kEta] = std::clamp(r.u[i][kEta], 0.0, 1.0);
                r.u[i][kSb] = P.speedbrake ? std::clamp(r.u[i][kSb], 0.0, 1.0) : 0.0;
                if (!r.xm.empty()) r.xm[i] = at(b + tm * (e - b));
            }
            const double dur = interp1(pos, ts, dist_new(e)) - interp1(pos, ts, dist_new(b));
            r.duration = P.kind == PhaseKind::Transit ? P.duration_guess
                         : dur > P.duration_lb        ? std::min(dur, P.duration_ub)
                                                      : G->duration;
            clear_duals(r);
            rep.remapped.push_back(P.id);
        } else if (G) {
            r = *G;
            // Onto the span its predecessor left (no station jump at the linkage).
            const double e = P.end == PhaseSpec::End::Station ? P.end_station : floating_end(G->s_end);
            map_stations(r, G->x.front()[kS], G->x.back()[kS], b, e);
            clear_duals(r);
            rep.filled.push_back(P.id);
        } else {
            continue;  // no source at all: the caller's compatible() check will report it
        }
        last_matched = R ? P.id : std::string();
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
    out.soft_slacks = prev.soft_slacks;
    for (const auto& [id, s] : guess.soft_slacks) out.soft_slacks.try_emplace(id, s);
    out.soft_slack_vars = prev.soft_slack_vars;
    for (const auto& [id, v] : guess.soft_slack_vars) out.soft_slack_vars.try_emplace(id, v);
    if (opt.keep_duals) out.lam_soft_slack = prev.lam_soft_slack;
    out.partial = !rep.filled.empty() || !rep.remapped.empty() || !rep.dropped.empty() || rescaled;
    if (report) *report = rep;
    return out;
}

}  // namespace strangetide::nlp
