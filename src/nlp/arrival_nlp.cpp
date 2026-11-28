#include "strangetide/nlp/arrival_nlp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <sstream>

namespace strangetide::nlp {

using casadi::DM;
using casadi::Dict;
using casadi::Function;
using casadi::MX;
using casadi::Slice;

std::string_view to_string(Transcription t) {
    return t == Transcription::MultipleShooting ? "multiple-shooting" : "hermite-simpson";
}

std::string_view to_string(NlpOutcome o) {
    switch (o) {
        case NlpOutcome::Verified: return "verified";
        case NlpOutcome::Unverified: return "unverified";
        case NlpOutcome::Failed: return "failed";
    }
    return "?";
}

// ---------------------------------------------------------------------------
// MX policies for the shared stage kernel

namespace mxm {
// Unqualified calls: argument-dependent lookup finds CasADi's operators.
inline MX m_sqrt(const MX& v) { return sqrt(v); }
inline MX m_exp(const MX& v) { return exp(v); }
inline MX m_sin(const MX& v) { return sin(v); }
inline MX m_cos(const MX& v) { return cos(v); }
inline MX m_pow(const MX& a, const MX& b) { return pow(a, b); }
inline MX m_ifpos(const MX& c, const MX& a, const MX& b) { return if_else(c > MX(0.0), a, b); }
}  // namespace mxm

struct MxMath {
    using S = MX;
    static MX sqrt(const MX& v) { return mxm::m_sqrt(v); }
    static MX exp(const MX& v) { return mxm::m_exp(v); }
    static MX sin(const MX& v) { return mxm::m_sin(v); }
    static MX cos(const MX& v) { return mxm::m_cos(v); }
    static MX pow(const MX& a, const MX& b) { return mxm::m_pow(a, b); }
    static MX if_positive(const MX& c, const MX& a, const MX& b) { return mxm::m_ifpos(c, a, b); }
};

namespace {

MX call1(const Function& f, const MX& x) { return f(std::vector<MX>{x}).at(0); }

struct MxLookup {
    const Function* w = nullptr;
    const Function* wd[3] = {nullptr, nullptr, nullptr};
    const Function* r = nullptr;
    const Function* fidle = nullptr;
    const Function* fmax = nullptr;
    const Function* fff = nullptr;
    const Function* fbuf = nullptr;
    bool time_invariant = false;

    MX at(const MX& s, const MX& h, const MX& t) const {
        return time_invariant ? MX::vertcat({s, h}) : MX::vertcat({s, h, t});
    }
    void weather(const MX& s, const MX& h, const MX& t, MX* out) const {
        const MX v = call1(*w, at(s, h, t));
        for (casadi_int i = 0; i < static_cast<casadi_int>(kWeatherFields); ++i) out[i] = v(i);
    }
    void wind_d(int dim, const MX& s, const MX& h, const MX& t, MX* out) const {
        if (dim == 2 && time_invariant) {
            for (std::size_t i = 0; i < kWindDerivFields; ++i) out[i] = MX(0.0);
            return;
        }
        const MX v = call1(*wd[dim], at(s, h, t));
        for (casadi_int i = 0; i < static_cast<casadi_int>(kWindDerivFields); ++i) out[i] = v(i);
    }
    void route(const MX& s, MX* out) const {
        const MX v = call1(*r, s);
        for (casadi_int i = 0; i < static_cast<casadi_int>(kRouteFields); ++i) out[i] = v(i);
    }
    MX idle(const MX& hp, const MX& mach) const { return call1(*fidle, MX::vertcat({hp, mach})); }
    MX max_climb(const MX& hp, const MX& mach) const { return call1(*fmax, MX::vertcat({hp, mach})); }
    MX fuel_flow(const MX& hp, const MX& mach, const MX& tpe) const { return call1(*fff, MX::vertcat({hp, mach, tpe})); }
    MX buffet(const MX& mach) const { return call1(*fbuf, mach); }
};

Function make_bspline(const std::string& name, const SmoothTable& t) {
    std::vector<casadi_int> deg;
    for (long long d : t.degrees()) deg.push_back(static_cast<casadi_int>(d));
    return Function::bspline(name, t.knot_vectors(), t.coefficients(), deg, t.outputs());
}

// Aux output rows of the stage function (see ArrivalNlp::aux_names).
constexpr casadi_int A_CAS = 0, A_MACH = 1, A_HP = 2, A_EAS = 3, A_Q = 4, A_P = 5, A_G = 6, A_CLB = 7, A_CLMAX = 8,
                     A_RATIO = 9, A_HMSL = 10, A_N = 11;
// State / control rows as CasADi indices.
constexpr casadi_int cS = 0, cH = 1, cM = 3, cGam = 0, cEta = 1, cSb = 2;
constexpr casadi_int cNx = static_cast<casadi_int>(kNx), cNu = static_cast<casadi_int>(kNu),
                     cCfg = static_cast<casadi_int>(kCfgSize);

const std::array<double, kNx> kXs = {1e5, 1e4, 1e2, 1e4};   // m, m, m/s, kg
const std::array<double, kNu> kUs = {0.05, 1.0, 1.0};       // rad, -, -
constexpr double kTs = 1e3;                                  // s
constexpr double kJs = 100.0;                                // kg

DM column(const std::array<double, kNx>& a) { return DM(std::vector<double>(a.begin(), a.end())); }
DM column(const std::array<double, kNu>& a) { return DM(std::vector<double>(a.begin(), a.end())); }
DM row(const std::vector<double>& v) { return DM(v).T(); }

double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

casadi::Function make_stage_function(const Surrogates& sg, const ModelConstants& K, const Dict& options) {
    // The B-spline functions are held by the call nodes of the stage graph.
    const Function fw = make_bspline("wx", sg.weather);
    const Function fwd[3] = {make_bspline("wx_ds", sg.weather_ds), make_bspline("wx_dh", sg.weather_dh),
                             sg.time_invariant ? Function() : make_bspline("wx_dt", sg.weather_dt)};
    const Function fr = make_bspline("route", sg.route);
    const Function fidle = make_bspline("idle", sg.idle);
    const Function fmax = make_bspline("max_climb", sg.max_climb);
    const Function fff = make_bspline("fuel_flow", sg.fuel_flow);
    const Function fbuf = make_bspline("buffet", sg.buffet);
    MxLookup L;
    L.w = &fw;
    for (int i = 0; i < 3; ++i) L.wd[i] = &fwd[i];
    L.r = &fr;
    L.fidle = &fidle;
    L.fmax = &fmax;
    L.fff = &fff;
    L.fbuf = &fbuf;
    L.time_invariant = sg.time_invariant;
    const MX x = MX::sym("x", cNx), u = MX::sym("u", cNu), t = MX::sym("t"), fr_ = MX::sym("frac"), cfg = MX::sym("cfg", cCfg);
    std::vector<MX> xs, us, cs;
    for (casadi_int i = 0; i < cNx; ++i) xs.push_back(x(i));
    for (casadi_int i = 0; i < cNu; ++i) us.push_back(u(i));
    for (casadi_int i = 0; i < cCfg; ++i) cs.push_back(cfg(i));
    const StageEval<MX> e = stage_eval<MxMath>(xs.data(), us.data(), t, fr_, cs.data(), K, L);
    const MX xdot = MX::vertcat({e.sdot, e.hdot, e.vdot, e.mdot});
    const MX aux = MX::vertcat({e.cas, e.mach, e.hp, e.eas, e.q, e.p, e.g, e.cl_buffet, e.cl_max, e.ratio, e.h_msl, e.n,
                                e.thrust, e.ff, e.temp});
    return Function("stage", {x, u, t, fr_, cfg}, {xdot, aux}, {"x", "u", "t", "frac", "cfg"}, {"xdot", "aux"},
                    options);
}

const std::vector<std::string>& ArrivalNlp::aux_names() {
    static const std::vector<std::string> n = {"cas", "mach", "hp", "eas", "q", "p", "g", "cl_buffet",
                                               "cl_max", "ratio", "h_msl", "n", "thrust", "ff", "temp"};
    return n;
}

struct ArrivalNlp::Impl {
    const Problem& P;
    const ProfileParams& prof;
    ArrivalSpec spec;
    NlpSettings S;
    Surrogates sg;
    ModelConstants K;
    Function stage;
    MX w, f, g;
    std::vector<double> lbx, ubx, lbg, ubg;
    Function solver_cold, solver_warm;
    double build = 0;

    struct PhaseIdx {
        casadi_int dur = 0, x = 0, u = 0, xm = -1;
        int n = 0;
        casadi_int g_def = -1, g_mid = -1, g_link = -1;
        std::map<std::string, std::pair<casadi_int, int>> g_path;  // name -> (start, first node)
        std::map<std::string, casadi_int> g_event;
    };
    std::vector<PhaseIdx> idx;
    casadi_int nw = 0;
    std::vector<MX> gparts;
    casadi_int ng = 0;

    Impl(const Problem& p, const ProfileParams& pr, ArrivalSpec sp, const NlpSettings& s)
        : P(p), prof(pr), spec(std::move(sp)), S(s) {}

    casadi_int add_g(const MX& expr, double lo, double hi) {
        const casadi_int n = expr.numel();
        gparts.push_back(reshape(expr, n, 1));
        for (casadi_int i = 0; i < n; ++i) {
            lbg.push_back(lo);
            ubg.push_back(hi);
        }
        const casadi_int start = ng;
        ng += n;
        return start;
    }

    void build_functions() {
        K = make_model_constants(P.aircraft);
        Dict opts;
        if (S.jit) {
            // gcc-style invocation (the shell importer defaults to cl.exe flags on Windows).
            const Dict jo = {{"compiler", S.jit_compiler},
                             {"linker", S.jit_compiler},
                             {"compiler_setup", "-c"},
                             {"compiler_output_flag", "-o "},
                             {"linker_setup", "-shared"},
                             {"linker_output_flag", "-o "},
                             {"flags", std::vector<std::string>{S.jit_flags}},
                             {"verbose", false}};
            opts = {{"jit", true}, {"compiler", "shell"}, {"jit_options", jo}, {"jit_cleanup", true}};
            opts["der_options"] = Dict(opts);
        }
        stage = make_stage_function(sg, K, opts);
    }

    Function interval_function() const {
        const MX x0 = MX::sym("x0", kNx), u = MX::sym("u", kNu), t0 = MX::sym("t0"), h = MX::sym("h"),
                 f0 = MX::sym("f0"), f1 = MX::sym("f1"), c = MX::sym("cfg", static_cast<casadi_int>(kCfgSize));
        auto F = [&](const MX& xx, const MX& tt, const MX& ff) {
            return stage(std::vector<MX>{xx, u, tt, ff, c}).at(0);
        };
        if (S.transcription == Transcription::MultipleShooting) {
            const int M = std::max(1, S.rk4_steps);
            MX x = x0;
            const MX dt = h / M;
            for (int j = 0; j < M; ++j) {
                const MX ta = t0 + j * dt;
                const MX fa = f0 + (f1 - f0) * (static_cast<double>(j) / M);
                const MX fm = f0 + (f1 - f0) * ((j + 0.5) / M);
                const MX fb = f0 + (f1 - f0) * (static_cast<double>(j + 1) / M);
                const MX k1 = F(x, ta, fa);
                const MX k2 = F(x + 0.5 * dt * k1, ta + 0.5 * dt, fm);
                const MX k3 = F(x + 0.5 * dt * k2, ta + 0.5 * dt, fm);
                const MX k4 = F(x + dt * k3, ta + dt, fb);
                x = x + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            }
            return Function("phi", {x0, u, t0, h, f0, f1, c}, {x});
        }
        const MX xm = MX::sym("xm", kNx), x1 = MX::sym("x1", kNx);
        const MX fa = F(x0, t0, f0), fm = F(xm, t0 + 0.5 * h, 0.5 * (f0 + f1)), fb = F(x1, t0 + h, f1);
        const MX rmid = xm - 0.5 * (x0 + x1) - h / 8.0 * (fa - fb);
        const MX rend = x1 - x0 - h / 6.0 * (fa + 4.0 * fm + fb);
        return Function("hs", {x0, xm, x1, u, t0, h, f0, f1, c}, {rmid, rend});
    }

    void build_nlp() {
        const bool hs = S.transcription == Transcription::HermiteSimpson;
        const std::size_t np = spec.phases.size();
        idx.assign(np, PhaseIdx{});
        // ---- variables ----
        for (std::size_t k = 0; k < np; ++k) {
            PhaseIdx& I = idx[k];
            I.n = spec.phases[k].intervals();
            I.dur = nw++;
            I.x = nw;
            nw += static_cast<casadi_int>(kNx) * (I.n + 1);
            I.u = nw;
            nw += static_cast<casadi_int>(kNu) * I.n;
            if (hs) {
                I.xm = nw;
                nw += static_cast<casadi_int>(kNx) * I.n;
            }
        }
        w = MX::sym("w", nw);
        lbx.assign(static_cast<std::size_t>(nw), -kInf);
        ubx.assign(static_cast<std::size_t>(nw), kInf);
        const DM xsc = column(kXs), usc = column(kUs);
        std::vector<MX> T(np), X(np), U(np), XM(np), tstart(np), tnode(np);
        MX tcur = MX(spec.t0);
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseIdx& I = idx[k];
            T[k] = w(I.dur) * kTs;
            X[k] = reshape(w(Slice(I.x, I.x + static_cast<casadi_int>(kNx) * (I.n + 1))), kNx, I.n + 1) *
                   repmat(xsc, 1, I.n + 1);
            U[k] = reshape(w(Slice(I.u, I.u + static_cast<casadi_int>(kNu) * I.n)), kNu, I.n) * repmat(usc, 1, I.n);
            if (hs) {
                XM[k] = reshape(w(Slice(I.xm, I.xm + static_cast<casadi_int>(kNx) * I.n)), kNx, I.n) *
                        repmat(xsc, 1, I.n);
            }
            tstart[k] = tcur;
            tnode[k] = tcur + T[k] * row(spec.phases[k].tau);
            tcur = tcur + T[k];
        }
        const MX t_end = tcur;

        // ---- bounds ----
        const double s_lo = spec.x0[kS] - 2000.0, s_hi = spec.gate_station + 3000.0;
        const double h_lo = std::max(sg.h_lo + 50.0, -400.0), h_hi = std::min(sg.h_hi - 50.0, 12800.0);
        const double m_lo = spec.zero_fuel_mass, m_hi = spec.x0[kM] + 1.0;
        auto set_x = [&](casadi_int start, const NlpX& lo, const NlpX& hi) {
            for (std::size_t j = 0; j < kNx; ++j) {
                lbx[static_cast<std::size_t>(start) + j] = lo[j] / kXs[j];
                ubx[static_cast<std::size_t>(start) + j] = hi[j] / kXs[j];
            }
        };
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseSpec& ph = spec.phases[k];
            const PhaseIdx& I = idx[k];
            lbx[static_cast<std::size_t>(I.dur)] = ph.duration_lb / kTs;
            ubx[static_cast<std::size_t>(I.dur)] = ph.duration_ub / kTs;
            for (int i = 0; i <= I.n; ++i) {
                NlpX lo = {s_lo, h_lo, 50.0, m_lo}, hi = {s_hi, h_hi, 330.0, m_hi};
                if (k + 1 == np && i == I.n) {
                    lo[kM] = std::max(lo[kM], spec.mass_min_end);
                    hi[kM] = std::min(hi[kM], spec.mass_max_end);
                }
                if (k == 0 && i == 0) lo = hi = spec.x0;
                set_x(I.x + static_cast<casadi_int>(kNx) * i, lo, hi);
            }
            if (hs) {
                for (int i = 0; i < I.n; ++i) {
                    set_x(I.xm + static_cast<casadi_int>(kNx) * i, {s_lo, h_lo, 50.0, m_lo}, {s_hi, h_hi, 330.0, m_hi});
                }
            }
            for (int i = 0; i < I.n; ++i) {
                const auto b = static_cast<std::size_t>(I.u + static_cast<casadi_int>(kNu) * i);
                lbx[b + kGammaU] = ph.gamma_min / kUs[kGammaU];
                ubx[b + kGammaU] = ph.gamma_max / kUs[kGammaU];
                lbx[b + kEta] = 0.0;
                ubx[b + kEta] = 1.0;
                lbx[b + kSb] = 0.0;
                ubx[b + kSb] = ph.speedbrake ? 1.0 : 0.0;
            }
        }

        // ---- dynamics ----
        std::vector<MX> xa, xb, xmid, ua, t0a, ha;
        std::vector<double> f0v, f1v;
        std::vector<std::vector<double>> cfgv;
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseSpec& ph = spec.phases[k];
            const int n = idx[k].n;
            xa.push_back(X[k](Slice(), Slice(0, n)));
            xb.push_back(X[k](Slice(), Slice(1, n + 1)));
            if (hs) xmid.push_back(XM[k]);
            ua.push_back(U[k]);
            t0a.push_back(tnode[k](Slice(), Slice(0, n)));
            std::vector<double> dtau(static_cast<std::size_t>(n));
            for (int i = 0; i < n; ++i) {
                const auto ii = static_cast<std::size_t>(i);
                dtau[ii] = ph.tau[ii + 1] - ph.tau[ii];
                f0v.push_back(ph.config.transit ? ph.tau[ii] : 0.0);
                f1v.push_back(ph.config.transit ? ph.tau[ii + 1] : 0.0);
                cfgv.emplace_back(ph.config.c.begin(), ph.config.c.end());
            }
            ha.push_back(T[k] * row(dtau));
        }
        const casadi_int ntot = static_cast<casadi_int>(f0v.size());
        DM CFG = DM::zeros(static_cast<casadi_int>(kCfgSize), ntot);
        for (casadi_int i = 0; i < ntot; ++i) {
            for (casadi_int j = 0; j < static_cast<casadi_int>(kCfgSize); ++j) {
                CFG(j, i) = cfgv[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
            }
        }
        const Function interval = interval_function();
        const Function imap = interval.map(ntot);
        const MX XA = MX::horzcat(xa), XB = MX::horzcat(xb), UA = MX::horzcat(ua), T0A = MX::horzcat(t0a),
                 HA = MX::horzcat(ha);
        const DM F0 = row(f0v), F1 = row(f1v);
        const DM xsc_rep = repmat(xsc, 1, ntot);
        MX DEF, MID;
        if (!hs) {
            const MX XP = imap(std::vector<MX>{XA, UA, T0A, HA, F0, F1, CFG}).at(0);
            DEF = (XB - XP) / xsc_rep;
        } else {
            const std::vector<MX> r = imap(std::vector<MX>{XA, MX::horzcat(xmid), XB, UA, T0A, HA, F0, F1, CFG});
            MID = r.at(0) / xsc_rep;
            DEF = r.at(1) / xsc_rep;
        }
        {
            casadi_int c = 0;
            for (std::size_t k = 0; k < np; ++k) {
                const int n = idx[k].n;
                if (hs) idx[k].g_mid = add_g(MID(Slice(), Slice(c, c + n)), 0.0, 0.0);
                idx[k].g_def = add_g(DEF(Slice(), Slice(c, c + n)), 0.0, 0.0);
                c += n;
            }
        }
        // ---- linkage ----
        for (std::size_t k = 1; k < np; ++k) {
            MX link = X[k](Slice(), 0) - X[k - 1](Slice(), idx[k - 1].n);
            if (spec.phases[k].station_jump != 0.0) {
                link = link - MX::vertcat({MX(spec.phases[k].station_jump), MX(0.0), MX(0.0), MX(0.0)});
            }
            idx[k].g_link = add_g(link / xsc, 0.0, 0.0);
        }

        // ---- node outputs ----
        std::vector<MX> xn, un, tn;
        std::vector<double> frn;
        std::vector<std::vector<double>> cfgn;
        std::vector<casadi_int> col0(np);
        casadi_int nn = 0;
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseSpec& ph = spec.phases[k];
            const int n = idx[k].n;
            col0[k] = nn;
            nn += n + 1;
            xn.push_back(X[k]);
            un.push_back(MX::horzcat({U[k], U[k](Slice(), n - 1)}));
            tn.push_back(tnode[k]);
            for (int i = 0; i <= n; ++i) {
                frn.push_back(ph.config.transit ? ph.tau[static_cast<std::size_t>(i)] : 0.0);
                cfgn.emplace_back(ph.config.c.begin(), ph.config.c.end());
            }
        }
        DM CFGN = DM::zeros(static_cast<casadi_int>(kCfgSize), nn);
        for (casadi_int i = 0; i < nn; ++i) {
            for (casadi_int j = 0; j < static_cast<casadi_int>(kCfgSize); ++j) {
                CFGN(j, i) = cfgn[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
            }
        }
        const MX XN = MX::horzcat(xn), UN = MX::horzcat(un), TN = MX::horzcat(tn);
        const MX AUX = stage.map(nn)(std::vector<MX>{XN, UN, TN, row(frn), CFGN}).at(1);

        // ---- path constraints ----
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseSpec& ph = spec.phases[k];
            PhaseIdx& I = idx[k];
            const int first = k == 0 ? 1 : 0;
            const casadi_int a = col0[k] + first, b = col0[k] + I.n + 1;
            if (b <= a) continue;
            auto A = [&](casadi_int r) { return AUX(r, Slice(a, b)); };
            auto Xr = [&](casadi_int r) { return XN(r, Slice(a, b)); };
            auto Ur = [&](casadi_int r) { return UN(r, Slice(a, b)); };
            auto path = [&](const std::string& name, const MX& e, double lo, double hi) {
                I.g_path[name] = {add_g(e, lo, hi), first};
            };
            for (const SpeedCapSpec& c : ph.caps) {
                const MX e = c.mach ? (A(A_MACH) - c.value) * 10.0 : (A(A_CAS) - c.value) / 10.0;
                if (c.lower) path(c.id, e, 0.0, kInf); else path(c.id, e, -kInf, 0.0);
            }
            {
                // EAS above the minimum operating speed (ratio x 1 g stall EAS) plus a back-off.
                const MX stall = sqrt(2.0 * Xr(cM) * phys::g0 / (phys::rho0 * K.wing_area * A(A_CLMAX)));
                path("min_speed", (A(A_EAS) - A(A_RATIO) * stall - ph.min_speed_backoff) / 10.0, 0.0, kInf);
            }
            if (ph.buffet) {
                const MX mg = Xr(cM) * A(A_G);
                const MX nb = A(A_Q) * K.wing_area * (A(A_CLB) + K.cl_speedbrake * Ur(cSb)) / mg;
                path("buffet", nb - A(A_N), 0.0, kInf);
                if (ph.buffet_reserve) {
                    path("buffet_reserve", A(A_Q) * K.wing_area * A(A_CLB) / mg - P.aircraft.maneuver_reserve_g, 0.0, kInf);
                }
            }
            if (ph.ceiling) path("ceiling", (P.aircraft.max_operating_pressure_altitude - A(A_HP)) / 100.0, 0.0, kInf);
            if (ph.level) {
                if (!std::isnan(ph.level_hp)) {
                    path("level", (A(A_HP) - ph.level_hp) / 100.0, 0.0, 0.0);
                } else if (I.n >= 1) {
                    const casadi_int c0 = col0[k];
                    const MX hp = AUX(A_HP, Slice(c0 + 1, c0 + I.n + 1)) - AUX(A_HP, c0);
                    I.g_path["level"] = {add_g(hp / 100.0, 0.0, 0.0), 1};
                }
            }
        }

        // ---- events ----
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseSpec& ph = spec.phases[k];
            PhaseIdx& I = idx[k];
            const casadi_int ce = col0[k] + I.n;
            const MX te = tstart[k] + T[k];
            if (ph.end == PhaseSpec::End::Station) {
                I.g_event["station"] = add_g((X[k](cS, I.n) - ph.end_station) / 100.0, 0.0, 0.0);
            } else if (ph.end == PhaseSpec::End::BaroAltitude) {
                const MX hq = baro_altitude_tropo<MxMath>(AUX(A_P, ce), ph.end_setting);
                I.g_event["capture"] = add_g((hq - ph.end_altitude) / 100.0, 0.0, 0.0);
            }
            for (std::size_t j = 0; j < ph.end_windows.size(); ++j) {
                const WindowSpec& ws = ph.end_windows[j];
                const std::string key = ws.id + "@" + std::to_string(j);
                MX e;
                double sc = 1.0;
                switch (ws.kind) {
                    case WindowSpec::Kind::Time:
                        e = te;
                        sc = 10.0;
                        break;
                    case WindowSpec::Kind::Altitude:
                        switch (ws.datum) {
                            case AltitudeDatum::PressureAltitude: e = AUX(A_HP, ce); break;
                            case AltitudeDatum::Qnh: e = baro_altitude_tropo<MxMath>(AUX(A_P, ce), ws.setting); break;
                            case AltitudeDatum::Msl: e = AUX(A_HMSL, ce); break;
                            case AltitudeDatum::Ellipsoidal: e = X[k](cH, I.n); break;
                        }
                        sc = 100.0;
                        break;
                    case WindowSpec::Kind::Speed:
                        e = ws.mach ? AUX(A_MACH, ce) : AUX(A_CAS, ce);
                        sc = ws.mach ? 0.1 : 10.0;
                        break;
                }
                const double lo = ws.lower > -1e100 ? ws.lower / sc : -kInf;
                const double hi = ws.upper < 1e100 ? ws.upper / sc : kInf;
                I.g_event[key] = add_g(e / sc, lo, hi);
            }
        }

        // ---- objective ----
        const std::size_t last = np - 1;
        MX J = (spec.x0[kM] - X[last](cM, idx[last].n)) + spec.time_cost * (t_end - spec.t0);
        for (std::size_t k = 0; k < np; ++k) {
            const int n = idx[k].n;
            const PhaseSpec& ph = spec.phases[k];
            if (n >= 2) {
                const MX dg = (U[k](cGam, Slice(1, n)) - U[k](cGam, Slice(0, n - 1))) / units::deg;
                const MX de = U[k](cEta, Slice(1, n)) - U[k](cEta, Slice(0, n - 1));
                J = J + S.reg_gamma * sumsqr(dg) + S.reg_eta * sumsqr(de);
                if (ph.speedbrake) {
                    const MX ds = U[k](cSb, Slice(1, n)) - U[k](cSb, Slice(0, n - 1));
                    J = J + S.reg_sb * sumsqr(ds);
                }
            }
            if (ph.speedbrake) {
                std::vector<double> dtau(static_cast<std::size_t>(n));
                for (int i = 0; i < n; ++i) {
                    dtau[static_cast<std::size_t>(i)] =
                        ph.tau[static_cast<std::size_t>(i) + 1] - ph.tau[static_cast<std::size_t>(i)];
                }
                J = J + S.speedbrake_cost / 100.0 * T[k] * mtimes(U[k](cSb, Slice()), MX(DM(dtau)));
            }
        }
        f = J / kJs;
        g = MX::vertcat(gparts);
    }

    Function make_solver(bool warm) const {
        Dict ip;
        ip["max_iter"] = S.max_iter;
        ip["tol"] = S.tol;
        ip["acceptable_tol"] = S.acceptable_tol;
        ip["acceptable_iter"] = S.acceptable_iter;
        ip["acceptable_dual_inf_tol"] = S.acceptable_dual_inf_tol;
        ip["acceptable_constr_viol_tol"] = S.acceptable_constr_viol_tol;
        ip["acceptable_compl_inf_tol"] = S.acceptable_compl_inf_tol;
        ip["print_level"] = S.print_level;
        ip["sb"] = "yes";
        ip["linear_solver"] = S.linear_solver;
        ip["max_wall_time"] = S.max_wall_time;
        ip["mu_strategy"] = warm ? S.warm_mu_strategy : S.mu_strategy;
        if (!S.exact_hessian) ip["hessian_approximation"] = "limited-memory";
        if (warm) {
            ip["warm_start_init_point"] = "yes";
            ip["warm_start_bound_push"] = S.warm_bound_push;
            ip["warm_start_bound_frac"] = S.warm_bound_frac;
            ip["warm_start_slack_bound_push"] = S.warm_slack_bound_push;
            ip["warm_start_slack_bound_frac"] = S.warm_slack_bound_frac;
            ip["warm_start_mult_bound_push"] = S.warm_mult_bound_push;
            ip["mu_init"] = S.warm_mu_init;
        }
        Dict opts;
        opts["ipopt"] = ip;
        opts["print_time"] = false;
        opts["error_on_fail"] = false;
        return casadi::nlpsol(warm ? "arrival_warm" : "arrival_cold", "ipopt", casadi::MXDict{{"x", w}, {"f", f}, {"g", g}},
                              opts);
    }

    // ---- packing ----
    void pack(const WarmStart& ws, std::vector<double>& x0, std::vector<double>& lx, std::vector<double>& lg) const {
        x0.assign(static_cast<std::size_t>(nw), 0.0);
        lx.assign(static_cast<std::size_t>(nw), 0.0);
        lg.assign(static_cast<std::size_t>(ng), 0.0);
        const bool hs = S.transcription == Transcription::HermiteSimpson;
        for (std::size_t k = 0; k < spec.phases.size(); ++k) {
            const PhaseRecord& r = ws.phases[k];
            const PhaseIdx& I = idx[k];
            const auto D = static_cast<std::size_t>(I.dur);
            x0[D] = r.duration / kTs;
            for (int i = 0; i <= I.n; ++i) {
                const auto ii = static_cast<std::size_t>(i);
                for (std::size_t j = 0; j < kNx; ++j) {
                    const auto p = static_cast<std::size_t>(I.x) + kNx * ii + j;
                    x0[p] = r.x[ii][j] / kXs[j];
                    if (r.has_duals && ii < r.lam_x.size()) lx[p] = r.lam_x[ii][j];
                }
            }
            for (int i = 0; i < I.n; ++i) {
                const auto ii = static_cast<std::size_t>(i);
                for (std::size_t j = 0; j < kNu; ++j) {
                    const auto p = static_cast<std::size_t>(I.u) + kNu * ii + j;
                    x0[p] = r.u[ii][j] / kUs[j];
                    if (r.has_duals && ii < r.lam_u.size()) lx[p] = r.lam_u[ii][j];
                }
                if (hs) {
                    for (std::size_t j = 0; j < kNx; ++j) {
                        const auto p = static_cast<std::size_t>(I.xm) + kNx * ii + j;
                        const NlpX xm = ii < r.xm.size() ? r.xm[ii] : lerp_state(r.x[ii], r.x[ii + 1]);
                        x0[p] = xm[j] / kXs[j];
                        if (r.has_duals && ii < r.lam_xm.size()) lx[p] = r.lam_xm[ii][j];
                    }
                }
            }
            if (!r.has_duals) continue;
            lx[D] = r.lam_duration;
            for (int i = 0; i < I.n; ++i) {
                const auto ii = static_cast<std::size_t>(i);
                for (std::size_t j = 0; j < kNx; ++j) {
                    if (ii < r.lam_defect.size()) lg[static_cast<std::size_t>(I.g_def) + kNx * ii + j] = r.lam_defect[ii][j];
                    if (hs && ii < r.lam_defect_mid.size()) {
                        lg[static_cast<std::size_t>(I.g_mid) + kNx * ii + j] = r.lam_defect_mid[ii][j];
                    }
                }
            }
            if (I.g_link >= 0) {
                for (std::size_t j = 0; j < kNx; ++j) lg[static_cast<std::size_t>(I.g_link) + j] = r.lam_link[j];
            }
            for (const auto& [name, pos] : I.g_path) {
                const auto it = r.lam_path.find(name);
                if (it == r.lam_path.end()) continue;
                for (int i = pos.second; i <= I.n; ++i) {
                    const auto ii = static_cast<std::size_t>(i);
                    if (ii < it->second.size()) {
                        lg[static_cast<std::size_t>(pos.first) + ii - static_cast<std::size_t>(pos.second)] = it->second[ii];
                    }
                }
            }
            for (const auto& [name, at] : I.g_event) {
                const auto it = r.lam_event.find(name);
                if (it != r.lam_event.end()) lg[static_cast<std::size_t>(at)] = it->second;
            }
        }
    }

    static NlpX lerp_state(const NlpX& a, const NlpX& b) {
        NlpX r{};
        for (std::size_t j = 0; j < kNx; ++j) r[j] = 0.5 * (a[j] + b[j]);
        return r;
    }

    WarmStart unpack(const std::vector<double>& x, const std::vector<double>& lx, const std::vector<double>& lg) const {
        WarmStart ws;
        ws.transcription = std::string(to_string(S.transcription)) +
                           (S.transcription == Transcription::MultipleShooting ? "-rk4x" + std::to_string(S.rk4_steps) : "");
        ws.source = "nlp";
        ws.has_duals = true;
        ws.gate_station = spec.gate_station;
        ws.t0 = spec.t0;
        const bool hs = S.transcription == Transcription::HermiteSimpson;
        double t = spec.t0;
        for (std::size_t k = 0; k < spec.phases.size(); ++k) {
            const PhaseSpec& ph = spec.phases[k];
            const PhaseIdx& I = idx[k];
            PhaseRecord r;
            r.id = ph.id;
            r.kind = ph.kind;
            r.tau = ph.tau;
            r.anchor_label = ph.anchor_label;
            r.anchor_station = ph.anchor_station;
            r.has_duals = true;
            const auto D = static_cast<std::size_t>(I.dur);
            r.duration = x[D] * kTs;
            r.lam_duration = lx[D];
            r.t0 = t;
            t += r.duration;
            for (int i = 0; i <= I.n; ++i) {
                NlpX v{}, l{};
                for (std::size_t j = 0; j < kNx; ++j) {
                    const auto p = static_cast<std::size_t>(I.x) + kNx * static_cast<std::size_t>(i) + j;
                    v[j] = x[p] * kXs[j];
                    l[j] = lx[p];
                }
                r.x.push_back(v);
                r.lam_x.push_back(l);
            }
            for (int i = 0; i < I.n; ++i) {
                const auto ii = static_cast<std::size_t>(i);
                NlpU v{}, l{};
                for (std::size_t j = 0; j < kNu; ++j) {
                    const auto p = static_cast<std::size_t>(I.u) + kNu * ii + j;
                    v[j] = x[p] * kUs[j];
                    l[j] = lx[p];
                }
                r.u.push_back(v);
                r.lam_u.push_back(l);
                NlpX d{};
                for (std::size_t j = 0; j < kNx; ++j) d[j] = lg[static_cast<std::size_t>(I.g_def) + kNx * ii + j];
                r.lam_defect.push_back(d);
                if (hs) {
                    NlpX xm{}, lxm{}, dm{};
                    for (std::size_t j = 0; j < kNx; ++j) {
                        const auto p = static_cast<std::size_t>(I.xm) + kNx * ii + j;
                        xm[j] = x[p] * kXs[j];
                        lxm[j] = lx[p];
                        dm[j] = lg[static_cast<std::size_t>(I.g_mid) + kNx * ii + j];
                    }
                    r.xm.push_back(xm);
                    r.lam_xm.push_back(lxm);
                    r.lam_defect_mid.push_back(dm);
                }
            }
            if (I.g_link >= 0) {
                for (std::size_t j = 0; j < kNx; ++j) r.lam_link[j] = lg[static_cast<std::size_t>(I.g_link) + j];
            }
            for (const auto& [name, pos] : I.g_path) {
                std::vector<double> v(static_cast<std::size_t>(I.n) + 1, 0.0);
                for (int i = pos.second; i <= I.n; ++i) {
                    v[static_cast<std::size_t>(i)] = lg[static_cast<std::size_t>(pos.first) + static_cast<std::size_t>(i - pos.second)];
                }
                r.lam_path[name] = std::move(v);
            }
            for (const auto& [name, at] : I.g_event) r.lam_event[name] = lg[static_cast<std::size_t>(at)];
            r.s_begin = r.x.front()[kS];
            r.s_end = r.x.back()[kS];
            ws.phases.push_back(std::move(r));
        }
        ws.t_end = t;
        return ws;
    }
};

ArrivalNlp::ArrivalNlp(const Problem& problem, const ProfileParams& profile, ArrivalSpec spec, const NlpSettings& settings)
    : impl_(std::make_unique<Impl>(problem, profile, std::move(spec), settings)) {
    const double t0 = now();
    Impl& I = *impl_;
    Diagnostics d;
    I.sg = surrogates_for(problem, I.spec, settings.surrogate, d);
    I.build_functions();
    I.build_nlp();
    I.build = now() - t0;
}

ArrivalNlp::~ArrivalNlp() = default;

const ArrivalSpec& ArrivalNlp::spec() const { return impl_->spec; }
const Surrogates& ArrivalNlp::surrogates() const { return impl_->sg; }
double ArrivalNlp::build_wall() const { return impl_->build; }
const casadi::Function& ArrivalNlp::stage_function() const { return impl_->stage; }

bool ArrivalNlp::set_window(const std::string& id, double lower, double upper) {
    Impl& I = *impl_;
    bool found = false;
    for (std::size_t k = 0; k < I.spec.phases.size(); ++k) {
        PhaseSpec& ph = I.spec.phases[k];
        for (std::size_t j = 0; j < ph.end_windows.size(); ++j) {
            WindowSpec& ws = ph.end_windows[j];
            if (ws.id != id) continue;
            ws.lower = lower;
            ws.upper = upper;
            const double sc = ws.kind == WindowSpec::Kind::Time ? 10.0
                              : ws.kind == WindowSpec::Kind::Altitude ? 100.0
                              : ws.mach ? 0.1 : 10.0;
            const auto at = static_cast<std::size_t>(I.idx[k].g_event.at(ws.id + "@" + std::to_string(j)));
            I.lbg[at] = lower > -1e100 ? lower / sc : -kInf;
            I.ubg[at] = upper < 1e100 ? upper / sc : kInf;
            found = true;
        }
    }
    return found;
}

NlpSolveStats ArrivalNlp::solve(const WarmStart& init, bool warm, WarmStart& solution) {
    Impl& I = *impl_;
    NlpSolveStats st;
    // A dual warm start needs multipliers from an optimal solve; otherwise only
    // the primal point is reused, with the cold options.
    if (warm && !(init.has_duals && init.duals_optimal)) warm = false;
    st.warm = warm;
    st.variables = static_cast<int>(I.nw);
    st.constraints = static_cast<int>(I.ng);
    st.intervals = I.spec.total_intervals();
    std::string why;
    if (!compatible(init, I.spec, &why)) {
        st.status = "incompatible initial point: " + why;
        return st;
    }
    const double tb = now();
    Function& solver = warm ? I.solver_warm : I.solver_cold;
    if (solver.is_null()) solver = I.make_solver(warm);
    st.build_wall = I.build + (now() - tb);
    std::vector<double> x0, lx, lg;
    I.pack(init, x0, lx, lg);
    casadi::DMDict arg = {{"x0", DM(x0)}, {"lbx", DM(I.lbx)}, {"ubx", DM(I.ubx)}, {"lbg", DM(I.lbg)}, {"ubg", DM(I.ubg)}};
    if (warm) {
        arg["lam_x0"] = DM(lx);
        arg["lam_g0"] = DM(lg);
    }
    const double ts = now();
    casadi::DMDict res;
    try {
        res = solver(arg);
    } catch (const std::exception& e) {
        st.status = std::string("exception: ") + e.what();
        st.solve_wall = now() - ts;
        return st;
    }
    st.solve_wall = now() - ts;
    const Dict stats = solver.stats();
    if (stats.count("return_status")) st.status = stats.at("return_status").as_string();
    if (stats.count("success")) st.success = stats.at("success").as_bool();
    if (stats.count("iter_count")) st.iterations = static_cast<int>(stats.at("iter_count").as_int());
    auto wall = [&](const char* key) {
        const auto it = stats.find(key);
        return it != stats.end() && it->second.is_double() ? it->second.as_double() : 0.0;
    };
    st.t_f = wall("t_wall_nlp_f");
    st.t_g = wall("t_wall_nlp_g");
    st.t_grad_f = wall("t_wall_nlp_grad_f");
    st.t_jac_g = wall("t_wall_nlp_jac_g");
    st.t_hess_l = wall("t_wall_nlp_hess_l");
    st.objective = static_cast<double>(res.at("f")) * kJs;
    solution = I.unpack(std::vector<double>(res.at("x")), std::vector<double>(res.at("lam_x")),
                        std::vector<double>(res.at("lam_g")));
    solution.objective = st.objective;
    solution.duals_optimal = st.status == "Solve_Succeeded";
    return st;
}

// ---------------------------------------------------------------------------

NlpResult solve_arrival(const Problem& problem, const ProfileParams& profile, ArrivalSpec spec, const WarmStart& init,
                        bool warm, const NlpSettings& settings, const ArrivalOptions& options,
                        const Trajectory* fallback) {
    const double t0 = now();
    NlpResult res;
    WarmStart start = init;
    bool use_warm = warm;
    std::optional<std::pair<ArrivalSpec, WarmStart>> last_ok;  // the last converged round
    for (int round = 0;; ++round) {
        std::unique_ptr<ArrivalNlp> nlp;
        try {
            nlp = std::make_unique<ArrivalNlp>(problem, profile, spec, settings);
        } catch (const std::exception& e) {
            res.outcome = NlpOutcome::Failed;
            res.reason = std::string("NLP construction failed: ") + e.what();
            break;
        }
        WarmStart sol;
        const NlpSolveStats st = nlp->solve(start, use_warm, sol);
        res.rounds.push_back(st);
        res.stats = st;
        res.spec = nlp->spec();
        if ((sol.phases.empty() || !st.success) && last_ok) {
            // A refinement round failed: keep the previous converged round.
            res.spec = last_ok->first;
            res.solution = last_ok->second;
            res.outcome = NlpOutcome::Unverified;
            res.reason = "refinement round failed (" + st.status + "); kept the previous round";
            break;
        }
        if (sol.phases.empty()) {
            res.outcome = NlpOutcome::Failed;
            res.reason = "solver produced no iterate: " + st.status;
            break;
        }
        if (st.success) last_ok = std::make_pair(spec, sol);
        res.solution = sol;
        res.nlp_fuel = spec.x0[kM] - sol.phases.back().x.back()[kM];
        res.nlp_time = sol.t_end;
        if (st.success) {
            res.outcome = NlpOutcome::Unverified;  // until replay decides
            res.reason = "Ipopt: " + st.status;
        } else {
            res.outcome = NlpOutcome::Failed;
            res.reason = "Ipopt: " + st.status;
        }
        // Mesh refinement on the smooth model (only for a converged iterate).
        if (st.success && round < options.refine_rounds) {
            const auto err = interval_errors(problem, nlp->surrogates(), spec, sol, options.refine_tolerance);
            ArrivalSpec refined = spec;
            if (refine_mesh(refined, err, options.max_intervals_per_phase) > 0) {
                SpliceReport rep;
                start = splice_warm_start(sol, refined, sol, {}, &rep);
                spec = std::move(refined);
                use_warm = true;
                continue;
            }
        }
        break;
    }
    if (!res.solution.phases.empty() && res.outcome != NlpOutcome::Failed) {
        res.replay = replay_nlp(problem, profile, res.spec, res.solution, settings.replay);
        if (res.replay->accepted) {
            res.outcome = NlpOutcome::Verified;
            res.reason = "replay accepted";
            res.trajectory = res.replay->trajectory;
            // Selection by replayed objective, as the native optimizer: a verified
            // iterate that does not beat the verified fallback does not replace it.
            res.improved = true;
            if (fallback && fallback->feasible()) {
                res.tie_tolerance = std::max(settings.replay.fuel_absolute,
                                             settings.replay.fuel_fraction * res.replay->trajectory.fuel_used);
                if (res.replay->trajectory.objective > fallback->objective - res.tie_tolerance) {
                    res.improved = false;
                    res.fallback = true;
                    res.trajectory = *fallback;
                    std::ostringstream os;
                    os << "replay accepted, but the replayed objective " << res.replay->trajectory.objective
                       << " kg does not beat the verified fallback's " << fallback->objective << " kg";
                    res.reason = os.str();
                }
            }
        } else {
            res.outcome = NlpOutcome::Unverified;
            res.reason = "replay rejected the iterate: " + res.replay->reason;
        }
    } else if (!res.solution.phases.empty()) {
        res.replay = replay_nlp(problem, profile, res.spec, res.solution, settings.replay);
    }
    if (res.outcome != NlpOutcome::Verified) {
        // Never report an unverified iterate: the verified fallback stays the answer.
        res.fallback = fallback != nullptr;
        if (fallback) res.trajectory = *fallback;
    }
    res.wall_time = now() - t0;
    return res;
}

}  // namespace strangetide::nlp
