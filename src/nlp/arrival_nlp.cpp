#include "strangetide/nlp/arrival_nlp.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <sstream>
#include <stdexcept>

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
        case NlpOutcome::Unsupported: return "unsupported";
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
inline MX m_log(const MX& v) { return log(v); }
inline MX m_fmin(const MX& a, const MX& b) { return fmin(a, b); }
inline MX m_fmax(const MX& a, const MX& b) { return fmax(a, b); }
inline MX m_sin(const MX& v) { return sin(v); }
inline MX m_cos(const MX& v) { return cos(v); }
inline MX m_pow(const MX& a, const MX& b) { return pow(a, b); }
inline MX m_ifpos(const MX& c, const MX& a, const MX& b) { return if_else(c > MX(0.0), a, b); }
}  // namespace mxm

struct MxMath {
    using S = MX;
    static MX sqrt(const MX& v) { return mxm::m_sqrt(v); }
    static MX exp(const MX& v) { return mxm::m_exp(v); }
    static MX log(const MX& v) { return mxm::m_log(v); }
    static MX sin(const MX& v) { return mxm::m_sin(v); }
    static MX cos(const MX& v) { return mxm::m_cos(v); }
    static MX pow(const MX& a, const MX& b) { return mxm::m_pow(a, b); }
    static MX if_positive(const MX& c, const MX& a, const MX& b) { return mxm::m_ifpos(c, a, b); }
};

namespace {

MX call1(const Function& f, const MX& x) { return f(std::vector<MX>{x}).at(0); }

// Table lookups for the MX stage. Every coordinate is clamped to the table's
// evaluable (padded knot) range first, exactly as SmoothTable::eval does for the
// native twin: casadi::Function::bspline returns 0 (with a zero gradient)
// outside its knots, which a trial iterate beyond the padding would otherwise
// see as zero thrust, zero temperature or zero radius.
struct MxLookup {
    struct Table {
        const Function* f = nullptr;
        const SmoothTable* t = nullptr;
        // The input, each coordinate clamped to [eval_lo, eval_hi] of its axis.
        MX in(const std::vector<MX>& x) const {
            std::vector<MX> c;
            for (std::size_t k = 0; k < x.size(); ++k) {
                const SmoothTable::Axis& ax = t->axes()[k];
                c.push_back(mxm::m_fmin(mxm::m_fmax(x[k], MX(ax.eval_lo)), MX(ax.eval_hi)));
            }
            return MX::vertcat(c);
        }
        MX operator()(const std::vector<MX>& x) const { return call1(*f, in(x)); }
    };
    Table w, wd[3], r, rcurv, fidle, fmax, fff, fbuf;
    bool time_invariant = false;
    bool time_affine = false;
    double t_ref = 0.0;

    std::vector<MX> at(const MX& s, const MX& h, const MX& t) const {
        return (time_invariant || time_affine) ? std::vector<MX>{s, h} : std::vector<MX>{s, h, t};
    }
    void weather(const MX& s, const MX& h, const MX& t, MX* out) const {
        const MX v = w(at(s, h, t));
        if (time_affine) {
            const MX dt = t - t_ref;
            for (casadi_int i = 0; i < static_cast<casadi_int>(kWeatherFields); ++i) {
                out[i] = v(i) + dt * v(static_cast<casadi_int>(kWeatherFields) + i);
            }
            return;
        }
        for (casadi_int i = 0; i < static_cast<casadi_int>(kWeatherFields); ++i) out[i] = v(i);
    }
    void weather_and_dt(const MX& s, const MX& h, const MX& t, MX* out, MX* dt_out) const {
        const MX v = w(at(s, h, t));
        if (time_affine) {
            const MX dt = t - t_ref;
            for (casadi_int i = 0; i < static_cast<casadi_int>(kWeatherFields); ++i) {
                out[i] = v(i) + dt * v(static_cast<casadi_int>(kWeatherFields) + i);
            }
            dt_out[0] = v(static_cast<casadi_int>(kWeatherFields + kWEast));
            dt_out[1] = v(static_cast<casadi_int>(kWeatherFields + kWNorth));
            dt_out[2] = v(static_cast<casadi_int>(kWeatherFields + kWUp));
            return;
        }
        for (casadi_int i = 0; i < static_cast<casadi_int>(kWeatherFields); ++i) out[i] = v(i);
        wind_d(2, s, h, t, dt_out);
    }
    void wind_d(int dim, const MX& s, const MX& h, const MX& t, MX* out) const {
        if (dim == 2 && time_invariant) {
            for (std::size_t i = 0; i < kWindDerivFields; ++i) out[i] = MX(0.0);
            return;
        }
        const MX v = wd[dim](at(s, h, t));
        if (time_affine) {
            const MX dt = t - t_ref;
            for (casadi_int i = 0; i < static_cast<casadi_int>(kWindDerivFields); ++i) {
                out[i] = v(i) + dt * v(static_cast<casadi_int>(kWindDerivFields) + i);
            }
            return;
        }
        for (casadi_int i = 0; i < static_cast<casadi_int>(kWindDerivFields); ++i) out[i] = v(i);
    }
    void route(const MX& s, MX* out) const {
        const MX v = r({s});
        for (casadi_int i = 0; i < static_cast<casadi_int>(kRouteFields); ++i) out[i] = v(i);
    }
    MX curvature(const MX& s) const { return rcurv({s}); }
    MX idle(const MX& hp, const MX& mach) const { return fidle({hp, mach}); }
    MX max_climb(const MX& hp, const MX& mach) const { return fmax({hp, mach}); }
    MX fuel_flow(const MX& hp, const MX& mach, const MX& tpe) const { return fff({hp, mach, tpe}); }
    MX buffet(const MX& mach) const { return fbuf({mach}); }
};

Function make_bspline(const std::string& name, const SmoothTable& t) {
    std::vector<casadi_int> deg;
    for (long long d : t.degrees()) deg.push_back(static_cast<casadi_int>(d));
    return Function::bspline(name, t.knot_vectors(), t.coefficients(), deg, t.outputs());
}

// Aux output rows of the stage function (see ArrivalNlp::aux_names).
constexpr casadi_int A_CAS = 0, A_MACH = 1, A_HP = 2, A_EAS = 3, A_Q = 4, A_P = 5, A_G = 6, A_CLB = 7, A_CLMAX = 8,
                     A_RATIO = 9, A_HMSL = 10, A_N = 11, A_TBANK = 15;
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

// Residual scale of an event window (s, m, m/s CAS or Mach).
double window_scale(const WindowSpec& ws) {
    switch (ws.kind) {
        case WindowSpec::Kind::Time: return 10.0;
        case WindowSpec::Kind::Altitude: return 100.0;
        case WindowSpec::Kind::Speed: return ws.mach ? 0.1 : 10.0;
    }
    return 1.0;
}

}  // namespace

casadi::Function make_stage_function(const Surrogates& sg, const ModelConstants& K, const Dict& options) {
    // The B-spline functions are held by the call nodes of the stage graph.
    const Function fw = make_bspline("wx", sg.weather);
    const Function fwd[3] = {make_bspline("wx_ds", sg.weather_ds), make_bspline("wx_dh", sg.weather_dh),
                             (sg.time_invariant || sg.time_affine) ? Function() : make_bspline("wx_dt", sg.weather_dt)};
    const Function fr = make_bspline("route", sg.route);
    const Function frc = make_bspline("route_curvature", sg.route_curvature);
    const Function fidle = make_bspline("idle", sg.idle);
    const Function fmax = make_bspline("max_climb", sg.max_climb);
    const Function fff = make_bspline("fuel_flow", sg.fuel_flow);
    const Function fbuf = make_bspline("buffet", sg.buffet);
    MxLookup L;
    L.w = {&fw, &sg.weather};
    L.wd[0] = {&fwd[0], &sg.weather_ds};
    L.wd[1] = {&fwd[1], &sg.weather_dh};
    L.wd[2] = {&fwd[2], &sg.weather_dt};
    L.r = {&fr, &sg.route};
    L.rcurv = {&frc, &sg.route_curvature};
    L.fidle = {&fidle, &sg.idle};
    L.fmax = {&fmax, &sg.max_climb};
    L.fff = {&fff, &sg.fuel_flow};
    L.fbuf = {&fbuf, &sg.buffet};
    L.time_invariant = sg.time_invariant;
    L.time_affine = sg.time_affine;
    L.t_ref = sg.t_ref;
    const MX x = MX::sym("x", cNx), u = MX::sym("u", cNu), t = MX::sym("t"), fr_ = MX::sym("frac"), cfg = MX::sym("cfg", cCfg);
    std::vector<MX> xs, us, cs;
    for (casadi_int i = 0; i < cNx; ++i) xs.push_back(x(i));
    for (casadi_int i = 0; i < cNu; ++i) us.push_back(u(i));
    for (casadi_int i = 0; i < cCfg; ++i) cs.push_back(cfg(i));
    const StageEval<MX> e = stage_eval<MxMath>(xs.data(), us.data(), t, fr_, cs.data(), K, L);
    const MX xdot = MX::vertcat({e.sdot, e.hdot, e.vdot, e.mdot});
    const MX aux = MX::vertcat({e.cas, e.mach, e.hp, e.eas, e.q, e.p, e.g, e.cl_buffet, e.cl_max, e.ratio, e.h_msl, e.n,
                                e.thrust, e.ff, e.temp, e.tan_bank});
    return Function("stage", {x, u, t, fr_, cfg}, {xdot, aux}, {"x", "u", "t", "frac", "cfg"}, {"xdot", "aux"},
                    options);
}

const std::vector<std::string>& ArrivalNlp::aux_names() {
    static const std::vector<std::string> n = {"cas", "mach", "hp", "eas", "q", "p", "g", "cl_buffet",
                                               "cl_max", "ratio", "h_msl", "n", "thrust", "ff", "temp", "tan_bank"};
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

    // Rows of one path constraint: nodes (or intervals) first..last.
    struct PathIdx {
        casadi_int start = 0;
        int first = 0, last = 0;
    };
    struct PhaseIdx {
        casadi_int dur = 0, t0 = -1, x = 0, u = 0, xm = -1;
        int n = 0;
        casadi_int g_def = -1, g_mid = -1, g_link = -1, g_tlink = -1;
        std::map<std::string, PathIdx> g_path;      // at the nodes
        std::map<std::string, PathIdx> g_path_mid;  // at the interval midpoints (Hermite-Simpson)
        std::map<std::string, casadi_int> g_event;
    };
    bool sparse_time = false;
    struct SoftVar {
        std::string id;  // native margin id
        WindowSpec::Kind kind = WindowSpec::Kind::Time;
        casadi_int var = -1;
        double var_scale = 10.0;  // native penalty units per scaled var (10 s, 100 ft, 10 kt-eq)
        double penalty_w = 0.0, penalty_a = 0.0;
    };
    struct SoftEvalItem {
        std::string id;
        WindowSpec::Kind kind = WindowSpec::Kind::Time;
        bool mach = false;
        double met_lower = -kInf, met_upper = kInf;
        std::size_t row_begin = 0, row_end = 0;
    };
    std::vector<PhaseIdx> idx;
    std::vector<SoftVar> soft_vars;
    std::map<std::string, std::size_t> soft_index;
    std::vector<SoftEvalItem> soft_eval_items;
    Function soft_eval_fn;
    casadi_int nw = 0;
    std::vector<MX> gparts;
    casadi_int ng = 0;
    Diagnostics diags;
    Function solver_partial;

    Impl(const Problem& p, const ProfileParams& pr, ArrivalSpec sp, const NlpSettings& s)
        : P(p), prof(pr), spec(std::move(sp)), S(s) {}

    [[nodiscard]] std::string transcription_name() const {
        return std::string(to_string(S.transcription)) +
               (S.transcription == Transcription::MultipleShooting ? "-rk4x" + std::to_string(S.rk4_steps) : "");
    }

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
        K = make_model_constants(P.aircraft, P.model);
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
        // For time-varying weather, represent each phase's start time as an
        // explicit variable linked by t_k - t_{k-1} - T_{k-1} = 0 so stage
        // evaluations stay block-local instead of coupling every interval to
        // all earlier durations in jac_g and hess_l.
        sparse_time = !sg.time_invariant;
        const std::size_t np = spec.phases.size();
        idx.assign(np, PhaseIdx{});
        // ---- variables ----
        for (std::size_t k = 0; k < np; ++k) {
            PhaseIdx& I = idx[k];
            I.n = spec.phases[k].intervals();
            I.dur = nw++;
            if (sparse_time) I.t0 = nw++;
            I.x = nw;
            nw += static_cast<casadi_int>(kNx) * (I.n + 1);
            I.u = nw;
            nw += static_cast<casadi_int>(kNu) * I.n;
            if (hs) {
                I.xm = nw;
                nw += static_cast<casadi_int>(kNx) * I.n;
            }
        }
        auto ensure_soft = [&](const std::string& id, WindowSpec::Kind kind) -> std::size_t {
            if (const auto it = soft_index.find(id); it != soft_index.end()) return it->second;
            SoftVar sv;
            sv.id = id;
            sv.kind = kind;
            sv.var = nw++;
            switch (kind) {
                case WindowSpec::Kind::Time:
                    sv.var_scale = 10.0;
                    sv.penalty_w = P.soft.w_time;
                    sv.penalty_a = P.soft.a_time;
                    break;
                case WindowSpec::Kind::Altitude:
                    sv.var_scale = 100.0;
                    sv.penalty_w = P.soft.w_altitude;
                    sv.penalty_a = P.soft.a_altitude;
                    break;
                case WindowSpec::Kind::Speed:
                    sv.var_scale = 10.0;
                    sv.penalty_w = P.soft.w_speed;
                    sv.penalty_a = P.soft.a_speed;
                    break;
            }
            const std::size_t qi = soft_vars.size();
            soft_index[id] = qi;
            soft_vars.push_back(std::move(sv));
            return qi;
        };
        for (const PhaseSpec& ph : spec.phases) {
            for (const SpeedCapSpec& c : ph.caps) {
                if (c.soft) ensure_soft(c.soft_id.empty() ? c.id : c.soft_id, WindowSpec::Kind::Speed);
            }
            for (const WindowSpec& ws : ph.end_windows) {
                if (ws.soft) ensure_soft(ws.id, ws.kind);
            }
        }
        w = MX::sym("w", nw);
        lbx.assign(static_cast<std::size_t>(nw), -kInf);
        ubx.assign(static_cast<std::size_t>(nw), kInf);
        std::vector<MX> S_var(soft_vars.size());
        for (std::size_t q = 0; q < soft_vars.size(); ++q) {
            S_var[q] = w(soft_vars[q].var) * soft_vars[q].var_scale;
            lbx[static_cast<std::size_t>(soft_vars[q].var)] = 0.0;
            ubx[static_cast<std::size_t>(soft_vars[q].var)] = kInf;
        }
        std::vector<MX> soft_eval_parts;
        std::size_t soft_eval_rows = 0;
        auto add_soft_eval = [&](const std::string& id, WindowSpec::Kind kind, bool mach, double met_lo, double met_hi,
                                 const MX& expr) {
            const casadi_int n = expr.numel();
            soft_eval_parts.push_back(reshape(expr, n, 1));
            const std::size_t r0 = soft_eval_rows;
            soft_eval_rows += static_cast<std::size_t>(n);
            soft_eval_items.push_back({id, kind, mach, met_lo, met_hi, r0, soft_eval_rows});
        };
        const DM xsc = column(kXs), usc = column(kUs);
        std::vector<MX> T(np), X(np), U(np), XM(np), tstart(np), tnode(np);
        MX tcur = MX(spec.t0);
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseIdx& I = idx[k];
            T[k] = w(I.dur) * kTs;
            tstart[k] = sparse_time ? w(I.t0) * kTs : tcur;
            X[k] = reshape(w(Slice(I.x, I.x + static_cast<casadi_int>(kNx) * (I.n + 1))), kNx, I.n + 1) *
                   repmat(xsc, 1, I.n + 1);
            U[k] = reshape(w(Slice(I.u, I.u + static_cast<casadi_int>(kNu) * I.n)), kNu, I.n) * repmat(usc, 1, I.n);
            if (hs) {
                XM[k] = reshape(w(Slice(I.xm, I.xm + static_cast<casadi_int>(kNx) * I.n)), kNx, I.n) *
                        repmat(xsc, 1, I.n);
            }
            tnode[k] = tstart[k] + T[k] * row(spec.phases[k].tau);
            tcur = tcur + T[k];
        }
        const MX t_end = sparse_time ? tstart[np - 1] + T[np - 1] : tcur;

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
            if (sparse_time) {
                lbx[static_cast<std::size_t>(I.t0)] = k == 0 ? spec.t0 / kTs : -kInf;
                ubx[static_cast<std::size_t>(I.t0)] = k == 0 ? spec.t0 / kTs : kInf;
            }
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
                // The gate requires the speedbrake retracted: none on the last interval.
                if (ph.gate && P.gate.speedbrake_retracted && i + 1 == I.n) ubx[b + kSb] = 0.0;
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
            const MX link = X[k](Slice(), 0) - X[k - 1](Slice(), idx[k - 1].n);
            idx[k].g_link = add_g(link / xsc, 0.0, 0.0);
            if (sparse_time) idx[k].g_tlink = add_g((tstart[k] - tstart[k - 1] - T[k - 1]) / kTs, 0.0, 0.0);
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
        // Hermite-Simpson: the stage at every interval midpoint (path constraints there too).
        MX AUXM, XMA;
        if (hs) {
            XMA = MX::horzcat(xmid);
            AUXM = stage.map(ntot)(std::vector<MX>{XMA, UA, T0A + 0.5 * HA, 0.5 * (F0 + F1), CFG}).at(1);
        }
        // Left limits: interior node i with the incoming interval's control u_{i-1}
        // (the control-dependent buffet check; the node outputs above use u_i).
        std::vector<casadi_int> left0(np, -1);
        MX AUXL, XL, UL;
        {
            std::vector<MX> xl, ul, tl;
            std::vector<double> frl;
            std::vector<std::vector<double>> cfgl;
            casadi_int nl = 0;
            for (std::size_t k = 0; k < np; ++k) {
                const PhaseSpec& ph = spec.phases[k];
                const int n = idx[k].n;
                if (!ph.buffet || n < 2) continue;
                left0[k] = nl;
                nl += n - 1;
                xl.push_back(X[k](Slice(), Slice(1, n)));
                ul.push_back(U[k](Slice(), Slice(0, n - 1)));
                tl.push_back(tnode[k](Slice(), Slice(1, n)));
                for (int i = 1; i < n; ++i) {
                    frl.push_back(ph.config.transit ? ph.tau[static_cast<std::size_t>(i)] : 0.0);
                    cfgl.emplace_back(ph.config.c.begin(), ph.config.c.end());
                }
            }
            if (nl > 0) {
                DM CFGL = DM::zeros(static_cast<casadi_int>(kCfgSize), nl);
                for (casadi_int i = 0; i < nl; ++i) {
                    for (casadi_int j = 0; j < static_cast<casadi_int>(kCfgSize); ++j) {
                        CFGL(j, i) = cfgl[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
                    }
                }
                XL = MX::horzcat(xl);
                UL = MX::horzcat(ul);
                AUXL = stage.map(nl)(std::vector<MX>{XL, UL, MX::horzcat(tl), row(frl), CFGL}).at(1);
            }
        }

        // ---- path constraints ----
        // A view of stage outputs on a range of columns (nodes, midpoints or left limits).
        struct View {
            const MX* aux;
            const MX* x;
            const MX* u;
            casadi_int a, b;
            [[nodiscard]] MX A(casadi_int r) const { return (*aux)(r, Slice(a, b)); }
            [[nodiscard]] MX Xr(casadi_int r) const { return (*x)(r, Slice(a, b)); }
            [[nodiscard]] MX Ur(casadi_int r) const { return (*u)(r, Slice(a, b)); }
        };
        const AircraftModel& ac = P.aircraft;
        auto cap_expr = [&](const SpeedCapSpec& c, const View& v) -> MX {
            if (c.soft) {
                const MX& s_eq = S_var[soft_index.at(c.soft_id.empty() ? c.id : c.soft_id)];
                if (c.mach) return (v.A(A_MACH) - c.value - s_eq / 600.0) * 10.0;
                return (v.A(A_CAS) - c.value - s_eq * units::kt) / 10.0;
            }
            if (c.mach) return (v.A(A_MACH) - c.value) * 10.0;
            if (!c.speed_limit_floor) return (v.A(A_CAS) - c.value) / 10.0;
            // The speed limit as the simulator applies it, at every node:
            // max(limit, Vmin clean + 10 kt) in CAS (Vmin clean falls with mass and altitude).
            const MX vmin_eas = K.clean_min_speed_ratio *
                                sqrt(2.0 * v.Xr(cM) * phys::g0 / (phys::rho0 * K.wing_area * K.clean_cl_max));
            const MX vmin_cas = cas_from_mach_p<MxMath>(vmin_eas * v.A(A_MACH) / v.A(A_EAS), v.A(A_P));
            const MX limit = fmax(MX(c.value + c.backoff), vmin_cas + 10.0 * units::kt) - c.backoff;
            return (v.A(A_CAS) - limit) / 10.0;
        };
        auto min_speed_expr = [&](const PhaseSpec& ph, const View& v) -> MX {
            // EAS above the minimum operating speed (ratio x 1 g stall EAS) plus a back-off.
            const MX stall = sqrt(2.0 * v.Xr(cM) * phys::g0 / (phys::rho0 * K.wing_area * v.A(A_CLMAX)));
            return (v.A(A_EAS) - v.A(A_RATIO) * stall - ph.min_speed_backoff) / 10.0;
        };
        auto buffet_expr = [&](const View& v) -> MX {
            const MX mg = v.Xr(cM) * v.A(A_G);
            const MX nb = v.A(A_Q) * K.wing_area * (v.A(A_CLB) + K.cl_speedbrake * v.Ur(cSb)) / mg;
            return nb - v.A(A_N);
        };
        auto reserve_expr = [&](const View& v) -> MX {
            return v.A(A_Q) * K.wing_area * v.A(A_CLB) / (v.Xr(cM) * v.A(A_G)) - ac.maneuver_reserve_g;
        };
        auto ceiling_expr = [&](const View& v) -> MX {
            return (ac.max_operating_pressure_altitude - v.A(A_HP)) / 100.0;
        };
        // The same constraint at the shared boundary node of phase k-1 (linked
        // states): the node-0 copy would duplicate it (redundant when active).
        auto same_cap = [](const PhaseSpec& p, const SpeedCapSpec& c) {
            return std::any_of(p.caps.begin(), p.caps.end(), [&](const SpeedCapSpec& o) {
                return o.id == c.id && o.mach == c.mach && o.lower == c.lower && o.speed_limit_floor == c.speed_limit_floor &&
                       o.soft == c.soft && o.soft_id == c.soft_id && std::abs(o.value - c.value) < 1e-12 &&
                       std::abs(o.backoff - c.backoff) < 1e-12;
            });
        };
        auto same_config_at_boundary = [](const PhaseSpec& a, const PhaseSpec& b) {
            for (std::size_t j = 0; j < kCfgSize; j += 2) {
                if (std::abs(a.config.c[j + 1] - b.config.c[j]) > 1e-12) return false;
            }
            return true;
        };
        double end_level = kNaN;  // pressure altitude pinned at the previous phase's last node
        for (std::size_t k = 0; k < np; ++k) {
            const PhaseSpec& ph = spec.phases[k];
            const PhaseSpec* prev = k > 0 ? &spec.phases[k - 1] : nullptr;
            PhaseIdx& I = idx[k];
            const int n = I.n;
            const casadi_int c0 = col0[k];
            // First node of a state-only constraint: 1 for the fixed initial node
            // and where phase k-1 already imposes it at the shared node.
            auto first_of = [&](bool dup) { return k == 0 || dup ? 1 : 0; };
            auto node_path = [&](const std::string& name, int first, const std::function<MX(const View&)>& e, double lo,
                                 double hi) {
                if (first > n) return;
                const View v{&AUX, &XN, &UN, c0 + first, c0 + n + 1};
                I.g_path[name] = {add_g(e(v), lo, hi), first, n};
            };
            casadi_int m0 = 0;  // first midpoint column of this phase
            for (std::size_t q = 0; q < k; ++q) m0 += idx[q].n;
            auto mid_path = [&](const std::string& name, const std::function<MX(const View&)>& e, double lo, double hi) {
                if (!hs || n < 1) return;
                const View v{&AUXM, &XMA, &UA, m0, m0 + n};
                I.g_path_mid[name] = {add_g(e(v), lo, hi), 0, n - 1};
            };
            for (const SpeedCapSpec& c : ph.caps) {
                const auto e = [&](const View& v) { return cap_expr(c, v); };
                const double lo = c.lower ? 0.0 : -kInf, hi = c.lower ? kInf : 0.0;
                const int first = first_of(prev && same_cap(*prev, c));
                node_path(c.id, first, e, lo, hi);
                mid_path(c.id, e, lo, hi);
                if (c.soft && first <= n) {
                    const View v{&AUX, &XN, &UN, c0 + first, c0 + n + 1};
                    add_soft_eval(c.soft_id.empty() ? c.id : c.soft_id, WindowSpec::Kind::Speed, c.mach, -kInf,
                                  c.value + c.backoff + c.tolerance, v.A(c.mach ? A_MACH : A_CAS));
                }
            }
            {
                const bool dup = prev && same_config_at_boundary(*prev, ph) &&
                                 std::abs(prev->min_speed_backoff - ph.min_speed_backoff) < 1e-12;
                const auto e = [&](const View& v) { return min_speed_expr(ph, v); };
                node_path("min_speed", first_of(dup), e, 0.0, kInf);
                mid_path("min_speed", e, 0.0, kInf);
            }
            if (ph.buffet) {
                // Control-dependent: every node with its own control (node 0 of phase 0
                // too: u_0 is free), interior nodes also with the incoming control.
                node_path("buffet", 0, buffet_expr, 0.0, kInf);
                mid_path("buffet", buffet_expr, 0.0, kInf);
                if (left0[k] >= 0) {
                    const View v{&AUXL, &XL, &UL, left0[k], left0[k] + n - 1};
                    I.g_path["buffet_left"] = {add_g(buffet_expr(v), 0.0, kInf), 1, n - 1};
                }
                if (ph.buffet_reserve) {
                    node_path("buffet_reserve", first_of(prev && prev->buffet && prev->buffet_reserve), reserve_expr, 0.0,
                              kInf);
                    mid_path("buffet_reserve", reserve_expr, 0.0, kInf);
                }
            }
            if (ph.ceiling) {
                node_path("ceiling", first_of(prev && prev->ceiling), ceiling_expr, 0.0, kInf);
                mid_path("ceiling", ceiling_expr, 0.0, kInf);
            }
            if (ph.max_bank < 1e100) {
                // The coordinated turn on an arc within the commanded bank (less a back-off).
                const double tb = std::tan(std::max(ph.max_bank, 1.0 * units::deg));
                const auto e = [&](const View& v) {
                    const MX t = v.A(A_TBANK);
                    return (t * t - tb * tb) / (tb * tb);
                };
                const bool dup = prev && std::abs(prev->max_bank - ph.max_bank) < 1e-12;
                node_path("turn.bank", first_of(dup), e, -kInf, 0.0);
                mid_path("turn.bank", e, -kInf, 0.0);
            }
            double level_here = kNaN;
            if (ph.level) {
                if (!std::isnan(ph.level_hp)) {
                    // A cruise level: node 0 is the previous level phase's last node
                    // (linkage), already at this level when that phase is level there.
                    const bool dup = prev && !std::isnan(end_level) && std::abs(end_level - ph.level_hp) < 1e-9;
                    node_path("level", first_of(dup), [&](const View& v) { return (v.A(A_HP) - ph.level_hp) / 100.0; },
                              0.0, 0.0);
                    level_here = ph.level_hp;
                } else if (n >= 1) {
                    // A hold: level at its entry (node 0) altitude.
                    const MX hp = AUX(A_HP, Slice(c0 + 1, c0 + n + 1)) - AUX(A_HP, c0);
                    I.g_path["level"] = {add_g(hp / 100.0, 0.0, 0.0), 1, n};
                    level_here = end_level;
                }
            }
            if (ph.end == PhaseSpec::End::PressureAltitude) level_here = ph.end_altitude;
            end_level = level_here;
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
                const MX hq = baro_altitude_std<MxMath>(AUX(A_P, ce), ph.end_setting);
                I.g_event["capture"] = add_g((hq - ph.end_altitude) / 100.0, 0.0, 0.0);
            } else if (ph.end == PhaseSpec::End::PressureAltitude) {
                I.g_event["level_off"] = add_g((AUX(A_HP, ce) - ph.end_altitude) / 100.0, 0.0, 0.0);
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
                            case AltitudeDatum::Qnh: e = baro_altitude_std<MxMath>(AUX(A_P, ce), ws.setting); break;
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
                if (!ws.soft) {
                    I.g_event[key] = add_g(e / sc, lo, hi);
                } else {
                    const double met_lo = ws.met_lower > -1e100 ? ws.met_lower : ws.lower;
                    const double met_hi = ws.met_upper < 1e100 ? ws.met_upper : ws.upper;
                    add_soft_eval(ws.id, ws.kind, ws.mach, met_lo, met_hi, e);
                    const MX& s_u = S_var[soft_index.at(ws.id)];
                    const MX s_phys = ws.kind == WindowSpec::Kind::Time       ? s_u
                                      : ws.kind == WindowSpec::Kind::Altitude ? s_u * units::ft
                                      : ws.mach                               ? s_u / 600.0
                                                                              : s_u * units::kt;
                    if (lo > -1e100 && hi < 1e100) {
                        I.g_event[key + ":lo"] = add_g((e + s_phys) / sc, lo, kInf);
                        I.g_event[key + ":hi"] = add_g((e - s_phys) / sc, -kInf, hi);
                    } else if (lo > -1e100) {
                        I.g_event[key] = add_g((e + s_phys) / sc, lo, kInf);
                    } else if (hi < 1e100) {
                        I.g_event[key] = add_g((e - s_phys) / sc, -kInf, hi);
                    }
                }
            }
        }
        // Soft windows on a route crossing coincident with (t0, x0): replay
        // evaluates that crossing at t0, so record its exact un-insetted
        // shortfall in soft_eval_fn for replay agreement.
        for (const WindowSpec& ws : spec.start_windows) {
            if (!ws.soft) continue;
            MX e;
            const casadi_int c0 = col0[0];
            switch (ws.kind) {
                case WindowSpec::Kind::Time: e = tstart[0]; break;
                case WindowSpec::Kind::Altitude:
                    switch (ws.datum) {
                        case AltitudeDatum::PressureAltitude: e = AUX(A_HP, c0); break;
                        case AltitudeDatum::Qnh: e = baro_altitude_std<MxMath>(AUX(A_P, c0), ws.setting); break;
                        case AltitudeDatum::Msl: e = AUX(A_HMSL, c0); break;
                        case AltitudeDatum::Ellipsoidal: e = X[0](cH, 0); break;
                    }
                    break;
                case WindowSpec::Kind::Speed: e = ws.mach ? AUX(A_MACH, c0) : AUX(A_CAS, c0); break;
            }
            const double met_lo = ws.met_lower > -1e100 ? ws.met_lower : ws.lower;
            const double met_hi = ws.met_upper < 1e100 ? ws.met_upper : ws.upper;
            add_soft_eval(ws.id, ws.kind, ws.mach, met_lo, met_hi, e);
        }

        // ---- objective ----
        const std::size_t last = np - 1;
        MX J = (spec.x0[kM] - X[last](cM, idx[last].n)) + spec.time_cost * (t_end - spec.t0);
        for (std::size_t q = 0; q < soft_vars.size(); ++q) {
            const SoftVar& sv = soft_vars[q];
            const MX& s = S_var[q];
            J = J + sv.penalty_w * (s * s + sv.penalty_a * s);
        }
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
        if (!soft_eval_parts.empty()) {
            soft_eval_fn = Function("soft_eval", {w}, {MX::vertcat(soft_eval_parts)});
        }
    }

    // warm: 0 cold, 1 dual warm start from an optimal record of the same
    // structure, 2 dual warm start across a partial splice (moderate options).
    Function make_solver(int warm) const {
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
        ip["mu_strategy"] = warm == 1 ? S.warm_mu_strategy : warm == 2 ? S.partial_warm_mu_strategy : S.mu_strategy;
        if (!S.exact_hessian) ip["hessian_approximation"] = "limited-memory";
        if (warm == 1) {
            ip["warm_start_init_point"] = "yes";
            ip["warm_start_bound_push"] = S.warm_bound_push;
            ip["warm_start_bound_frac"] = S.warm_bound_frac;
            ip["warm_start_slack_bound_push"] = S.warm_slack_bound_push;
            ip["warm_start_slack_bound_frac"] = S.warm_slack_bound_frac;
            ip["warm_start_mult_bound_push"] = S.warm_mult_bound_push;
            ip["mu_init"] = S.warm_mu_init;
        } else if (warm == 2) {
            ip["warm_start_init_point"] = "yes";
            ip["warm_start_bound_push"] = S.partial_warm_bound_push;
            ip["warm_start_bound_frac"] = S.partial_warm_bound_push;
            ip["warm_start_slack_bound_push"] = S.partial_warm_bound_push;
            ip["warm_start_slack_bound_frac"] = S.partial_warm_bound_push;
            ip["warm_start_mult_bound_push"] = S.partial_warm_bound_push;
            ip["mu_init"] = S.partial_warm_mu_init;
        }
        Dict opts;
        opts["ipopt"] = ip;
        opts["print_time"] = false;
        opts["error_on_fail"] = false;
        const char* name = warm == 1 ? "arrival_warm" : warm == 2 ? "arrival_warm_partial" : "arrival_cold";
        return casadi::nlpsol(name, "ipopt", casadi::MXDict{{"x", w}, {"f", f}, {"g", g}}, opts);
    }

    // ---- packing ----
    void pack(const WarmStart& ws, std::vector<double>& x0, std::vector<double>& lx, std::vector<double>& lg,
              bool clamp_bounds = true) const {
        x0.assign(static_cast<std::size_t>(nw), 0.0);
        lx.assign(static_cast<std::size_t>(nw), 0.0);
        lg.assign(static_cast<std::size_t>(ng), 0.0);
        const bool hs = S.transcription == Transcription::HermiteSimpson;
        double t_acc = spec.t0;
        for (std::size_t k = 0; k < spec.phases.size(); ++k) {
            const PhaseRecord& r = ws.phases[k];
            const PhaseIdx& I = idx[k];
            const auto D = static_cast<std::size_t>(I.dur);
            x0[D] = r.duration / kTs;
            if (sparse_time) x0[static_cast<std::size_t>(I.t0)] = t_acc / kTs;
            t_acc += r.duration;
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
            if (sparse_time) lx[static_cast<std::size_t>(I.t0)] = r.lam_t0;
            if (I.g_tlink >= 0) lg[static_cast<std::size_t>(I.g_tlink)] = r.lam_tlink;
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
            auto put = [&](const std::map<std::string, PathIdx>& rows, const std::map<std::string, std::vector<double>>& lam) {
                for (const auto& [name, pos] : rows) {
                    const auto it = lam.find(name);
                    if (it == lam.end()) continue;
                    for (int i = pos.first; i <= pos.last; ++i) {
                        const auto ii = static_cast<std::size_t>(i);
                        if (ii < it->second.size()) lg[static_cast<std::size_t>(pos.start + (i - pos.first))] = it->second[ii];
                    }
                }
            };
            put(I.g_path, r.lam_path);
            put(I.g_path_mid, r.lam_path_mid);
            for (const auto& [name, at] : I.g_event) {
                const auto it = r.lam_event.find(name);
                if (it != r.lam_event.end()) lg[static_cast<std::size_t>(at)] = it->second;
            }
        }
        for (const SoftVar& sv : soft_vars) {
            double val = 0.0;
            if (const auto it = ws.soft_slack_vars.find(sv.id); it != ws.soft_slack_vars.end()) {
                val = it->second;
            } else if (const auto it2 = ws.soft_slacks.find(sv.id); it2 != ws.soft_slacks.end()) {
                val = it2->second.unit == "Mach" ? it2->second.slack * 600.0 : it2->second.slack;
            }
            x0[static_cast<std::size_t>(sv.var)] = std::max(0.0, val) / sv.var_scale;
            if (ws.has_duals) {
                if (const auto it = ws.lam_soft_slack.find(sv.id); it != ws.lam_soft_slack.end()) {
                    lx[static_cast<std::size_t>(sv.var)] = it->second;
                }
            }
        }
        // The initial point inside the variable bounds (a spliced or remapped
        // record can carry a control another phase kind allows, e.g. gamma > 0
        // mapped into a descent, or a speedbrake into a cruise).
        if (clamp_bounds) {
            for (std::size_t i = 0; i < x0.size(); ++i) x0[i] = std::clamp(x0[i], lbx[i], ubx[i]);
        }
    }

    static NlpX lerp_state(const NlpX& a, const NlpX& b) {
        NlpX r{};
        for (std::size_t j = 0; j < kNx; ++j) r[j] = 0.5 * (a[j] + b[j]);
        return r;
    }

    WarmStart unpack(const std::vector<double>& x, const std::vector<double>& lx, const std::vector<double>& lg) const {
        WarmStart ws;
        ws.transcription = transcription_name();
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
            if (sparse_time) r.lam_t0 = lx[static_cast<std::size_t>(I.t0)];
            if (I.g_tlink >= 0) r.lam_tlink = lg[static_cast<std::size_t>(I.g_tlink)];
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
            auto get = [&](const std::map<std::string, PathIdx>& rows, std::size_t size,
                           std::map<std::string, std::vector<double>>& lam) {
                for (const auto& [name, pos] : rows) {
                    std::vector<double> v(size, 0.0);
                    for (int i = pos.first; i <= pos.last; ++i) {
                        v[static_cast<std::size_t>(i)] = lg[static_cast<std::size_t>(pos.start + (i - pos.first))];
                    }
                    lam[name] = std::move(v);
                }
            };
            get(I.g_path, static_cast<std::size_t>(I.n) + 1, r.lam_path);
            get(I.g_path_mid, static_cast<std::size_t>(I.n), r.lam_path_mid);
            for (const auto& [name, at] : I.g_event) r.lam_event[name] = lg[static_cast<std::size_t>(at)];
            r.s_begin = r.x.front()[kS];
            r.s_end = r.x.back()[kS];
            ws.phases.push_back(std::move(r));
        }
        ws.t_end = t;
        for (const SoftVar& sv : soft_vars) {
            ws.soft_slack_vars[sv.id] = x[static_cast<std::size_t>(sv.var)] * sv.var_scale;
            ws.lam_soft_slack[sv.id] = lx[static_cast<std::size_t>(sv.var)];
        }
        if (!soft_eval_items.empty() && !soft_eval_fn.is_null()) {
            const std::vector<double> vals =
                static_cast<std::vector<double>>(soft_eval_fn(std::vector<DM>{DM(x)}).at(0));
            std::map<std::string, double> best_score;
            for (const SoftEvalItem& it : soft_eval_items) {
                double raw = 0.0;
                for (std::size_t r = it.row_begin; r < it.row_end; ++r) {
                    const double v = vals[r];
                    if (!std::isfinite(v)) {
                        raw = kInf;
                        break;
                    }
                    if (it.met_lower > -1e100) raw = std::max(raw, it.met_lower - v);
                    if (it.met_upper < 1e100) raw = std::max(raw, v - it.met_upper);
                }
                double sl = 0.0, score = 0.0;
                std::string unit;
                switch (it.kind) {
                    case WindowSpec::Kind::Time:
                        sl = raw;
                        score = sl;
                        unit = "s";
                        if (sl < 1e-4) sl = score = 0.0;
                        break;
                    case WindowSpec::Kind::Altitude:
                        sl = raw / units::ft;
                        score = sl;
                        unit = "ft";
                        if (sl < 1e-3) sl = score = 0.0;
                        break;
                    case WindowSpec::Kind::Speed:
                        sl = it.mach ? raw : raw / units::kt;
                        score = it.mach ? sl * 600.0 : sl;
                        unit = it.mach ? "Mach" : "kt";
                        if (score < 1e-4) sl = score = 0.0;
                        break;
                }
                const auto prev = best_score.find(it.id);
                if (prev == best_score.end() || score > prev->second) {
                    best_score[it.id] = score;
                    ws.soft_slacks[it.id] = {sl, unit};
                }
            }
        }
        return ws;
    }
};


ArrivalNlp::ArrivalNlp(const Problem& problem, const ProfileParams& profile, ArrivalSpec spec, const NlpSettings& settings)
    : impl_(std::make_unique<Impl>(problem, profile, std::move(spec), settings)) {
    const double t0 = now();
    Impl& I = *impl_;
    if (I.spec.phases.empty()) throw std::invalid_argument("ArrivalNlp: the arrival spec has no phases");
    for (const PhaseSpec& p : I.spec.phases) {
        if (p.intervals() < 1) throw std::invalid_argument("ArrivalNlp: phase " + p.id + " has no interval");
    }
    I.sg = surrogates_for(problem, I.spec, settings.surrogate, I.diags);
    if (I.diags.has_errors()) {
        // An unphysical surrogate (e.g. a fuel-flow spline dipping negative) is
        // never optimized on.
        throw std::runtime_error("surrogate checks failed: " + I.diags.to_string());
    }
    I.build_functions();
    I.build_nlp();
    I.build = now() - t0;
}

ArrivalNlp::~ArrivalNlp() = default;

const ArrivalSpec& ArrivalNlp::spec() const { return impl_->spec; }
const Surrogates& ArrivalNlp::surrogates() const { return impl_->sg; }
const Diagnostics& ArrivalNlp::diagnostics() const { return impl_->diags; }
double ArrivalNlp::build_wall() const { return impl_->build; }
const casadi::Function& ArrivalNlp::stage_function() const { return impl_->stage; }

bool ArrivalNlp::set_window(const std::string& id, double lower, double upper, std::optional<bool> mach) {
    Impl& I = *impl_;
    struct Hit {
        std::size_t phase, window;
    };
    std::vector<Hit> hits;
    for (std::size_t k = 0; k < I.spec.phases.size(); ++k) {
        const PhaseSpec& ph = I.spec.phases[k];
        for (std::size_t j = 0; j < ph.end_windows.size(); ++j) {
            const WindowSpec& ws = ph.end_windows[j];
            if (ws.id != id) continue;
            if (mach && (ws.kind != WindowSpec::Kind::Speed || ws.mach != *mach)) continue;
            hits.push_back({k, j});
        }
    }
    // One window only: a CAS/Mach pair of one restriction needs the basis
    // (the same numbers cannot bound both).
    if (hits.size() != 1) return false;
    PhaseSpec& ph = I.spec.phases[hits[0].phase];
    WindowSpec& ws = ph.end_windows[hits[0].window];
    ws.lower = lower;
    ws.upper = upper;
    const double sc = window_scale(ws);
    const std::string key = ws.id + "@" + std::to_string(hits[0].window);
    const auto& ev = I.idx[hits[0].phase].g_event;
    if (ev.count(key + ":lo") && ev.count(key + ":hi")) {
        I.lbg[static_cast<std::size_t>(ev.at(key + ":lo"))] = lower > -1e100 ? lower / sc : -kInf;
        I.ubg[static_cast<std::size_t>(ev.at(key + ":hi"))] = upper < 1e100 ? upper / sc : kInf;
        return true;
    }
    const auto it = ev.find(key);
    if (it == ev.end()) return false;
    if (ws.soft && lower > -1e100 && upper < 1e100) return false;
    const auto at = static_cast<std::size_t>(it->second);
    I.lbg[at] = lower > -1e100 ? lower / sc : -kInf;
    I.ubg[at] = upper < 1e100 ? upper / sc : kInf;
    return true;
}

NlpSolveStats ArrivalNlp::solve(const WarmStart& init, bool warm, WarmStart& solution) {
    Impl& I = *impl_;
    NlpSolveStats st;
    // A dual warm start needs multipliers from an optimal solve of the same
    // transcription; otherwise only the primal point is reused, with the cold
    // options. A record spliced across a structure change (phases filled or
    // remapped with zero duals, spans rescaled) gets moderate warm options.
    if (warm && !(init.has_duals && init.duals_optimal)) warm = false;
    if (warm && init.transcription != I.transcription_name()) warm = false;
    const int mode = !warm ? 0 : init.partial ? 2 : 1;
    st.warm = warm;
    st.partial_warm = mode == 2;
    st.variables = static_cast<int>(I.nw);
    st.constraints = static_cast<int>(I.ng);
    st.intervals = I.spec.total_intervals();
    std::string why;
    if (!compatible(init, I.spec, &why)) {
        st.status = "incompatible initial point: " + why;
        return st;
    }
    const double tb = now();
    Function& solver = mode == 1 ? I.solver_warm : mode == 2 ? I.solver_partial : I.solver_cold;
    if (solver.is_null()) solver = I.make_solver(mode);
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

std::vector<ConstraintViolation> ArrivalNlp::evaluate(const WarmStart& point, double tol) const {
    const Impl& I = *impl_;
    std::vector<ConstraintViolation> out;
    std::string why;
    if (!compatible(point, I.spec, &why)) {
        throw std::invalid_argument("ArrivalNlp::evaluate: incompatible point: " + why);
    }
    std::vector<double> x0, lx, lg;
    I.pack(point, x0, lx, lg, /*clamp_bounds=*/false);
    auto check_row = [&](const std::string& phase, const std::string& kind, const std::string& name, int index,
                         double v, double lo, double hi, double scale) {
        const double viol = !std::isfinite(v) ? kInf : std::max({0.0, lo - v, v - hi});
        if (viol > tol) {
            out.push_back({phase, kind, name, index, v * scale, lo > -1e100 ? lo * scale : -kInf,
                           hi < 1e100 ? hi * scale : kInf, viol * scale});
        }
    };
    const char* xnames[kNx] = {"s", "h", "V", "m"};
    const char* unames[kNu] = {"gamma", "eta", "sb"};
    const bool hs = I.S.transcription == Transcription::HermiteSimpson;
    for (std::size_t k = 0; k < I.spec.phases.size(); ++k) {
        const std::string& pid = I.spec.phases[k].id;
        const Impl::PhaseIdx& P = I.idx[k];
        const auto D = static_cast<std::size_t>(P.dur);
        check_row(pid, "bound", "dur", -1, x0[D], I.lbx[D], I.ubx[D], kTs);
        if (I.sparse_time) {
            const auto T0 = static_cast<std::size_t>(P.t0);
            check_row(pid, "bound", "t0", -1, x0[T0], I.lbx[T0], I.ubx[T0], kTs);
        }
        for (int i = 0; i <= P.n; ++i) {
            for (std::size_t j = 0; j < kNx; ++j) {
                const auto p = static_cast<std::size_t>(P.x) + kNx * static_cast<std::size_t>(i) + j;
                check_row(pid, "bound", std::string("x.") + xnames[j], i, x0[p], I.lbx[p], I.ubx[p], kXs[j]);
            }
        }
        for (int i = 0; i < P.n; ++i) {
            for (std::size_t j = 0; j < kNu; ++j) {
                const auto p = static_cast<std::size_t>(P.u) + kNu * static_cast<std::size_t>(i) + j;
                check_row(pid, "bound", std::string("u.") + unames[j], i, x0[p], I.lbx[p], I.ubx[p], kUs[j]);
            }
            if (hs) {
                for (std::size_t j = 0; j < kNx; ++j) {
                    const auto p = static_cast<std::size_t>(P.xm) + kNx * static_cast<std::size_t>(i) + j;
                    check_row(pid, "bound", std::string("xm.") + xnames[j], i, x0[p], I.lbx[p], I.ubx[p], kXs[j]);
                }
            }
        }
    }
    for (const Impl::SoftVar& sv : I.soft_vars) {
        const auto p = static_cast<std::size_t>(sv.var);
        check_row("soft", "bound", sv.id, -1, x0[p], I.lbx[p], I.ubx[p], sv.var_scale);
    }
    for (std::size_t i = 0; i < x0.size(); ++i) x0[i] = std::clamp(x0[i], I.lbx[i], I.ubx[i]);
    const Function fg("eval_g", {I.w}, {I.g});
    const std::vector<double> gv = static_cast<std::vector<double>>(fg(std::vector<DM>{DM(x0)}).at(0));
    for (std::size_t k = 0; k < I.spec.phases.size(); ++k) {
        const std::string& pid = I.spec.phases[k].id;
        const Impl::PhaseIdx& P = I.idx[k];
        for (int i = 0; i < P.n; ++i) {
            for (std::size_t j = 0; j < kNx; ++j) {
                const auto r = static_cast<std::size_t>(P.g_def) + kNx * static_cast<std::size_t>(i) + j;
                check_row(pid, "defect", xnames[j], i, gv[r], I.lbg[r], I.ubg[r], 1.0);
                if (hs && P.g_mid >= 0) {
                    const auto rm = static_cast<std::size_t>(P.g_mid) + kNx * static_cast<std::size_t>(i) + j;
                    check_row(pid, "defect_mid", xnames[j], i, gv[rm], I.lbg[rm], I.ubg[rm], 1.0);
                }
            }
        }
        if (P.g_link >= 0) {
            for (std::size_t j = 0; j < kNx; ++j) {
                const auto r = static_cast<std::size_t>(P.g_link) + j;
                check_row(pid, "link", xnames[j], 0, gv[r], I.lbg[r], I.ubg[r], 1.0);
            }
        }
        if (P.g_tlink >= 0) {
            const auto r = static_cast<std::size_t>(P.g_tlink);
            check_row(pid, "link", "t0", 0, gv[r], I.lbg[r], I.ubg[r], 1.0);
        }
        auto scan = [&](const char* kind, const std::map<std::string, Impl::PathIdx>& rows) {
            for (const auto& [name, pos] : rows) {
                for (int i = pos.first; i <= pos.last; ++i) {
                    const auto r = static_cast<std::size_t>(pos.start + (i - pos.first));
                    check_row(pid, kind, name, i, gv[r], I.lbg[r], I.ubg[r], 1.0);
                }
            }
        };
        scan("path", P.g_path);
        scan("path_mid", P.g_path_mid);
        for (const auto& [name, at] : P.g_event) {
            const auto r = static_cast<std::size_t>(at);
            check_row(pid, "event", name, -1, gv[r], I.lbg[r], I.ubg[r], 1.0);
        }
    }
    return out;
}

// ---------------------------------------------------------------------------

namespace {

// One solve of the refinement loop.
struct Round {
    int index = 0;
    ArrivalSpec spec;
    WarmStart solution;
    NlpSolveStats stats;
};

Trajectory no_trajectory(const ArrivalSpec& spec, const std::string& reason) {
    // Never a vacuous ReachedGate/feasible default: no verified trajectory exists.
    Trajectory t;
    t.status = RunStatus::IntegrationFailure;
    t.status_detail = "no verified trajectory: " + reason;
    t.t_start = t.t_end = spec.t0;
    t.mass_start = t.mass_end = spec.x0[kM];
    t.objective = kNaN;
    MarginRecord m;
    m.id = "nlp.verified";
    m.kind = "termination";
    m.unit = "state";
    m.margin = -1.0;
    m.evaluated = true;
    m.leg_index = spec.gate_leg;
    t.margins.push_back(m);
    return t;
}

}  // namespace

NlpResult unsupported_result(const Diagnostics& diagnostics, const std::string& reason, const Trajectory* fallback) {
    NlpResult res;
    res.outcome = NlpOutcome::Unsupported;
    res.diagnostics = diagnostics;
    if (!reason.empty()) {
        res.reason = reason;
    } else if (const Diagnostic* err = diagnostics.first_error()) {
        res.reason = err->code + ": " + err->message;
    } else {
        res.reason = diagnostics.to_string();
    }
    const Trajectory* fb = fallback && fallback->feasible() ? fallback : nullptr;
    if (fallback && !fb) {
        res.diagnostics.warning("nlp.fallback.infeasible",
                                "the fallback trajectory is not feasible: it is neither returned nor compared against",
                                "unsupported_result");
    }
    res.fallback = fb != nullptr;
    res.trajectory = fb ? *fb : no_trajectory(res.spec, res.reason);
    res.wall_time = 0.0;
    return res;
}

NlpResult solve_arrival(const Problem& problem, const ProfileParams& profile, ArrivalSpec spec, const WarmStart& init,
                        bool warm, const NlpSettings& settings, const ArrivalOptions& options,
                        const Trajectory* fallback) {
    const double t0 = now();
    NlpResult res;
    // Only a feasible fallback is a verified fallback.
    const Trajectory* fb = fallback && fallback->feasible() ? fallback : nullptr;
    if (fallback && !fb) {
        res.diagnostics.warning("nlp.fallback.infeasible",
                                "the fallback trajectory is not feasible: it is neither returned nor compared against",
                                "solve_arrival");
    }
    if (spec.phases.empty()) {
        res.spec = std::move(spec);
        res.outcome = NlpOutcome::Failed;
        res.reason = "empty arrival spec (no phases)";
        res.fallback = fb != nullptr;
        res.trajectory = fb ? *fb : no_trajectory(res.spec, res.reason);
        res.wall_time = now() - t0;
        return res;
    }
    WarmStart start = init;
    bool use_warm = warm;
    std::vector<Round> converged;  // every converged round, in order
    std::vector<NlpReplayReport> reports;
    bool any_accepted = false;
    std::optional<Round> last;     // the last round that produced an iterate
    std::string stop;              // why the loop ended before refinement finished (if it did)
    for (int round = 0;; ++round) {
        std::unique_ptr<ArrivalNlp> nlp;
        try {
            nlp = std::make_unique<ArrivalNlp>(problem, profile, spec, settings);
        } catch (const std::exception& e) {
            stop = "NLP construction failed (round " + std::to_string(round) + "): " + e.what();
            break;
        }
        res.diagnostics.append(nlp->diagnostics());
        WarmStart sol;
        NlpSolveStats st = nlp->solve(start, use_warm, sol);
        res.rounds.push_back(st);
        if (!st.success && use_warm && !sol.phases.empty() && st.status != "Maximum_WallTime_Exceeded") {
            // Tight monotone dual warm starts on a refined mesh can declare
            // infeasibility or stall in restoration even though the same primal
            // iterate solves cleanly cold.
            WarmStart sol_cold;
            const NlpSolveStats st_cold = nlp->solve(start, false, sol_cold);
            res.rounds.push_back(st_cold);
            if (st_cold.success && !sol_cold.phases.empty()) {
                sol = std::move(sol_cold);
                st = st_cold;
            }
        }
        if (sol.phases.empty()) {
            stop = "solver produced no iterate (round " + std::to_string(round) + "): " + st.status;
            break;
        }
        last = Round{round, nlp->spec(), sol, st};
        if (!st.success) {
            stop = "Ipopt (round " + std::to_string(round) + "): " + st.status;
            break;
        }
        converged.push_back(*last);
        reports.push_back(replay_nlp(problem, profile, last->spec, last->solution, settings.replay));
        if (reports.back().accepted) any_accepted = true;
        // Mesh refinement on the smooth model (only for a converged iterate).
        const int max_rounds = options.refine_rounds +
                               (options.refine_rounds > 0 && !any_accepted ? options.extra_refine_if_unverified : 0);
        if (round < max_rounds) {
            auto err = interval_errors(problem, nlp->surrogates(), spec, sol, options.refine_tolerance);
            if (!reports.back().accepted) {
                // Target intervals containing replay-caught path violations (between-node
                // excursions).
                for (const MarginRecord* m : reports.back().trajectory.violations()) {
                    if (!std::isfinite(m->t)) continue;
                    for (std::size_t k = 0; k < sol.phases.size() && k < err.size(); ++k) {
                        const PhaseRecord& pr = sol.phases[k];
                        if (m->t < pr.t0 - 1e-6 || m->t > pr.t0 + pr.duration + 1e-6) continue;
                        for (std::size_t i = 0; i + 1 < pr.tau.size() && i < err[k].size(); ++i) {
                            const double ta = pr.t0 + pr.tau[i] * pr.duration;
                            const double tb = pr.t0 + pr.tau[i + 1] * pr.duration;
                            if (m->t >= ta - 1e-6 && m->t <= tb + 1e-6) err[k][i] = std::max(err[k][i], 10.0);
                        }
                    }
                }
            }
            ArrivalSpec refined = spec;
            int split = refine_mesh(refined, err, options.max_intervals_per_phase, &sol);
            if (!reports.back().accepted && !(reports.back().max_crossing_time_error <= settings.replay.crossing_time)) {
                // When a free-station phase boundary (e.g. TOC) shifts relative to the
                // native trajectory, route arcs inside the phase can drift off the
                // initial arc-clustered tau nodes and sit inside a long interval, leaving
                // O(h) error across the 50 m curvature ramp. Re-align arc-entry/exit
                // tau nodes to the actual solution's station profile.
                for (std::size_t k = 0; k < refined.phases.size() && k < sol.phases.size(); ++k) {
                    PhaseSpec& ph = refined.phases[k];
                    if (ph.kind == PhaseKind::Transit) continue;
                    const PhaseRecord& pr = sol.phases[k];
                    if (pr.x.size() < 2) continue;
                    const double slo = pr.x.front()[kS], shi = pr.x.back()[kS];
                    std::vector<double> extra;
                    auto tau_at_s = [&](double s_target) -> double {
                        for (std::size_t i = 0; i + 1 < pr.x.size(); ++i) {
                            const double sa = pr.x[i][kS], sb = pr.x[i + 1][kS];
                            if (sb >= s_target && sa <= s_target && sb > sa + 1e-6) {
                                const double f = (s_target - sa) / (sb - sa);
                                return pr.tau[i] + f * (pr.tau[i + 1] - pr.tau[i]);
                            }
                        }
                        return kNaN;
                    };
                    for (const RouteSegment& seg : problem.route.segments()) {
                        if (seg.kind != SegmentKind::Arc || seg.s_end <= slo + 1.0 || seg.s_start >= shi - 1.0) continue;
                        for (double s_mark : {std::max(seg.s_start, slo), 0.5 * (std::max(seg.s_start, slo) + std::min(seg.s_end, shi)),
                                              std::min(seg.s_end, shi)}) {
                            const double tm = tau_at_s(s_mark);
                            if (std::isfinite(tm) && tm > 1e-4 && tm < 1.0 - 1e-4) extra.push_back(tm);
                        }
                    }
                    if (!extra.empty()) {
                        for (double v : extra) {
                            if (ph.intervals() >= options.max_intervals_per_phase) break;
                            bool close = false;
                            for (double existing : ph.tau) {
                                if (std::abs(existing - v) * pr.duration < 2.0) {
                                    close = true;
                                    break;
                                }
                            }
                            if (!close) {
                                ph.tau.push_back(v);
                                ++split;
                            }
                        }
                        std::sort(ph.tau.begin(), ph.tau.end());
                    }
                }
            }
            if (split > 0) {
                start = splice_warm_start(sol, refined, sol, {}, nullptr);
                spec = std::move(refined);
                use_warm = true;
                continue;
            }
        }
        break;
    }

    // Every converged round was replayed; the verified one with the lowest
    // replayed objective is the candidate (the latest on a tie): a refinement
    // round that fails replay, or converges worse, never discards a verified
    // earlier round.
    std::optional<std::size_t> best;
    for (std::size_t i = converged.size(); i-- > 0;) {
        if (!reports[i].accepted) continue;
        const double tie = std::max(settings.replay.fuel_absolute, settings.replay.fuel_fraction * reports[i].fuel_replay);
        const int ci = reports[i].trajectory.all_met() ? 0 : 1;
        const int cb = best ? (reports[*best].trajectory.all_met() ? 0 : 1) : 2;
        if (!best || ci < cb || (ci == cb && reports[i].trajectory.objective < reports[*best].trajectory.objective - tie)) {
            best = i;
        }
    }
    auto take = [&](const Round& r) {
        res.spec = r.spec;
        res.solution = r.solution;
        res.stats = r.stats;
        res.round = r.index;
        res.nlp_fuel = r.spec.x0[kM] - r.solution.phases.back().x.back()[kM];
        res.nlp_time = r.solution.t_end;
    };
    if (best) {
        take(converged[*best]);
        res.replay = std::move(reports[*best]);
        res.outcome = NlpOutcome::Verified;
        res.reason = "replay accepted";
        if (*best + 1 != converged.size()) {
            res.reason += " (round " + std::to_string(converged[*best].index) + "; the later round " +
                          (reports.back().accepted ? "verified with a higher objective" : "was rejected: " + reports.back().reason) +
                          ")";
        }
        if (!stop.empty()) res.reason += "; " + stop;
    } else if (!converged.empty()) {
        take(converged.back());
        res.replay = std::move(reports.back());
        res.outcome = NlpOutcome::Unverified;
        res.reason = "replay rejected the iterate: " + res.replay->reason;
        if (!stop.empty()) res.reason += "; " + stop;
    } else if (last) {
        take(*last);
        res.replay = replay_nlp(problem, profile, last->spec, last->solution, settings.replay);  // diagnostic
        res.outcome = NlpOutcome::Failed;
        res.reason = stop;
    } else {
        res.spec = spec;
        res.outcome = NlpOutcome::Failed;
        res.reason = stop.empty() ? "no solve" : stop;
        if (!res.rounds.empty()) res.stats = res.rounds.back();
    }

    if (res.outcome == NlpOutcome::Verified) {
        res.trajectory = res.replay->trajectory;
        res.improved = true;
        if (fb) {
            // Selection by replayed objective over the same flight, as the native
            // optimizer: a verified iterate that does not beat the verified
            // fallback does not replace it. A fallback starting before the NLP is
            // compared (and returned) spliced with the NLP trajectory at t0.
            const FallbackComparison c = compare_with_fallback(problem, res.spec, res.replay->trajectory, *fb, settings.replay);
            res.tie_tolerance = c.tie_tolerance;
            res.candidate_objective = c.candidate_objective;
            res.fallback_objective = c.fallback_objective;
            if (c.improved) {
                res.trajectory = c.trajectory;
            } else {
                res.improved = false;
                res.fallback = true;
                res.trajectory = *fb;
                res.reason = "replay accepted, but " + c.reason;
            }
        }
    } else {
        // Never report an unverified iterate: the verified fallback stays the
        // answer, and without one there is no trajectory (never a default one).
        res.fallback = fb != nullptr;
        res.trajectory = fb ? *fb : no_trajectory(res.spec, res.reason);
    }
    res.wall_time = now() - t0;
    return res;
}

}  // namespace strangetide::nlp
