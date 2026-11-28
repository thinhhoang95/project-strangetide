#include "strangetide/nlp/initial_guess.hpp"

#include <algorithm>
#include <cmath>

namespace strangetide::nlp {

TrajectorySample sample_at(const Trajectory& tr, double t) {
    const auto& s = tr.samples;
    if (s.empty()) return {};
    if (t <= s.front().t) return s.front();
    if (t >= s.back().t) return s.back();
    const auto it = std::upper_bound(s.begin(), s.end(), t, [](double v, const TrajectorySample& a) { return v < a.t; });
    const TrajectorySample& b = *it;
    const TrajectorySample& a = *(it - 1);
    if (b.t - a.t < 1e-12) return b;
    const double f = (t - a.t) / (b.t - a.t);
    auto L = [f](double x, double y) { return x + f * (y - x); };
    TrajectorySample r = a;
    r.t = t;
    r.lat_deg = L(a.lat_deg, b.lat_deg);
    r.lon_deg = L(a.lon_deg, b.lon_deg);
    r.h_ell = L(a.h_ell, b.h_ell);
    r.h_msl = L(a.h_msl, b.h_msl);
    r.pressure_altitude = L(a.pressure_altitude, b.pressure_altitude);
    r.qnh_altitude = L(a.qnh_altitude, b.qnh_altitude);
    r.tas = L(a.tas, b.tas);
    r.cas = L(a.cas, b.cas);
    r.ias = L(a.ias, b.ias);
    r.mach = L(a.mach, b.mach);
    r.ground_speed = L(a.ground_speed, b.ground_speed);
    r.gamma_deg = L(a.gamma_deg, b.gamma_deg);
    r.bank_deg = L(a.bank_deg, b.bank_deg);
    r.mass = L(a.mass, b.mass);
    r.fuel_used = L(a.fuel_used, b.fuel_used);
    r.thrust = L(a.thrust, b.thrust);
    r.fuel_flow = L(a.fuel_flow, b.fuel_flow);
    r.flap = L(a.flap, b.flap);
    r.speedbrake = L(a.speedbrake, b.speedbrake);
    r.gear = L(a.gear, b.gear);
    r.load_factor = L(a.load_factor, b.load_factor);
    r.station = L(a.station, b.station);
    r.cross_track = L(a.cross_track, b.cross_track);
    return r;
}

WarmStart guess_from_trajectory(const Problem& P, const ArrivalSpec& spec, const Trajectory& native) {
    WarmStart w;
    w.source = "rollout";
    w.gate_station = spec.gate_station;
    w.t0 = spec.t0;
    double t = spec.t0;
    auto state = [&](double time) {
        const TrajectorySample s = sample_at(native, time);
        return NlpX{s.station, s.h_ell, s.tas, s.mass};
    };
    for (const PhaseSpec& ph : spec.phases) {
        PhaseRecord r;
        r.id = ph.id;
        r.kind = ph.kind;
        r.tau = ph.tau;
        r.t0 = t;
        r.duration = ph.kind == PhaseKind::Transit ? ph.duration_guess : ph.duration_guess;
        r.anchor_label = ph.anchor_label;
        r.anchor_station = ph.anchor_station;
        const int n = ph.intervals();
        for (int i = 0; i <= n; ++i) r.x.push_back(state(t + ph.tau[static_cast<std::size_t>(i)] * r.duration));
        for (int i = 0; i < n; ++i) {
            const double tm = t + 0.5 * (ph.tau[static_cast<std::size_t>(i)] + ph.tau[static_cast<std::size_t>(i) + 1]) *
                                      r.duration;
            r.xm.push_back(state(tm));
            const TrajectorySample s = sample_at(native, tm);
            NlpU u{};
            u[kGammaU] = std::clamp(s.gamma_deg * units::deg, ph.gamma_min, ph.gamma_max);
            // Throttle between the native idle and max-climb thrust at that state.
            StageContext ctx;
            const double frac = ph.config.transit
                                    ? 0.5 * (ph.tau[static_cast<std::size_t>(i)] + ph.tau[static_cast<std::size_t>(i) + 1])
                                    : 0.0;
            const NlpX xs = {s.station, s.h_ell, s.tas, s.mass};
            const StateVector X = full_state(P, tm, xs, u[kGammaU], s.thrust, ph.config.flap_at(frac),
                                             ph.speedbrake ? s.speedbrake : 0.0, ph.config.gear_at(frac));
            prepare_stage(tm, X, P.epoch_unix, P.aircraft, *P.weather, P.model, ctx);
            const double span = std::max(ctx.thrust_max - ctx.thrust_idle, 1.0);
            u[kEta] = std::clamp((s.thrust - ctx.thrust_idle) / span, 0.0, 1.0);
            u[kSb] = ph.speedbrake ? std::clamp(s.speedbrake, 0.0, 1.0) : 0.0;
            r.u.push_back(u);
        }
        r.s_begin = r.x.front()[kS];
        r.s_end = r.x.back()[kS];
        r.lam_x.assign(r.x.size(), NlpX{});
        r.lam_u.assign(r.u.size(), NlpU{});
        r.lam_defect.assign(r.u.size(), NlpX{});
        t += r.duration;
        w.phases.push_back(std::move(r));
    }
    if (!w.phases.empty()) w.phases.front().x.front() = spec.x0;
    for (const MarginRecord& m : native.margins) {
        if (m.soft && m.evaluated) w.soft_slacks[m.id] = {m.slack(), m.unit};
    }
    w.t_end = t;
    return w;
}

}  // namespace strangetide::nlp
