#include "strangetide/simulator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <unordered_map>

#include "strangetide/atmosphere.hpp"
#include "strangetide/geodesy.hpp"

namespace strangetide {

std::string_view to_string(RunStatus status) {
    switch (status) {
        case RunStatus::ReachedGate: return "reached_gate";
        case RunStatus::FuelExhausted: return "fuel_exhausted";
        case RunStatus::TimeLimit: return "time_limit";
        case RunStatus::NoProgress: return "no_progress";
        case RunStatus::InvalidInitialState: return "invalid_initial_state";
    }
    return "?";
}

// ---------------------------------------------------------------------------
// Trajectory helpers

namespace {

double unit_scale(const std::string& unit) {
    if (unit == "kt") return 10.0;
    if (unit == "ft") return 1000.0;
    if (unit == "s") return 60.0;
    if (unit == "kg") return 100.0;
    if (unit == "g") return 0.1;
    if (unit == "deg") return 5.0;
    if (unit == "NM") return 1.0;
    if (unit == "Mach") return 0.01;
    return 1.0;
}

}  // namespace

bool Trajectory::feasible() const {
    if (!reached_gate()) return false;
    return std::all_of(margins.begin(), margins.end(), [](const MarginRecord& m) { return m.satisfied(); });
}

const MarginRecord* Trajectory::worst_margin() const {
    const MarginRecord* worst = nullptr;
    double worst_score = kInf;
    for (const auto& m : margins) {
        if (!m.evaluated) continue;
        const double score = (m.margin + m.tolerance) / unit_scale(m.unit);
        if (score < worst_score) {
            worst_score = score;
            worst = &m;
        }
    }
    return worst;
}

const MarginRecord* Trajectory::margin(std::string_view id) const {
    for (const auto& m : margins) {
        if (m.id == id) return &m;
    }
    return nullptr;
}

const CrossingRecord* Trajectory::crossing(std::string_view fix) const {
    for (const auto& c : crossings) {
        if (c.fix == fix) return &c;
    }
    return nullptr;
}

std::vector<const MarginRecord*> Trajectory::violations() const {
    std::vector<const MarginRecord*> out;
    for (const auto& m : margins) {
        if (!m.satisfied()) out.push_back(&m);
    }
    return out;
}

// ---------------------------------------------------------------------------
// Time formatting

std::string format_utc(double t_unix) {
    const double whole = std::floor(t_unix);
    const auto secs = static_cast<long long>(whole);
    long long days = secs / 86400;
    long long rem = secs % 86400;
    if (rem < 0) {
        rem += 86400;
        --days;
    }
    // Civil from days (Howard Hinnant's algorithm).
    days += 719468;
    const long long era = (days >= 0 ? days : days - 146096) / 146097;
    const long long doe = days - era * 146097;
    const long long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    long long y = yoe + era * 400;
    const long long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const long long mp = (5 * doy + 2) / 153;
    const long long dd = doy - (153 * mp + 2) / 5 + 1;
    const long long mm = mp < 10 ? mp + 3 : mp - 9;
    if (mm <= 2) ++y;
    const double frac = t_unix - whole;
    char buf[64];
    std::snprintf(buf, sizeof buf, "%04lld-%02lld-%02lldT%02lld:%02lld:%06.3fZ", y, mm, dd, rem / 3600, (rem / 60) % 60,
                  static_cast<double>(rem % 60) + frac);
    return buf;
}

double parse_utc(const std::string& s) {
    // Strict "YYYY-MM-DDTHH:MM:SS[.fff]Z".
    const double nan = std::numeric_limits<double>::quiet_NaN();
    auto digits = [&](std::size_t pos, std::size_t n, int& out) {
        if (pos + n > s.size()) return false;
        out = 0;
        for (std::size_t i = pos; i < pos + n; ++i) {
            if (s[i] < '0' || s[i] > '9') return false;
            out = out * 10 + (s[i] - '0');
        }
        return true;
    };
    int y = 0, mo = 0, d = 0, h = 0, mi = 0, isec = 0;
    if (s.size() < 20 || !digits(0, 4, y) || s[4] != '-' || !digits(5, 2, mo) || s[7] != '-' || !digits(8, 2, d) ||
        s[10] != 'T' || !digits(11, 2, h) || s[13] != ':' || !digits(14, 2, mi) || s[16] != ':' ||
        !digits(17, 2, isec) || s.back() != 'Z' || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 ||
        isec > 60) {
        return nan;
    }
    double sec = isec;
    if (s.size() > 20) {
        if (s[19] != '.') return nan;
        double scale = 0.1;
        for (std::size_t i = 20; i + 1 < s.size(); ++i, scale *= 0.1) {
            if (s[i] < '0' || s[i] > '9') return nan;
            sec += (s[i] - '0') * scale;
        }
    }
    // Days from civil.
    const long long yy = y - (mo <= 2 ? 1 : 0);
    const long long era = (yy >= 0 ? yy : yy - 399) / 400;
    const long long yoe = yy - era * 400;
    const long long doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const long long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const long long days = era * 146097 + doe - 719468;
    return static_cast<double>(days) * 86400.0 + h * 3600.0 + mi * 60.0 + sec;
}

// ---------------------------------------------------------------------------
// Initial state

namespace {

double h_ell_for_altitude(const Problem& P, geo::LatLon pos, double altitude, AltitudeDatum datum) {
    const WeatherModel& wx = *P.weather;
    const double lat = pos.lat_deg * units::deg, lon = pos.lon_deg * units::deg;
    WeatherSample s;
    wx.sample(P.epoch_unix, lat, lon, 0.0, s);
    const double n = s.geoid_undulation;
    if (datum == AltitudeDatum::Ellipsoidal) return altitude;
    if (datum == AltitudeDatum::Msl) return altitude + n;
    const double p_target = datum == AltitudeDatum::PressureAltitude
                                ? atmosphere::isa_pressure(altitude)
                                : atmosphere::pressure_at_baro_altitude(altitude, P.qnh);
    double lo = -2000.0, hi = 30000.0;  // geometric MSL heights bracketing the target pressure
    for (int i = 0; i < 80; ++i) {
        const double mid = 0.5 * (lo + hi);
        wx.sample(P.epoch_unix, lat, lon, mid + n, s);
        if (s.ambient.p > p_target) lo = mid; else hi = mid;
    }
    return 0.5 * (lo + hi) + n;
}

}  // namespace

std::optional<StateVector> make_initial_state(const Problem& P, Diagnostics& diags) {
    const InitialState& in = P.initial;
    const AircraftModel& ac = P.aircraft;
    const char* where = "initial_state";
    bool ok = true;
    auto fail = [&](const std::string& code, const std::string& msg) {
        diags.error(code, msg, where);
        ok = false;
    };
    if (!P.weather) {
        fail("initial.weather", "no weather model");
        return std::nullopt;
    }
    if (in.flap_detent < 0 || in.flap_detent >= ac.detent_count()) fail("initial.config", "unknown flap detent");
    if (in.zero_fuel_mass < ac.oew) fail("initial.mass", "zero-fuel mass is below OEW (payload would be negative)");
    if (in.zero_fuel_mass > ac.mzfw) fail("initial.mass", "zero-fuel mass exceeds MZFW");
    if (in.fuel < 0 || in.fuel > ac.max_fuel) fail("initial.fuel", "usable fuel outside [0, max fuel]");
    if (in.zero_fuel_mass + in.fuel > ac.mtow) fail("initial.mass", "mass exceeds MTOW");
    if (std::abs(in.position.lat_deg) > 89.0) fail("initial.polar", "polar initial position unsupported");
    if (!ok) return std::nullopt;

    StateVector x{};
    x[kLat] = in.position.lat_deg * units::deg;
    x[kLon] = in.position.lon_deg * units::deg;
    x[kH] = h_ell_for_altitude(P, in.position, in.altitude, in.altitude_datum);
    x[kFlap] = in.flap_detent;
    x[kGear] = in.gear_down ? 1.0 : 0.0;
    x[kSpoiler] = std::clamp(in.speedbrake, 0.0, 1.0);
    x[kMass] = in.zero_fuel_mass + in.fuel;
    x[kGamma] = in.flight_path_angle;
    x[kBank] = in.bank;

    WeatherSample s;
    P.weather->sample(P.epoch_unix, x[kLat], x[kLon], x[kH], s);
    const auto& amb = s.ambient;
    double tas = 0;
    switch (in.speed_basis) {
        case airdata::SpeedBasis::Mach: tas = airdata::tas_from_mach(in.speed, amb.T); break;
        case airdata::SpeedBasis::CAS: tas = airdata::tas_from_cas(in.speed, amb.p, amb.T); break;
        case airdata::SpeedBasis::IAS:
            tas = airdata::tas_from_cas(ac.cas_from_ias(in.speed, in.flap_detent), amb.p, amb.T);
            break;
        case airdata::SpeedBasis::EAS: tas = airdata::tas_from_eas(in.speed, amb.rho); break;
        case airdata::SpeedBasis::TAS: tas = in.speed; break;
        case airdata::SpeedBasis::GroundSpeed:
            fail("initial.speed_basis", "initial speed must be an air-relative basis");
            return std::nullopt;
    }
    if (!(tas > 10.0)) {
        fail("initial.speed", "initial airspeed must be positive");
        return std::nullopt;
    }
    x[kTas] = tas;

    if (in.heading_deg) {
        x[kPsi] = *in.heading_deg * units::deg;
    } else {
        const PathProjection proj = P.route.project(in.position, 0);
        const double chi = proj.azimuth;
        const double w_right = s.wind[0] * std::cos(chi) - s.wind[1] * std::sin(chi);
        x[kPsi] = chi - std::asin(std::clamp(w_right / tas, -0.9, 0.9));
    }
    if (in.vertical_speed) {
        // Geometric vertical speed = V sin(gamma) + vertical wind.
        const double s_gamma = (*in.vertical_speed - s.wind[2]) / tas;
        if (std::abs(s_gamma) > 0.35) fail("initial.vertical_speed", "initial vertical speed implies |gamma| > 20 deg");
        x[kGamma] = std::asin(std::clamp(s_gamma, -0.35, 0.35));
    }

    // Trim thrust and envelope checks at the initial state.
    StageContext ctx;
    prepare_stage(0.0, x, P.epoch_unix, ac, *P.weather, P.model, ctx);
    const double n = std::cos(x[kGamma]) / std::cos(in.bank);
    if (ctx.n_stall < n) fail("initial.lift", "available lift cannot sustain the initial load factor (below stall speed)");
    const double drag = aero_forces(ctx, ac, n).drag;
    const double trim = drag + ctx.mass * ctx.g * std::sin(ctx.gamma) + ctx.mass * (ctx.a_wind_v - ctx.frame_v);
    if (in.thrust) {
        x[kThrust] = *in.thrust;
        if (*in.thrust > ctx.thrust_max * 1.0001 || *in.thrust < 0) {
            fail("initial.thrust", "initial thrust outside [0, max climb thrust]");
        }
    } else {
        if (trim > ctx.thrust_max * 1.0001) {
            std::ostringstream os;
            os << "impossible initial state: trim thrust " << trim / 1000 << " kN exceeds max climb thrust "
               << ctx.thrust_max / 1000 << " kN";
            fail("initial.trim", os.str());
        }
        if (trim < ctx.thrust_idle) {
            diags.warning("initial.trim_idle", "trim thrust is below idle; starting at idle thrust", where);
        }
        x[kThrust] = std::clamp(trim, ctx.thrust_idle, ctx.thrust_max);
    }
    if (ac.vmo.margin(ctx.air) < 0) fail("initial.envelope", "initial speed exceeds VMO");
    if (ac.mmo.margin(ctx.air) < 0) fail("initial.envelope", "initial Mach exceeds MMO");
    if (in.flap_detent > 0 && ac.vfe_for_position(in.flap_detent).margin(ctx.air) < 0) {
        fail("initial.envelope", "initial speed exceeds VFE for the initial flap detent");
    }
    if (std::abs(in.bank) > ac.bank_max_phys) fail("initial.envelope", "initial bank exceeds the bank limit");
    if (ctx.air.pressure_altitude > ac.max_operating_pressure_altitude) {
        fail("initial.envelope", "initial altitude above the maximum operating altitude");
    }
    if (!ok) return std::nullopt;
    return x;
}

// ---------------------------------------------------------------------------
// Engine

namespace {

constexpr double kKt = units::kt;

struct Motion {
    double target = 0;
    double rate = 0;       // signed units per second
    double next_stop = 0;  // position where the rate changes or the motion ends
    double stop_time = kInf;
    bool moving = false;
};

struct Discrete {
    GuidanceState g;
    int segment_hint = 0;
    double station_guess = std::numeric_limits<double>::quiet_NaN();  // last committed station
    std::size_t next_crossing = 0;
    std::size_t next_speed_constraint = 0;
    bool terminated = false;
    Motion flap, spoiler, gear;
    bool flap_waiting_for_speedbrake = false;
    bool drag_management = false;  // speedbrake extended by descent drag management
    double flap_pending_target = 0;
    std::vector<bool> guard_violated;
    int persistent_speed_leg = -1;  // leg whose restriction set the persisting limit
};

struct Point {
    double t = 0;
    StateVector x{};
    StageContext ctx;
    PathProjection proj;
};

struct FullEval {
    Point pt;
    GuidanceOutput go;
    StageOutputs so;
};

struct MarginSample {
    std::string id;
    std::string kind;
    std::string unit;
    double value = 0;
    double tolerance = 0;
    int leg_index = -1;
};

enum class EventKind { Crossing, Tod, Decel, ClimbCapture, DescentCapture, ConfigGate, DragRequired, DragReleased, Fuel, Guard };

struct EventDef {
    EventKind kind;
    int index = 0;  // crossing index or guard index
};

const char* kGuardNames[] = {"VMO", "MMO", "VFE", "VLE", "VLO_extend", "VLO_retract", "min_speed"};
constexpr int kGuardCount = 7;

double tolerance_for(const std::string& unit) {
    if (unit == "kt") return 0.05;
    if (unit == "Mach") return 1e-4;
    if (unit == "g") return 1e-3;
    if (unit == "deg") return 0.05;
    if (unit == "ft") return 1.0;
    if (unit == "NM") return 1e-4;
    if (unit == "s") return 0.05;
    if (unit == "kg") return 0.1;
    return 1e-6;
}

bool is_procedure(const PlanLeg& leg) {
    return leg.source.rfind("STAR", 0) == 0 || leg.source.rfind("APPTR", 0) == 0 || leg.source.rfind("FINAL", 0) == 0 ||
           leg.source.rfind("SID", 0) == 0;
}

double placard_value(const SpeedPlacard& p, const airdata::AirDataState& air) {
    const double m = p.margin(air);
    return p.basis == airdata::SpeedBasis::Mach ? m : m / kKt;
}

class Engine {
public:
    Engine(const Problem& problem, const ProfileParams& profile, const SimSettings& settings)
        : P_(problem), prof_(profile), S_(settings), ac_(problem.aircraft), route_(problem.route),
          wx_(*problem.weather) {
        if (prof_.config_sequence >= 0 && prof_.config_sequence < static_cast<int>(P_.config_sequences.size())) {
            seq_ = &P_.config_sequences[static_cast<std::size_t>(prof_.config_sequence)];
        }
        const auto& legs = route_.plan().legs;
        gate_leg_ = P_.gate.leg_index >= 0 ? P_.gate.leg_index : static_cast<int>(legs.size()) - 1;
        const RouteCrossing* gc = route_.crossing_for_leg(gate_leg_);
        gate_station_ = gc ? gc->station : route_.length();
        for (const RouteCrossing& c : route_.crossings()) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
            if (leg.speed) speed_constraints_.push_back({c.station, *leg.speed});
            if (c.leg_index == gate_leg_ && P_.gate.speed) speed_constraints_.push_back({c.station, *P_.gate.speed});
        }
        std::stable_sort(speed_constraints_.begin(), speed_constraints_.end(),
                         [](const auto& a, const auto& b) { return a.station < b.station; });
        gin_.aircraft = &ac_;
        gin_.route = &route_;
        gin_.profile = &prof_;
        gin_.sequence = seq_;
        gin_.qnh = P_.qnh;
        gin_.gains = S_.gains;
        d_.guard_violated.assign(kGuardCount, false);
    }

    Trajectory run();

private:
    const Problem& P_;
    const ProfileParams& prof_;
    const SimSettings& S_;
    const AircraftModel& ac_;
    const CompiledRoute& route_;
    const WeatherModel& wx_;
    const ConfigSequence* seq_ = nullptr;
    std::vector<SpeedConstraintAhead> speed_constraints_;
    GuidanceInputs gin_;
    int gate_leg_ = -1;
    double gate_station_ = 0;
    Discrete d_;
    Trajectory tr_;
    std::unordered_map<std::string, std::size_t> margin_index_;
    double last_sample_t_ = -kInf;
    double progress_t_ = 0, progress_s_ = -kInf;
    double h_adaptive_ = 2.0;

    // --- evaluation ---
    void evaluate(Point& pt) const {
        prepare_stage(pt.t, pt.x, P_.epoch_unix, ac_, wx_, P_.model, pt.ctx);
        pt.proj = route_.project({pt.x[kLat] / units::deg, pt.x[kLon] / units::deg}, d_.segment_hint,
                                 d_.station_guess);
    }

    void guidance_inputs() {
        gin_.speed_constraints = std::span<const SpeedConstraintAhead>(speed_constraints_).subspan(
            std::min(d_.next_speed_constraint, speed_constraints_.size()));
    }

    Controls controls(const Point& pt, GuidanceOutput& go) const {
        compute_guidance(pt.ctx, pt.proj, d_.g, gin_, go);
        Controls u = go.controls;
        u.flap_rate = d_.flap.moving ? d_.flap.rate : 0.0;
        u.spoiler_rate = d_.spoiler.moving ? d_.spoiler.rate : 0.0;
        u.gear_rate = d_.gear.moving ? d_.gear.rate : 0.0;
        return u;
    }

    void rhs(double t, const StateVector& x, StateVector& dx) {
        Point pt;
        pt.t = t;
        pt.x = x;
        evaluate(pt);
        GuidanceOutput go;
        const Controls u = controls(pt, go);
        StageOutputs so;
        finish_stage(pt.ctx, u, ac_, so);
        dx = so.xdot;
        ++tr_.rhs_evaluations;
    }

    FullEval full(const Point& pt) {
        FullEval f;
        f.pt = pt;
        const Controls u = controls(pt, f.go);
        finish_stage(pt.ctx, u, ac_, f.so);
        return f;
    }

    // --- integration ---
    StateVector rk4(double t, const StateVector& x, double h) {
        StateVector k1, k2, k3, k4, tmp;
        rhs(t, x, k1);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + 0.5 * h * k1[i];
        rhs(t + 0.5 * h, tmp, k2);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + 0.5 * h * k2[i];
        rhs(t + 0.5 * h, tmp, k3);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + h * k3[i];
        rhs(t + h, tmp, k4);
        StateVector out;
        for (std::size_t i = 0; i < kStateSize; ++i) out[i] = x[i] + h / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        return out;
    }

    StateVector dopri(double t, const StateVector& x, double h, double* err_norm) {
        static constexpr double c2 = 1.0 / 5, c3 = 3.0 / 10, c4 = 4.0 / 5, c5 = 8.0 / 9;
        static constexpr double a21 = 1.0 / 5;
        static constexpr double a31 = 3.0 / 40, a32 = 9.0 / 40;
        static constexpr double a41 = 44.0 / 45, a42 = -56.0 / 15, a43 = 32.0 / 9;
        static constexpr double a51 = 19372.0 / 6561, a52 = -25360.0 / 2187, a53 = 64448.0 / 6561, a54 = -212.0 / 729;
        static constexpr double a61 = 9017.0 / 3168, a62 = -355.0 / 33, a63 = 46732.0 / 5247, a64 = 49.0 / 176,
                                a65 = -5103.0 / 18656;
        static constexpr double b1 = 35.0 / 384, b3 = 500.0 / 1113, b4 = 125.0 / 192, b5 = -2187.0 / 6784,
                                b6 = 11.0 / 84;
        static constexpr double e1 = 71.0 / 57600, e3 = -71.0 / 16695, e4 = 71.0 / 1920, e5 = -17253.0 / 339200,
                                e6 = 22.0 / 525, e7 = -1.0 / 40;
        StateVector k1, k2, k3, k4, k5, k6, k7, tmp, out;
        rhs(t, x, k1);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + h * a21 * k1[i];
        rhs(t + c2 * h, tmp, k2);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + h * (a31 * k1[i] + a32 * k2[i]);
        rhs(t + c3 * h, tmp, k3);
        for (std::size_t i = 0; i < kStateSize; ++i) tmp[i] = x[i] + h * (a41 * k1[i] + a42 * k2[i] + a43 * k3[i]);
        rhs(t + c4 * h, tmp, k4);
        for (std::size_t i = 0; i < kStateSize; ++i) {
            tmp[i] = x[i] + h * (a51 * k1[i] + a52 * k2[i] + a53 * k3[i] + a54 * k4[i]);
        }
        rhs(t + c5 * h, tmp, k5);
        for (std::size_t i = 0; i < kStateSize; ++i) {
            tmp[i] = x[i] + h * (a61 * k1[i] + a62 * k2[i] + a63 * k3[i] + a64 * k4[i] + a65 * k5[i]);
        }
        rhs(t + h, tmp, k6);
        for (std::size_t i = 0; i < kStateSize; ++i) {
            out[i] = x[i] + h * (b1 * k1[i] + b3 * k3[i] + b4 * k4[i] + b5 * k5[i] + b6 * k6[i]);
        }
        if (err_norm) {
            rhs(t + h, out, k7);
            static constexpr double atol[kStateSize] = {1e-10, 1e-10, 1e-3, 1e-4, 1e-7, 1e-7,
                                                        1e-3,  1e-7,  1e-1, 1e-7, 1e-7, 1e-7};
            double sum = 0;
            for (std::size_t i = 0; i < kStateSize; ++i) {
                const double e = h * (e1 * k1[i] + e3 * k3[i] + e4 * k4[i] + e5 * k5[i] + e6 * k6[i] + e7 * k7[i]);
                const double sc = atol[i] + S_.rel_tol * std::max(std::abs(x[i]), std::abs(out[i]));
                sum += (e / sc) * (e / sc);
            }
            *err_norm = std::sqrt(sum / static_cast<double>(kStateSize));
        }
        return out;
    }

    StateVector integrate(double t, const StateVector& x, double h) {
        return S_.integrator == IntegratorKind::RK4 ? rk4(t, x, h) : dopri(t, x, h, nullptr);
    }

    // --- actuators ---
    void start_flap(double pos, double target, double t) {
        Motion& m = d_.flap;
        m.target = target;
        if (std::abs(target - pos) < 1e-12) {
            m = Motion{target, 0, target, kInf, false};
            return;
        }
        if (target > pos) {
            const double k = std::floor(pos + 1e-9);
            const auto ki = static_cast<std::size_t>(k);
            m.next_stop = std::min(k + 1.0, target);
            m.rate = 1.0 / ac_.flaps[ki + 1].extend_time;
        } else {
            const double k = std::ceil(pos - 1e-9);
            const auto ki = static_cast<std::size_t>(k);
            m.next_stop = std::max(k - 1.0, target);
            m.rate = -1.0 / ac_.flaps[ki].retract_time;
        }
        m.moving = true;
        m.stop_time = t + std::abs(m.next_stop - pos) / std::abs(m.rate);
    }

    void start_linear(Motion& m, double pos, double target, double rate_up, double rate_down, double t) {
        m.target = target;
        if (std::abs(target - pos) < 1e-12) {
            m = Motion{target, 0, target, kInf, false};
            return;
        }
        m.rate = target > pos ? rate_up : -rate_down;
        m.next_stop = target;
        m.moving = true;
        m.stop_time = t + std::abs(target - pos) / std::abs(m.rate);
    }

    double next_scheduled_time() const {
        return std::min({d_.flap.moving ? d_.flap.stop_time : kInf, d_.spoiler.moving ? d_.spoiler.stop_time : kInf,
                         d_.gear.moving ? d_.gear.stop_time : kInf});
    }

    // --- margins ---
    void record_margin(const MarginSample& s, double t) {
        auto it = margin_index_.find(s.id);
        if (it == margin_index_.end()) {
            MarginRecord r;
            r.id = s.id;
            r.kind = s.kind;
            r.unit = s.unit;
            r.tolerance = s.tolerance;
            it = margin_index_.emplace(s.id, tr_.margins.size()).first;
            tr_.margins.push_back(std::move(r));
        }
        MarginRecord& r = tr_.margins[it->second];
        if (!r.evaluated || s.value < r.margin) {
            r.margin = s.value;
            r.t = t;
            r.leg_index = s.leg_index;
            const auto& legs = route_.plan().legs;
            r.leg_id = s.leg_index >= 0 && s.leg_index < static_cast<int>(legs.size())
                           ? legs[static_cast<std::size_t>(s.leg_index)].id
                           : std::string();
            r.evaluated = true;
        }
    }

    void add(std::vector<MarginSample>& out, const char* id, const char* kind, const char* unit, double v,
             int leg) const {
        out.push_back({id, kind, unit, v, tolerance_for(unit), leg});
    }

    void continuous_margins(const FullEval& f, std::vector<MarginSample>& out) const {
        out.clear();
        const StageContext& c = f.pt.ctx;
        const airdata::AirDataState& air = c.air;
        const int leg = route_.segments()[static_cast<std::size_t>(f.pt.proj.segment)].leg_index;
        auto speed_unit = [](const SpeedPlacard& p) { return p.basis == airdata::SpeedBasis::Mach ? "Mach" : "kt"; };
        add(out, "envelope.vmo", "placard", speed_unit(ac_.vmo), placard_value(ac_.vmo, air), leg);
        add(out, "envelope.mmo", "placard", "Mach", placard_value(ac_.mmo, air), leg);
        if (c.flap > 1e-9) {
            const SpeedPlacard& vfe = ac_.vfe_for_position(c.flap);
            add(out, "envelope.vfe", "placard", speed_unit(vfe), placard_value(vfe, air), leg);
        }
        if (c.gear > 1e-9) add(out, "envelope.vle", "placard", speed_unit(ac_.vle), placard_value(ac_.vle, air), leg);
        if (d_.gear.moving && d_.gear.rate > 0) {
            add(out, "envelope.vlo_extend", "placard", speed_unit(ac_.vlo_extend), placard_value(ac_.vlo_extend, air), leg);
        }
        if (d_.gear.moving && d_.gear.rate < 0) {
            add(out, "envelope.vlo_retract", "placard", speed_unit(ac_.vlo_retract), placard_value(ac_.vlo_retract, air),
                leg);
        }
        add(out, "envelope.min_speed", "envelope", "kt", (air.cas - min_operating_cas(c, ac_)) / kKt, leg);
        // Lift actually available versus the load the guidance commanded within its authority.
        add(out, "envelope.lift", "envelope", "g",
            c.n_stall - std::clamp(f.so.n_required, ac_.n_cmd_min, ac_.n_cmd_max), leg);
        if (c.flap < 1e-6) {
            add(out, "envelope.buffet", "envelope", "g", c.n_buffet - f.so.n_realized, leg);
            if (d_.g.mode == VerticalMode::Cruise) {
                add(out, "envelope.buffet_reserve", "envelope", "g", c.n_buffet - ac_.maneuver_reserve_g, leg);
            }
        }
        add(out, "envelope.bank", "envelope", "deg", (ac_.bank_max_phys - std::abs(c.bank)) / units::deg, leg);
        {
            const double n_avail = std::min({ac_.n_cmd_max, c.n_stall, c.n_buffet});
            const double cg = std::cos(c.gamma);
            const double lim = n_avail > cg ? std::acos(cg / n_avail) : -1.0 * units::deg;
            add(out, "envelope.bank_available", "envelope", "deg", (lim - std::abs(c.bank)) / units::deg, leg);
        }
        add(out, "envelope.load", "envelope", "g", c.aero.n_struct_max - f.so.n_realized, leg);
        add(out, "envelope.ceiling", "envelope", "ft",
            (ac_.max_operating_pressure_altitude - air.pressure_altitude) / units::ft, leg);
        if (prof_.speed_limit_ias > 0 && atmosphere::baro_altitude(air.p, P_.qnh) < prof_.speed_limit_altitude) {
            add(out, "envelope.speed_limit", "procedure", "kt", (prof_.speed_limit_ias - air.ias) / kKt, leg);
        }
        const RouteSegment& seg = route_.segments()[static_cast<std::size_t>(f.pt.proj.segment)];
        if (d_.g.persistent_speed_limit < 1e100) {
            const bool mach = d_.g.persistent_speed_basis == airdata::SpeedBasis::Mach;
            const double v = airdata::speed_in_basis(air, d_.g.persistent_speed_basis);
            add(out, "procedure.speed_persistence", "speed", mach ? "Mach" : "kt",
                (d_.g.persistent_speed_limit - v) / (mach ? 1.0 : kKt), d_.persistent_speed_leg);
        }
        add(out, "route.corridor", "route", "NM",
            (seg.corridor_half_width - std::abs(f.pt.proj.cross_track)) / units::nm, leg);
        if (c.spoiler > 1e-6) {
            add(out, "config.speedbrake_flap", "configuration", "detent",
                static_cast<double>(ac_.speedbrake_max_flap_detent) - c.flap, leg);
        }
    }

    // Guard (placard) margin used for violation-onset events; +inf when inactive.
    double guard_value(int k, const Point& pt) const {
        const StageContext& c = pt.ctx;
        switch (k) {
            case 0: return ac_.vmo.margin(c.air);
            case 1: return ac_.mmo.margin(c.air);
            case 2: return c.flap > 1e-9 ? ac_.vfe_for_position(c.flap).margin(c.air) : kInf;
            case 3: return c.gear > 1e-9 ? ac_.vle.margin(c.air) : kInf;
            case 4: return d_.gear.moving && d_.gear.rate > 0 ? ac_.vlo_extend.margin(c.air) : kInf;
            case 5: return d_.gear.moving && d_.gear.rate < 0 ? ac_.vlo_retract.margin(c.air) : kInf;
            case 6: return c.air.cas - min_operating_cas(c, ac_);
            default: return kInf;
        }
    }

    // --- floors and modes ---
    struct Floor {
        bool valid = false;
        double value = 0;
        AltitudeDatum datum = AltitudeDatum::Qnh;
        double setting = 101325;
        double margin = kInf;  // aircraft altitude minus floor, m
    };

    Floor active_floor(const Point& pt) const {
        Floor best;
        const auto& legs = route_.plan().legs;
        const auto& cr = route_.crossings();
        auto consider = [&](const AltitudeWindow& w) {
            if (!w.has_lower()) return;
            const double h = altitude_in_datum(pt.ctx, w.datum, w.altimeter_setting);
            const double m = h - w.lower;
            if (!best.valid || m < best.margin) {
                best = Floor{true, w.lower, w.datum, w.altimeter_setting, m};
            }
        };
        for (std::size_t j = d_.next_crossing; j < cr.size(); ++j) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(cr[j].leg_index)];
            if (leg.altitude) consider(*leg.altitude);
            if (cr[j].leg_index == gate_leg_) {
                if (P_.gate.altitude) consider(*P_.gate.altitude);
                break;
            }
        }
        return best;
    }

    double capture_band(const Point& pt, AltitudeDatum datum) const {
        const double vs = std::abs(pt.ctx.v_ground[2] * datum_rate_factor(pt.ctx, datum));
        return vs / S_.gains.k_alt;
    }

    void set_hold(const Floor& f) {
        d_.g.hold_altitude = f.value;
        d_.g.hold_datum = f.datum;
        d_.g.hold_setting = f.setting;
    }

    void enter_descent_or_hold(const Point& pt) {
        const Floor f = active_floor(pt);
        if (f.valid && f.margin <= capture_band(pt, f.datum) + 50.0 * units::ft) {
            set_hold(f);
            if (f.margin < -50.0 * units::ft) {
                // Already below the floor: hold the current altitude rather than climbing back.
                d_.g.hold_altitude = altitude_in_datum(pt.ctx, f.datum, f.setting);
            }
            set_mode(VerticalMode::AltitudeHold, pt, "floor " + std::to_string(std::lround(f.value / units::ft)) + " ft");
        } else {
            set_mode(VerticalMode::Descent, pt, "idle descent");
        }
    }

    void set_mode(VerticalMode m, const Point& pt, const std::string& why) {
        if (d_.g.mode == m) return;
        d_.g.mode = m;
        log(pt, "mode", std::string(to_string(m)) + " (" + why + ")");
        if (m != VerticalMode::Descent && d_.drag_management) release_drag(pt, "level-off");
    }

    // --- descent drag management ("DRAG REQUIRED") ---
    struct DragNeed {
        bool valid = false;
        double required = 0;  // altitude (plus deceleration energy) to lose per ground metre
        double idle = 0;      // clean idle descent gradient at the current speed
    };

    DragNeed drag_need(const Point& pt) const {
        DragNeed need;
        const auto& legs = route_.plan().legs;
        const auto& cr = route_.crossings();
        const AltitudeWindow* w = nullptr;
        std::size_t j = d_.next_crossing;
        for (; j < cr.size(); ++j) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(cr[j].leg_index)];
            if (leg.altitude && leg.altitude->has_upper()) {
                w = &*leg.altitude;
                break;
            }
            if (cr[j].leg_index == gate_leg_) {
                if (P_.gate.altitude && P_.gate.altitude->has_upper()) w = &*P_.gate.altitude;
                break;
            }
        }
        if (!w) return need;
        const StageContext& c = pt.ctx;
        const double dist = cr[j].station - pt.proj.station;
        if (dist < 1000.0) return need;
        // Speed that must be reached by the constraint (restrictions, persistence, 250 kt rule).
        double v_end = c.air.cas;
        for (const auto& sc : speed_constraints_) {
            if (sc.station < pt.proj.station - 1.0 || sc.station > cr[j].station + 1.0 || !sc.window.has_upper()) continue;
            v_end = std::min(v_end, to_cas(c, ac_, sc.window.upper, sc.window.basis));
        }
        if (d_.g.persistent_speed_limit < 1e100) {
            v_end = std::min(v_end, to_cas(c, ac_, d_.g.persistent_speed_limit, d_.g.persistent_speed_basis));
        }
        if (prof_.speed_limit_ias > 0 && w->upper < prof_.speed_limit_altitude) {
            v_end = std::min(v_end, to_cas(c, ac_, prof_.speed_limit_ias, airdata::SpeedBasis::IAS));
        }
        // Below the clean minimum speed the slowdown happens with flaps and gear,
        // whose drag does the work; only the clean part must come from the descent.
        v_end = std::max(v_end, min_operating_cas(c, ac_) + 5.0 * kKt);
        const double v_end_tas = v_end * (1.0 + 0.02 * std::max(0.0, w->upper) / units::ft / 1000.0);
        const double excess = altitude_in_datum(c, w->datum, w->altimeter_setting) - w->upper;
        const double energy = std::max(0.0, (c.V * c.V - v_end_tas * v_end_tas) / (2.0 * c.g));
        need.valid = true;
        need.required = std::max(0.0, excess + energy) / dist;
        StageContext clean = c;
        clean.spoiler = 0.0;
        const double drag = aero_forces(clean, ac_, std::cos(c.gamma)).drag;
        const double sin_idle = (c.thrust_idle - drag) / (c.mass * c.g);
        need.idle = std::max(1e-4, -sin_idle * c.V / std::max(c.air.ground_speed, 30.0));
        return need;
    }

    bool drag_management_eligible() const {
        return prof_.automatic_speedbrake && d_.g.descent_started && d_.g.mode == VerticalMode::Descent &&
               !d_.drag_management && !d_.flap_waiting_for_speedbrake && !d_.spoiler.moving &&
               d_.spoiler.target <= 0.0 && d_.flap.target <= ac_.speedbrake_max_flap_detent;
    }

    void release_drag(const Point& pt, const std::string& why) {
        d_.drag_management = false;
        if (!d_.flap_waiting_for_speedbrake) {
            start_linear(d_.spoiler, pt.x[kSpoiler], 0.0, ac_.speedbrake_extend_rate, ac_.speedbrake_retract_rate, pt.t);
        }
        log(pt, "drag", "speedbrake retract (" + why + ")");
    }

    void log(const Point& pt, const std::string& kind, const std::string& detail) {
        tr_.events.push_back({pt.t, pt.proj.station, kind, detail});
    }

    // --- configuration sequencing ---
    bool step_permitted(const ConfigStep& step, const Point& pt) const {
        const double slack = prof_.placard_margin - 1.0 * kKt;
        switch (step.kind) {
            case ConfigStep::Kind::Flap: {
                const SpeedPlacard& vfe = ac_.flaps[static_cast<std::size_t>(step.detent)].vfe;
                return vfe.margin(pt.ctx.air) >= slack * (vfe.basis == airdata::SpeedBasis::Mach ? 0.0 : 1.0);
            }
            case ConfigStep::Kind::GearDown: return ac_.vlo_extend.margin(pt.ctx.air) >= slack;
            default: return true;
        }
    }

    double gate_value(const Point& pt) const {
        const ConfigStep& step = (*seq_)[d_.g.next_config_step];
        const double slack = prof_.placard_margin - 1.0 * kKt;
        if (step.kind == ConfigStep::Kind::Flap) {
            return ac_.flaps[static_cast<std::size_t>(step.detent)].vfe.margin(pt.ctx.air) - slack;
        }
        return ac_.vlo_extend.margin(pt.ctx.air) - slack;
    }

    bool config_gate_active() const {
        if (!seq_ || !d_.g.decel_started || d_.flap_waiting_for_speedbrake) return false;
        if (d_.g.next_config_step >= seq_->size()) return false;
        const ConfigStep::Kind k = (*seq_)[d_.g.next_config_step].kind;
        return k == ConfigStep::Kind::Flap || k == ConfigStep::Kind::GearDown;
    }

    // Execute pending steps that are permitted now (in order).
    void advance_config(Point& pt) {
        if (!seq_ || !d_.g.decel_started) return;
        while (d_.g.next_config_step < seq_->size() && !d_.flap_waiting_for_speedbrake) {
            const ConfigStep& step = (*seq_)[d_.g.next_config_step];
            if (!step_permitted(step, pt)) return;
            switch (step.kind) {
                case ConfigStep::Kind::Flap: {
                    const double target = step.detent;
                    if (target > ac_.speedbrake_max_flap_detent && (pt.x[kSpoiler] > 1e-9 || d_.spoiler.target > 0)) {
                        // The flap must wait until the speedbrake has physically retracted.
                        start_linear(d_.spoiler, pt.x[kSpoiler], 0.0, ac_.speedbrake_extend_rate,
                                     ac_.speedbrake_retract_rate, pt.t);
                        d_.flap_waiting_for_speedbrake = true;
                        d_.drag_management = false;
                        d_.flap_pending_target = target;
                        log(pt, "config", "speedbrake retract before flap " + ac_.flaps[static_cast<std::size_t>(step.detent)].name);
                        return;
                    }
                    start_flap(pt.x[kFlap], target, pt.t);
                    log(pt, "config", "flap " + ac_.flaps[static_cast<std::size_t>(step.detent)].name + " selected");
                    break;
                }
                case ConfigStep::Kind::GearDown:
                    start_linear(d_.gear, pt.x[kGear], 1.0, 1.0 / ac_.gear_extend_time, 1.0 / ac_.gear_retract_time, pt.t);
                    log(pt, "config", "gear down selected");
                    break;
                case ConfigStep::Kind::SpeedbrakeExtend:
                    if (pt.x[kFlap] <= ac_.speedbrake_max_flap_detent + 1e-9) {
                        start_linear(d_.spoiler, pt.x[kSpoiler], 1.0, ac_.speedbrake_extend_rate,
                                     ac_.speedbrake_retract_rate, pt.t);
                        log(pt, "config", "speedbrake extend selected");
                    } else {
                        log(pt, "config", "speedbrake extend inhibited by flap position");
                    }
                    break;
                case ConfigStep::Kind::SpeedbrakeRetract:
                    start_linear(d_.spoiler, pt.x[kSpoiler], 0.0, ac_.speedbrake_extend_rate,
                                 ac_.speedbrake_retract_rate, pt.t);
                    log(pt, "config", "speedbrake retract selected");
                    break;
            }
            ++d_.g.next_config_step;
        }
    }

    void actuator_arrivals(Point& pt) {
        auto arrive = [&](Motion& m, StateIndex idx, const char* name) {
            if (!m.moving || std::abs(m.stop_time - pt.t) > 1e-9) return false;
            pt.x[idx] = m.next_stop;  // exact detent / stop position
            if (std::abs(m.next_stop - m.target) < 1e-12) {
                m.moving = false;
                m.rate = 0;
                m.stop_time = kInf;
                std::ostringstream os;
                os << name << " at " << m.target;
                log(pt, "actuator", os.str());
            } else if (idx == kFlap) {
                start_flap(m.next_stop, m.target, pt.t);
            }
            return true;
        };
        arrive(d_.flap, kFlap, "flap");
        arrive(d_.gear, kGear, "gear");
        if (arrive(d_.spoiler, kSpoiler, "speedbrake") && d_.flap_waiting_for_speedbrake && pt.x[kSpoiler] < 1e-12) {
            d_.flap_waiting_for_speedbrake = false;
            start_flap(pt.x[kFlap], d_.flap_pending_target, pt.t);
            log(pt, "config", "flap selected after speedbrake retraction");
            ++d_.g.next_config_step;
        }
    }

    // --- events ---
    std::vector<EventDef> active_events() const {
        std::vector<EventDef> ev;
        if (d_.next_crossing < route_.crossings().size()) ev.push_back({EventKind::Crossing, static_cast<int>(d_.next_crossing)});
        if (!d_.g.descent_started && prof_.tod_station < 1e100) ev.push_back({EventKind::Tod, 0});
        if (!d_.g.decel_started && prof_.decel_station < 1e100) ev.push_back({EventKind::Decel, 0});
        if (d_.g.mode == VerticalMode::Climb) ev.push_back({EventKind::ClimbCapture, 0});
        if (d_.g.mode == VerticalMode::Descent) ev.push_back({EventKind::DescentCapture, 0});
        if (config_gate_active()) ev.push_back({EventKind::ConfigGate, 0});
        if (drag_management_eligible()) ev.push_back({EventKind::DragRequired, 0});
        if (d_.drag_management) ev.push_back({EventKind::DragReleased, 0});
        ev.push_back({EventKind::Fuel, 0});
        for (int k = 0; k < kGuardCount; ++k) ev.push_back({EventKind::Guard, k});
        return ev;
    }

    // Event value: the event fires when it moves from < 0 to >= 0.
    double event_value(const EventDef& e, const Point& pt) const {
        switch (e.kind) {
            case EventKind::Crossing:
                return pt.proj.station - route_.crossings()[static_cast<std::size_t>(e.index)].station;
            case EventKind::Tod: return pt.proj.station - prof_.tod_station;
            case EventKind::Decel: return pt.proj.station - prof_.decel_station;
            case EventKind::ClimbCapture:
                return pt.ctx.air.pressure_altitude -
                       (prof_.cruise_pressure_altitude - capture_band(pt, AltitudeDatum::PressureAltitude));
            case EventKind::DescentCapture: {
                const Floor f = active_floor(pt);
                if (!f.valid) return -kInf;
                return capture_band(pt, f.datum) - f.margin;
            }
            case EventKind::ConfigGate: return gate_value(pt);
            case EventKind::DragRequired: {
                const DragNeed need = drag_need(pt);
                return need.valid ? need.required - 1.10 * need.idle : -kInf;
            }
            case EventKind::DragReleased: {
                const DragNeed need = drag_need(pt);
                return need.valid ? 0.95 * need.idle - need.required : 1.0;
            }
            case EventKind::Fuel: return -(pt.x[kMass] - P_.initial.zero_fuel_mass);
            case EventKind::Guard: {
                const double g = guard_value(e.index, pt);
                if (g >= 1e100) return d_.guard_violated[static_cast<std::size_t>(e.index)] ? 1.0 : -1.0;
                return d_.guard_violated[static_cast<std::size_t>(e.index)] ? g : -g;
            }
        }
        return -kInf;
    }

    void fire(const EventDef& e, Point& pt) {
        switch (e.kind) {
            case EventKind::Crossing: on_crossing(static_cast<std::size_t>(e.index), pt); break;
            case EventKind::Tod:
                d_.g.descent_started = true;
                log(pt, "phase", "top of descent");
                enter_descent_or_hold(pt);
                break;
            case EventKind::Decel:
                d_.g.decel_started = true;
                log(pt, "phase", "deceleration onset (" + (seq_ ? describe(*seq_, ac_) : std::string("no sequence")) + ")");
                advance_config(pt);
                break;
            case EventKind::ClimbCapture:
                d_.g.hold_altitude = prof_.cruise_pressure_altitude;
                d_.g.hold_datum = AltitudeDatum::PressureAltitude;
                d_.g.hold_setting = phys::p0;
                set_mode(VerticalMode::Cruise, pt, "cruise level capture");
                break;
            case EventKind::DescentCapture: {
                const Floor f = active_floor(pt);
                if (f.valid) set_hold(f);
                set_mode(VerticalMode::AltitudeHold, pt, "altitude capture");
                break;
            }
            case EventKind::ConfigGate: advance_config(pt); break;
            case EventKind::DragRequired: {
                const DragNeed need = drag_need(pt);
                d_.drag_management = true;
                start_linear(d_.spoiler, pt.x[kSpoiler], 1.0, ac_.speedbrake_extend_rate, ac_.speedbrake_retract_rate,
                             pt.t);
                std::ostringstream os;
                os.precision(3);
                os << "DRAG REQUIRED: speedbrake extend (needs " << need.required * 6076.12 << " ft/NM, idle "
                   << need.idle * 6076.12 << " ft/NM)";
                log(pt, "drag", os.str());
                break;
            }
            case EventKind::DragReleased: release_drag(pt, "path regained"); break;
            case EventKind::Fuel:
                tr_.status = RunStatus::FuelExhausted;
                tr_.status_detail = "usable fuel exhausted";
                d_.terminated = true;
                log(pt, "terminate", "fuel exhausted");
                break;
            case EventKind::Guard: {
                const auto k = static_cast<std::size_t>(e.index);
                d_.guard_violated[k] = !d_.guard_violated[k];
                log(pt, "guard", std::string(kGuardNames[k]) + (d_.guard_violated[k] ? " exceeded" : " restored"));
                break;
            }
        }
    }

    void on_crossing(std::size_t j, Point& pt) {
        const RouteCrossing& c = route_.crossings()[j];
        const PlanLeg& leg = route_.plan().legs[static_cast<std::size_t>(c.leg_index)];
        const StageContext& ctx = pt.ctx;
        CrossingRecord r;
        r.leg_index = c.leg_index;
        r.fix = c.fix_ident;
        r.leg_id = c.leg_id;
        r.t = pt.t;
        r.station = pt.proj.station;
        r.pressure_altitude = ctx.air.pressure_altitude;
        r.qnh_altitude = atmosphere::baro_altitude(ctx.air.p, P_.qnh);
        r.h_msl = ctx.air.h_msl;
        r.ias = ctx.air.ias;
        r.cas = ctx.air.cas;
        r.mach = ctx.air.mach;
        r.ground_speed = ctx.air.ground_speed;
        r.mass = pt.x[kMass];
        r.flap = pt.x[kFlap];
        r.gear = pt.x[kGear];
        r.kind = c.kind;
        tr_.crossings.push_back(r);
        log(pt, "crossing", c.fix_ident + " (" + c.leg_id + ")");

        auto altitude_margin = [&](const AltitudeWindow& w, const std::string& id) {
            const double h = altitude_in_datum(ctx, w.datum, w.altimeter_setting);
            const double m = std::min(w.has_lower() ? h - w.lower : kInf, w.has_upper() ? w.upper - h : kInf);
            record_margin({id, "altitude", "ft", m / units::ft, tolerance_for("ft"), c.leg_index}, pt.t);
        };
        auto speed_margin = [&](const SpeedWindow& w, const std::string& id) {
            const double v = airdata::speed_in_basis(ctx.air, w.basis);
            const double scale = w.basis == airdata::SpeedBasis::Mach ? 1.0 : kKt;
            const double m = std::min(w.has_lower() ? v - w.lower : kInf, w.has_upper() ? w.upper - v : kInf) / scale;
            const char* unit = w.basis == airdata::SpeedBasis::Mach ? "Mach" : "kt";
            record_margin({id, "speed", unit, m, tolerance_for(unit), c.leg_index}, pt.t);
        };
        if (leg.altitude) altitude_margin(*leg.altitude, "alt." + leg.id);
        if (leg.speed) speed_margin(*leg.speed, "speed." + leg.id);
        // Cumulative persistence: a procedure maximum speed stays in force afterwards.
        if (prof_.persist_procedure_speed_limits && leg.speed && leg.speed->has_upper() && is_procedure(leg)) {
            const double cur = d_.g.persistent_speed_limit < 1e100
                                   ? to_cas(ctx, ac_, d_.g.persistent_speed_limit, d_.g.persistent_speed_basis)
                                   : kInf;
            if (to_cas(ctx, ac_, leg.speed->upper, leg.speed->basis) < cur) {
                d_.g.persistent_speed_limit = leg.speed->upper;
                d_.g.persistent_speed_basis = leg.speed->basis;
                d_.persistent_speed_leg = c.leg_index;
            }
        }
        if (leg.rta) {
            const double m = std::min(leg.rta->has_earliest() ? pt.t - leg.rta->earliest : kInf,
                                      leg.rta->has_latest() ? leg.rta->latest - pt.t : kInf);
            record_margin({"rta." + leg.id, "time", "s", m, tolerance_for("s"), c.leg_index}, pt.t);
        }

        d_.next_crossing = j + 1;
        while (d_.next_speed_constraint < speed_constraints_.size() &&
               speed_constraints_[d_.next_speed_constraint].station <= c.station + 1e-6) {
            ++d_.next_speed_constraint;
        }
        guidance_inputs();

        if (c.leg_index == gate_leg_) {
            const GateSpec& g = P_.gate;
            if (g.altitude) altitude_margin(*g.altitude, "gate.altitude");
            if (g.speed) speed_margin(*g.speed, "gate.speed");
            if (g.min_flap_detent >= 0) {
                double m = pt.x[kFlap] - g.min_flap_detent;
                if (d_.flap.moving) m = std::min(m, -1e-3);  // must have arrived
                record_margin({"gate.flap", "configuration", "detent", m, 1e-9, c.leg_index}, pt.t);
            }
            if (g.gear_down) record_margin({"gate.gear", "configuration", "fraction", pt.x[kGear] - 1.0, 1e-9, c.leg_index}, pt.t);
            if (g.speedbrake_retracted) {
                record_margin({"gate.speedbrake", "configuration", "fraction", -pt.x[kSpoiler], 1e-9, c.leg_index}, pt.t);
            }
            d_.terminated = true;
            tr_.status = RunStatus::ReachedGate;
            log(pt, "terminate", "gate " + c.fix_ident);
            return;
        }

        // Floors may have changed: leave a hold whose constraint is now behind us.
        if (d_.g.descent_started && d_.g.mode == VerticalMode::AltitudeHold) {
            const Floor f = active_floor(pt);
            const double h = altitude_in_datum(ctx, d_.g.hold_datum, d_.g.hold_setting);
            if (!f.valid || f.margin > capture_band(pt, f.datum) + 100.0 * units::ft) {
                set_mode(VerticalMode::Descent, pt, "constraint passed");
            } else if (f.valid) {
                set_hold(f);
                if (f.margin < 0) d_.g.hold_altitude = h;  // never climb back to a floor in descent
            }
        }
    }

    void sample(const FullEval& f) {
        if (!S_.record_samples) return;
        const StageContext& c = f.pt.ctx;
        TrajectorySample s;
        s.t = f.pt.t;
        s.lat_deg = f.pt.x[kLat] / units::deg;
        s.lon_deg = geo::wrap180(f.pt.x[kLon] / units::deg);
        s.h_ell = f.pt.x[kH];
        s.h_msl = c.air.h_msl;
        s.pressure_altitude = c.air.pressure_altitude;
        s.qnh_altitude = atmosphere::baro_altitude(c.air.p, P_.qnh);
        s.tas = c.air.tas;
        s.cas = c.air.cas;
        s.ias = c.air.ias;
        s.mach = c.air.mach;
        s.ground_speed = c.air.ground_speed;
        s.track_deg = geo::wrap360(c.track / units::deg);
        s.heading_deg = geo::wrap360(c.psi / units::deg);
        s.gamma_deg = c.gamma / units::deg;
        s.bank_deg = c.bank / units::deg;
        s.mass = c.mass;
        s.fuel_used = tr_.mass_start - c.mass;
        s.thrust = c.thrust;
        s.fuel_flow = f.so.fuel_flow;
        s.flap = c.flap;
        s.speedbrake = c.spoiler;
        s.gear = c.gear;
        s.load_factor = f.so.n_realized;
        s.station = f.pt.proj.station;
        s.cross_track = f.pt.proj.cross_track;
        s.mode = d_.g.mode;
        tr_.samples.push_back(s);
        last_sample_t_ = f.pt.t;
    }

    void accept(const FullEval& f, bool force_sample) {
        std::vector<MarginSample> ms;
        continuous_margins(f, ms);
        for (const auto& m : ms) record_margin(m, f.pt.t);
        if (f.pt.ctx.out_of_domain && !tr_.diagnostics.contains("model.table_domain")) {
            tr_.diagnostics.warning("model.table_domain", "an engine or aero table was evaluated outside its domain",
                                    "t=" + std::to_string(f.pt.t));
        }
        if (force_sample || f.pt.t >= last_sample_t_ + S_.sample_interval - 1e-9) sample(f);
    }

    // Interior extremum search between two accepted points (replay mode).
    void extremum_search(const Point& a, const Point& b) {
        const double h = b.t - a.t;
        if (h <= 1e-6) return;
        auto at = [&](double tau) {
            Point p;
            p.t = a.t + tau;
            p.x = integrate(a.t, a.x, tau);
            evaluate(p);
            return full(p);
        };
        std::vector<MarginSample> m0, mm, m1;
        continuous_margins(full(a), m0);
        const FullEval mid = at(0.5 * h);
        continuous_margins(mid, mm);
        continuous_margins(full(b), m1);
        for (const auto& s0 : m0) {
            auto find = [&](const std::vector<MarginSample>& v) -> const MarginSample* {
                for (const auto& s : v) {
                    if (s.id == s0.id) return &s;
                }
                return nullptr;
            };
            const MarginSample* sm = find(mm);
            const MarginSample* s1 = find(m1);
            if (!sm || !s1) continue;
            record_margin(*sm, mid.pt.t);
            const double qa = 2.0 * (s0.value - 2.0 * sm->value + s1->value) / (h * h);
            const double qb = (4.0 * sm->value - 3.0 * s0.value - s1->value) / h;
            if (qa <= 0) continue;
            const double tau = -qb / (2.0 * qa);
            if (tau <= 0.0 || tau >= h) continue;
            const double predicted = s0.value + qb * tau + qa * tau * tau;
            const double sampled_min = std::min({s0.value, sm->value, s1->value});
            const auto it = margin_index_.find(s0.id);
            const double running = it == margin_index_.end() ? kInf : tr_.margins[it->second].margin;
            if (predicted < sampled_min - 0.1 * s0.tolerance && predicted < running + s0.tolerance) {
                std::vector<MarginSample> mx;
                const FullEval fx = at(tau);
                continuous_margins(fx, mx);
                if (const MarginSample* sx = find(mx)) record_margin(*sx, fx.pt.t);
            }
        }
    }

    // Localize the root of event e on (0, h] from point a: Illinois method.
    Point localize(const EventDef& e, const Point& a, double va, const Point& b, double vb) {
        double ta = 0, tb = b.t - a.t;
        Point pb = b;
        int side = 0;
        for (int it = 0; it < 60 && (tb - ta) > S_.event_time_tolerance; ++it) {
            double tc = tb - vb * (tb - ta) / (vb - va);
            if (!(tc > ta) || !(tc < tb) || !std::isfinite(tc)) tc = 0.5 * (ta + tb);
            Point pc;
            pc.t = a.t + tc;
            pc.x = integrate(a.t, a.x, tc);
            evaluate(pc);
            const double vc = event_value(e, pc);
            if (vc >= 0) {
                tb = tc;
                vb = vc;
                pb = pc;
                if (side == -1) va *= 0.5;
                side = -1;
            } else {
                ta = tc;
                va = vc;
                if (side == +1) vb *= 0.5;
                side = +1;
            }
        }
        ++tr_.event_localizations;
        return pb;
    }

    int event_priority(EventKind k) const {
        switch (k) {
            case EventKind::Crossing: return 0;
            case EventKind::Tod: return 1;
            case EventKind::Decel: return 2;
            case EventKind::ClimbCapture: return 3;
            case EventKind::DescentCapture: return 4;
            case EventKind::ConfigGate: return 5;
            case EventKind::Guard: return 6;
            case EventKind::DragRequired: return 6;
            case EventKind::DragReleased: return 6;
            case EventKind::Fuel: return 7;
        }
        return 9;
    }
};

Trajectory Engine::run() {
    const auto wall0 = std::chrono::steady_clock::now();
    tr_.epoch_unix = P_.epoch_unix;
    tr_.integrator = S_.integrator == IntegratorKind::RK4 ? "RK4 (event-aligned)" : "Dormand-Prince 5(4) adaptive";
    tr_.model_version = ac_.id + "@" + ac_.version;
    tr_.weather_version = wx_.version();

    const auto x0 = make_initial_state(P_, tr_.diagnostics);
    if (!x0) {
        tr_.status = RunStatus::InvalidInitialState;
        tr_.status_detail = tr_.diagnostics.first_error() ? tr_.diagnostics.first_error()->message : "invalid";
        return tr_;
    }
    if (prof_.config_sequence >= 0 && !seq_ && !P_.config_sequences.empty()) {
        tr_.diagnostics.error("profile.sequence", "configuration sequence index out of range", "profile");
    }
    Point cur;
    cur.t = 0;
    cur.x = *x0;
    tr_.mass_start = cur.x[kMass];
    evaluate(cur);
    d_.segment_hint = cur.proj.segment;
    d_.station_guess = cur.proj.station;
    evaluate(cur);

    // Initial discrete state.
    d_.flap = Motion{cur.x[kFlap], 0, cur.x[kFlap], kInf, false};
    d_.gear = Motion{cur.x[kGear], 0, cur.x[kGear], kInf, false};
    d_.spoiler = Motion{cur.x[kSpoiler], 0, cur.x[kSpoiler], kInf, false};
    const auto& crossings = route_.crossings();
    while (d_.next_crossing < crossings.size() && crossings[d_.next_crossing].station < cur.proj.station - 1.0) {
        log(cur, "crossing", crossings[d_.next_crossing].fix_ident + " behind initial position (not evaluated)");
        ++d_.next_crossing;
    }
    while (d_.next_speed_constraint < speed_constraints_.size() &&
           speed_constraints_[d_.next_speed_constraint].station < cur.proj.station - 1.0) {
        ++d_.next_speed_constraint;
    }
    guidance_inputs();
    log(cur, "start", format_utc(P_.epoch_unix));
    if (cur.proj.station >= prof_.tod_station) {
        d_.g.descent_started = true;
        d_.g.mode = VerticalMode::Cruise;  // forces a logged transition below
        enter_descent_or_hold(cur);
    } else if (cur.ctx.air.pressure_altitude < prof_.cruise_pressure_altitude - 200 * units::ft) {
        d_.g.mode = VerticalMode::Climb;
    } else {
        d_.g.mode = VerticalMode::Cruise;
        d_.g.hold_altitude = prof_.cruise_pressure_altitude;
        d_.g.hold_datum = AltitudeDatum::PressureAltitude;
        d_.g.hold_setting = phys::p0;
    }
    if (cur.proj.station >= prof_.decel_station) {
        d_.g.decel_started = true;
        advance_config(cur);
    }
    {
        const FullEval f0 = full(cur);
        std::vector<MarginSample> ms;
        continuous_margins(f0, ms);
        for (int k = 0; k < kGuardCount; ++k) d_.guard_violated[static_cast<std::size_t>(k)] = guard_value(k, cur) < 0;
        accept(f0, true);
    }
    // A crossing exactly at the start position is evaluated now.
    if (d_.next_crossing < crossings.size() && std::abs(crossings[d_.next_crossing].station - cur.proj.station) <= 1.0) {
        on_crossing(d_.next_crossing, cur);
    }
    progress_t_ = 0;
    progress_s_ = cur.proj.station;

    while (!d_.terminated) {
        if (cur.t >= S_.max_duration) {
            tr_.status = RunStatus::TimeLimit;
            tr_.status_detail = "maximum duration reached before the gate";
            log(cur, "terminate", "time limit");
            break;
        }
        // Step size.
        double h = S_.integrator == IntegratorKind::RK4
                       ? (d_.g.descent_started || d_.g.decel_started ? S_.step_terminal : S_.step_enroute)
                       : h_adaptive_;
        h = std::min(h, S_.max_duration - cur.t);
        const double t_sched = next_scheduled_time();
        bool scheduled = false;
        if (t_sched - cur.t <= h) {
            h = t_sched - cur.t;
            scheduled = true;
        }

        Point nxt;
        if (S_.integrator == IntegratorKind::RK4) {
            nxt.x = rk4(cur.t, cur.x, h);
        } else {
            for (;;) {
                double err = 0;
                nxt.x = dopri(cur.t, cur.x, h, &err);
                const double factor = err > 0 ? std::clamp(0.9 * std::pow(err, -0.2), 0.2, 5.0) : 5.0;
                if (err <= 1.0) {
                    h_adaptive_ = std::min(h * factor, S_.max_step);
                    break;
                }
                h *= std::max(factor, 0.2);
                scheduled = false;
                if (h < 1e-6) break;
            }
        }
        nxt.t = cur.t + h;
        evaluate(nxt);

        // State events.
        const std::vector<EventDef> events = active_events();
        std::vector<double> v0(events.size());
        for (std::size_t i = 0; i < events.size(); ++i) v0[i] = event_value(events[i], cur);
        std::vector<std::size_t> crossed;
        for (std::size_t i = 0; i < events.size(); ++i) {
            if (v0[i] < 0 && event_value(events[i], nxt) >= 0) crossed.push_back(i);
        }
        if (!crossed.empty()) {
            Point best = nxt;
            for (std::size_t i : crossed) {
                const Point p = localize(events[i], cur, v0[i], nxt, event_value(events[i], nxt));
                if (p.t < best.t) best = p;
            }
            if (best.t < nxt.t - 1e-12) scheduled = false;
            nxt = best;
        }

        // Accept the step.
        if (S_.verify_extrema) extremum_search(cur, nxt);
        ++tr_.steps;
        cur = nxt;
        d_.segment_hint = cur.proj.segment;
        d_.station_guess = cur.proj.station;

        // Fire everything that happened at this time, in priority order.
        bool any_event = scheduled;
        if (scheduled) actuator_arrivals(cur);
        std::vector<std::pair<int, EventDef>> fired;
        for (std::size_t i = 0; i < events.size(); ++i) {
            if (v0[i] < 0 && event_value(events[i], cur) >= 0) fired.push_back({event_priority(events[i].kind), events[i]});
        }
        std::stable_sort(fired.begin(), fired.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        for (const auto& fe : fired) {
            if (d_.terminated) break;
            // Re-check: an earlier event in this batch may have changed the discrete state.
            if (fe.second.kind == EventKind::Crossing &&
                static_cast<std::size_t>(fe.second.index) != d_.next_crossing) {
                continue;
            }
            fire(fe.second, cur);
            any_event = true;
        }
        // Further crossings at the same station (zero-length legs) and newly permitted steps.
        while (!d_.terminated && d_.next_crossing < crossings.size() &&
               crossings[d_.next_crossing].station <= cur.proj.station) {
            on_crossing(d_.next_crossing, cur);
        }
        if (!d_.terminated && config_gate_active()) advance_config(cur);
        if (!d_.terminated && any_event) {
            // Drag management decided at a discrete change (TOD, a new next constraint).
            if (d_.drag_management && event_value({EventKind::DragReleased, 0}, cur) >= 0) {
                release_drag(cur, "path regained");
            } else if (drag_management_eligible() && event_value({EventKind::DragRequired, 0}, cur) >= 0) {
                fire({EventKind::DragRequired, 0}, cur);
            }
        }
        if (any_event) {
            d_.segment_hint = cur.proj.segment;
            d_.station_guess = cur.proj.station;
            evaluate(cur);
        }
        accept(full(cur), any_event);

        // Progress watchdog.
        if (cur.proj.station > progress_s_ + 100.0) {
            progress_s_ = cur.proj.station;
            progress_t_ = cur.t;
        } else if (cur.t - progress_t_ > 900.0 && !d_.terminated) {
            tr_.status = RunStatus::NoProgress;
            tr_.status_detail = "no along-route progress for 15 min";
            log(cur, "terminate", "no progress");
            break;
        }
    }

    // Endpoint accounting.
    tr_.t_end = cur.t;
    tr_.mass_end = cur.x[kMass];
    tr_.fuel_used = tr_.mass_start - tr_.mass_end;
    tr_.objective = tr_.fuel_used + P_.time_cost * tr_.t_end;
    const double fuel_left = tr_.mass_end - P_.initial.zero_fuel_mass;
    record_margin({"fuel.reserve", "fuel", "kg",
                   fuel_left - P_.reserve.burn_gate_to_landing - P_.reserve.final_reserve, 0.1, gate_leg_},
                  cur.t);
    record_margin({"mass.landing", "mass", "kg", ac_.mlw - (tr_.mass_end - P_.reserve.burn_gate_to_landing), 0.1,
                   gate_leg_},
                  cur.t);
    if (tr_.status != RunStatus::ReachedGate) {
        record_margin({"gate.reached", "termination", "state", -1.0, 0.0, gate_leg_}, cur.t);
    }
    tr_.wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    return tr_;
}

}  // namespace

Trajectory simulate(const Problem& problem, const ProfileParams& profile, const SimSettings& settings) {
    Engine engine(problem, profile, settings);
    return engine.run();
}

ReplayReport replay(const Problem& problem, const ProfileParams& profile, const Trajectory& candidate,
                    const ReplayTolerances& tol) {
    SimSettings s;
    s.integrator = IntegratorKind::DormandPrince45;
    s.rel_tol = 1e-9;
    s.max_step = 5.0;
    s.verify_extrema = true;
    s.sample_interval = 10.0;
    ReplayReport rep;
    rep.replay = simulate(problem, profile, s);
    for (const CrossingRecord& c : candidate.crossings) {
        for (const CrossingRecord& r : rep.replay.crossings) {
            if (r.leg_index == c.leg_index && r.fix == c.fix) {
                rep.max_crossing_time_error = std::max(rep.max_crossing_time_error, std::abs(r.t - c.t));
                break;
            }
        }
    }
    rep.fuel_error = std::abs(rep.replay.fuel_used - candidate.fuel_used);
    const double fuel_tol = std::max(tol.fuel_absolute, tol.fuel_fraction * candidate.fuel_used);
    if (!rep.replay.reached_gate()) {
        rep.reason = "replay did not reach the gate: " + rep.replay.status_detail;
    } else if (!rep.replay.feasible()) {
        const auto v = rep.replay.violations();
        rep.reason = "replay found " + std::to_string(v.size()) + " violated constraint(s), first " +
                     (v.empty() ? std::string() : v.front()->id);
    } else if (rep.replay.crossings.size() != candidate.crossings.size()) {
        rep.reason = "replay crossed a different set of fixes";
    } else if (rep.max_crossing_time_error > tol.crossing_time) {
        rep.reason = "crossing-time disagreement exceeds tolerance";
    } else if (rep.fuel_error > fuel_tol) {
        rep.reason = "fuel disagreement exceeds tolerance";
    } else {
        rep.accepted = true;
        rep.reason = "accepted";
    }
    return rep;
}

}  // namespace strangetide
