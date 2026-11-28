#include "strangetide/simulator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string_view>
#include <map>
#include <memory>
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
        case RunStatus::IntegrationFailure: return "integration_failure";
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

bool Trajectory::all_met() const {
    if (!reached_gate()) return false;
    return std::all_of(margins.begin(), margins.end(), [](const MarginRecord& m) { return m.met(); });
}

const MarginRecord* Trajectory::worst_margin() const {
    const MarginRecord* worst = nullptr;
    double worst_score = kInf;
    for (const auto& m : margins) {
        if (!m.evaluated || m.informational) continue;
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
    const double t0 = P.epoch_unix + P.initial.elapsed;  // the initial state's own time
    wx.sample(t0, lat, lon, 0.0, s);
    const double n = s.geoid_undulation;
    if (datum == AltitudeDatum::Ellipsoidal) return altitude;
    if (datum == AltitudeDatum::Msl) return altitude + n;
    const double p_target = datum == AltitudeDatum::PressureAltitude
                                ? atmosphere::isa_pressure(altitude)
                                : atmosphere::pressure_at_baro_altitude(altitude, P.qnh);
    double lo = -2000.0, hi = 30000.0;  // geometric MSL heights bracketing the target pressure
    for (int i = 0; i < 80; ++i) {
        const double mid = 0.5 * (lo + hi);
        wx.sample(t0, lat, lon, mid + n, s);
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
    P.weather->sample(P.epoch_unix + P.initial.elapsed, x[kLat], x[kLon], x[kH], s);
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
        const PathProjection proj = P.route.nearest(in.position);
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
    prepare_stage(P.initial.elapsed, x, P.epoch_unix, ac, *P.weather, P.model, ctx);
    // The same load balance as the dynamics (wind and frame terms included).
    const double n = required_load_factor(ctx, 0.0);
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
    // Projection seed for later stages: station_guess + (t - station_guess_t) * station_rate.
    double station_guess_t = 0;
    double station_rate = 0;  // m/s along the path (0: no extrapolation)
    std::size_t next_crossing = 0;
    std::size_t next_speed_constraint = 0;
    bool terminated = false;
    Motion flap, spoiler, gear;
    bool flap_waiting_for_speedbrake = false;
    bool drag_management = false;  // speedbrake extended by descent drag management
    bool climb_ceiling_hold = false;  // level at an "at or below" restriction during the climb
    bool holding_level = false;       // in an HM/HF/timed hold: level at the entry altitude
    double flap_pending_target = 0;
    std::vector<bool> guard_violated;
    // VNAV PATH (path mode): the vertical path in force, the update before the TOD
    // done, and level below the path waiting for the intercept.
    std::shared_ptr<const VerticalPath> path;
    bool path_refreshed = false;
    bool path_below = false;
    bool path_converging = false;  // since a capture, until within 50 ft (not a tracking deviation)
    double path_converging_until = 0;  // ... or until this time at the latest
    bool path_left = false;            // tracking was lost once (PathDeviation): later captures are not transients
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

// One sampled margin. The strings are views: literals, ids owned by the engine
// (shared by its snapshot copies), or a temporary that outlives the
// record_margin call it is passed to. No allocation per step.
struct MarginSample {
    std::string_view id;
    std::string_view kind;
    std::string_view unit;
    double value = 0;
    double tolerance = 0;
    int leg_index = -1;
};

// Heterogeneous (string_view) lookup in the margin index.
struct StringViewHash {
    using is_transparent = void;
    std::size_t operator()(std::string_view s) const noexcept { return std::hash<std::string_view>{}(s); }
};

enum class EventKind { Crossing, Tod, Decel, ClimbCapture, DescentCapture, ConfigGate, DragRequired, DragReleased, Fuel, Guard,
                       PathUpdate, PathCapture, PathDeviation };

// VNAV PATH constants.
constexpr double kPathRefreshDistance = 20 * units::nm;  // the path is rebuilt this far before the TOD
constexpr double kPathEngageBand = 200 * units::ft;      // within it the path is flown at once
constexpr double kPathExitBand = 500 * units::ft;        // beyond it, path tracking hands over to a capture
constexpr double kTodLeadBound = 5 * units::nm;          // the pitch-over never leads the TOD by more

struct EventDef {
    EventKind kind;
    int index = 0;  // crossing index or guard index
};

const char* kGuardNames[] = {"VMO", "MMO", "VFE", "VLE", "VLO_extend", "VLO_retract", "min_speed"};
constexpr int kGuardCount = 7;

// The active events of a step, without heap allocation (at most kMaxEvents:
// crossing, TOD, deceleration, captures, configuration gate, drag, fuel, the
// guards and the path events).
constexpr std::size_t kMaxEvents = 32;
struct EventList {
    std::array<EventDef, kMaxEvents> v{};
    std::size_t n = 0;
    void push_back(const EventDef& e) {
        if (n < kMaxEvents) v[n++] = e;
    }
    [[nodiscard]] const EventDef* begin() const { return v.data(); }
    [[nodiscard]] const EventDef* end() const { return v.data() + n; }
    [[nodiscard]] std::size_t size() const { return n; }
    const EventDef& operator[](std::size_t i) const { return v[i]; }
};

double tolerance_for(std::string_view unit) {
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
        {
            auto ids = std::make_shared<std::vector<std::string>>();
            ids->reserve(legs.size());
            for (const PlanLeg& l : legs) ids->push_back("procedure.speed_persistence." + l.id);
            persistence_ids_ = std::move(ids);
        }
        gate_leg_ = P_.gate.leg_index >= 0 ? P_.gate.leg_index : static_cast<int>(legs.size()) - 1;
        const RouteCrossing* gc = route_.crossing_for_leg(gate_leg_);
        gate_station_ = gc ? gc->station : route_.length();
        for (const RouteCrossing& c : route_.crossings()) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(c.leg_index)];
            for (const SpeedWindow* w : speed_windows(leg)) speed_constraints_.push_back({c.station, *w});
            if (c.leg_index == gate_leg_ && P_.gate.speed) speed_constraints_.push_back({c.station, *P_.gate.speed});
        }
        // Segment speed limits (holds) are planned like a restriction at their first segment.
        const auto& segs = route_.segments();
        for (std::size_t i = 0; i < segs.size(); ++i) {
            if (segs[i].speed_limit_ias < 1e100 && (i == 0 || segs[i - 1].speed_limit_ias >= 1e100)) {
                SpeedWindow w;
                w.upper = segs[i].speed_limit_ias;
                w.basis = airdata::SpeedBasis::IAS;
                w.published = "maximum holding speed";
                speed_constraints_.push_back({segs[i].s_start, w});
            }
        }
        std::stable_sort(speed_constraints_.begin(), speed_constraints_.end(),
                         [](const auto& a, const auto& b) { return a.station < b.station; });
        // Altitude-terminated legs (CA/FA/VA): where the altitude is reached is
        // tracked along the route and compared with the compiled termination.
        const auto& cr = route_.crossings();
        for (std::size_t j = 0; j < cr.size(); ++j) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(cr[j].leg_index)];
            if (cr[j].kind == CrossingKind::HoldPassage || !has_altitude_termination(leg.type)) continue;
            const AltitudeWindow* w = termination_window(leg);
            if (!w) continue;
            Termination t;
            t.crossing = j;
            t.leg = cr[j].leg_index;
            t.s_start = route_.leg_start_station(cr[j].leg_index);
            t.window = *w;
            terms_.push_back(t);
        }
        gin_.aircraft = &ac_;
        gin_.route = &route_;
        gin_.profile = &prof_;
        gin_.sequence = seq_;
        gin_.qnh = P_.qnh;
        gin_.gains = S_.gains;
        d_.guard_violated.assign(kGuardCount, false);
    }

    Trajectory run();

    // Prefix reuse (RolloutCache): a copy of an engine at a committed step can
    // continue under another schedule that shares the prefix. Copies re-point
    // their internal pointers with rebind().
    using CommitHook = std::function<void(const Engine&, const Point&)>;
    bool start(Point& cur);
    void loop(Point& cur, const CommitHook* hook);
    Trajectory finish(Point& cur);
    void rebind() {
        gin_.profile = &prof_;
        gin_.gains = S_.gains;
        gin_.path = d_.path.get();
        guidance_inputs();
    }
    void resume_with(const ProfileParams& profile, double max_wall_time) {
        prof_ = profile;
        S_.max_wall_time = max_wall_time;
        wall0_ = std::chrono::steady_clock::now();
        rebind();
    }
    // Path mode: resume with another descent schedule, taking the start path that
    // schedule builds (from `fresh`, an engine started with it): before its first
    // decision station nothing else differs.
    void resume_with(const ProfileParams& profile, double max_wall_time, const Engine& fresh) {
        d_.path = fresh.d_.path;
        d_.path_refreshed = fresh.d_.path_refreshed;
        if (!tr_.vertical_paths.empty() && !fresh.tr_.vertical_paths.empty()) {
            tr_.vertical_paths.front() = fresh.tr_.vertical_paths.front();
        }
        for (EventRecord& e : tr_.events) {
            if (e.kind != "path") continue;
            for (const EventRecord& f : fresh.tr_.events) {
                if (f.kind == "path") {
                    e.detail = f.detail;
                    break;
                }
            }
            break;
        }
        // Samples already recorded show the path under them: the new schedule's.
        for (TrajectorySample& s : tr_.samples) {
            s.path_altitude = d_.path && d_.path->descends() ? d_.path->altitude_at(s.station) : kNaN;
        }
        resume_with(profile, max_wall_time);
    }
    [[nodiscard]] bool terminated() const { return d_.terminated; }
    [[nodiscard]] bool path_mode() const { return prof_.descent_mode == DescentMode::Path; }
    // Top of descent and deceleration onset: the path's in path mode, the schedule's otherwise.
    [[nodiscard]] double tod_station() const {
        if (!path_mode()) return prof_.tod_station;
        return d_.path ? d_.path->tod_station : kInf;
    }
    [[nodiscard]] double decel_station() const {
        if (!path_mode()) return prof_.decel_station;
        return d_.path ? d_.path->decel_station : kInf;
    }
    // Before this station a rollout cannot differ from another schedule of its
    // family (RolloutCache): the first of the TOD, the deceleration onset and (path
    // mode) the path update before the TOD.
    [[nodiscard]] double decision_station() const {
        double s = std::min(tod_station(), decel_station());
        if (path_mode() && d_.path && d_.path->descends()) {
            // The pitch-over leads the TOD (Tod event); the update comes before it.
            s = std::min(s, d_.path->tod_station - (d_.path_refreshed ? kTodLeadBound : kPathRefreshDistance));
        }
        return s;
    }

private:
    const Problem& P_;
    ProfileParams prof_;  // by value: a resumed copy takes the new schedule
    SimSettings S_;
    std::chrono::steady_clock::time_point wall0_ = std::chrono::steady_clock::now();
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
    std::unordered_map<std::string, std::size_t, StringViewHash, std::equal_to<>> margin_index_;
    std::shared_ptr<const std::vector<std::string>> persistence_ids_;  // "procedure.speed_persistence.<leg id>"
    std::unordered_map<std::string, std::string> alert_text_;  // margin id -> FMS alert with the shortfall
    double last_sample_t_ = -kInf;
    double progress_t_ = 0, progress_s_ = -kInf;
    double h_adaptive_ = 2.0;
    std::vector<MarginSample> scratch_margins_;  // reused per step

    // --- path terminators ---
    struct Termination {
        std::size_t crossing = 0;
        int leg = -1;
        double s_start = 0;  // the leg's own path starts here
        AltitudeWindow window;
        double s_reached = kNaN;  // station where the altitude was first reached on the leg
        double prev_margin = kNaN;  // at the last tracked point, m
    };
    std::vector<Termination> terms_;
    double prev_track_s_ = kNaN;
    struct HeadingTrack {
        double dev = 0, drift = 0, time = 0;  // deg*s, deg*s, s
    };
    std::unordered_map<int, HeadingTrack> heading_tracks_;
    double prev_accept_t_ = kNaN;
    static constexpr double kHeadingTolerance = 5.0;  // deg: mean heading off the published one (drift approximation)

    // The altitude of each pending CA/FA/VA leg relative to its termination: the
    // first point at or after the leg's start where it is reached (interpolated
    // between tracked points; at the leg start when already above).
    void track_terminations(const Point& pt) {
        const double s = pt.proj.station;
        for (Termination& t : terms_) {
            if (!std::isnan(t.s_reached) || t.crossing < d_.next_crossing) continue;
            const double m = altitude_in_datum(pt.ctx, t.window.datum, t.window.altimeter_setting) - t.window.lower;
            if (s >= t.s_start - 1.0 && m >= 0.0) {
                if (!std::isnan(t.prev_margin) && t.prev_margin < 0.0 && s > prev_track_s_) {
                    const double f = -t.prev_margin / (m - t.prev_margin);
                    t.s_reached = std::max(t.s_start, prev_track_s_ + f * (s - prev_track_s_));
                } else {
                    t.s_reached = std::max(t.s_start, std::isnan(prev_track_s_) ? s : std::min(s, t.s_start));
                }
            }
            t.prev_margin = m;
        }
        prev_track_s_ = s;
    }

    // Heading legs are flown as their predicted ground track: accumulate the
    // heading actually flown on each one's straight part, in steady flight only
    // (wings level within 2 deg, and before the roll into the next turn begins:
    // the guidance anticipates curvature `anticipation_time` ahead).
    void track_headings(const FullEval& f) {
        const double t = f.pt.t;
        const double dt = std::isnan(prev_accept_t_) ? 0.0 : t - prev_accept_t_;
        prev_accept_t_ = t;
        const RouteSegment& seg = route_.segments()[static_cast<std::size_t>(f.pt.proj.segment)];
        if (dt <= 0.0 || seg.role != "leg" || seg.leg_index < 0) return;
        const PlanLeg& leg = route_.plan().legs[static_cast<std::size_t>(seg.leg_index)];
        if (!is_heading_leg(leg.type) || !leg.path.course_deg) return;
        if (std::abs(f.pt.ctx.bank) > 2.0 * units::deg) return;
        const double lookahead = (S_.gains.anticipation_time + 1.0) * std::max(f.pt.ctx.air.ground_speed, 30.0);
        if (seg.s_end - f.pt.proj.station < lookahead) return;
        HeadingTrack& h = heading_tracks_[seg.leg_index];
        const double psi = f.pt.ctx.psi / units::deg;
        h.dev += geo::wrap180(psi - *leg.path.course_deg) * dt;
        h.drift += geo::wrap180(f.pt.ctx.track / units::deg - psi) * dt;
        h.time += dt;
    }

    // At a CA/FA/VA termination: how far before (+) or after (-) the compiled
    // turn the altitude was reached; beyond the tolerance either way is a hard
    // failure of the static resolution (the profile flown differs from the one
    // predicted).
    void termination_margin(std::size_t j, const PlanLeg& leg, const Point& pt, CrossingRecord& r) {
        for (Termination& t : terms_) {
            if (t.crossing != j) continue;
            track_terminations(pt);
            const RouteCrossing& c = route_.crossings()[j];
            double offset = 0;
            if (!std::isnan(t.s_reached)) {
                offset = c.station - t.s_reached;
            } else {
                const AltitudeWindow& w = t.window;
                const double deficit = w.lower - altitude_in_datum(pt.ctx, w.datum, w.altimeter_setting);
                const double rate = pt.ctx.v_ground[2] * datum_rate_factor(pt.ctx, w.datum, w.altimeter_setting);
                const double gradient = rate / std::max(pt.ctx.air.ground_speed, 30.0);
                offset = -deficit / std::max(gradient, 300.0 * units::ft / units::nm);
            }
            r.termination_offset = offset;
            // Two-sided: the static turn is valid only if the altitude is reached
            // within the tolerance of it, neither late (turning below the altitude)
            // nor early (a real CA/FA/VA would already have turned).
            const double tol = leg.path.termination_tolerance / units::nm;
            record_margin({"leg.termination." + leg.id, "termination", "NM", tol - std::abs(offset) / units::nm,
                           tolerance_for("NM"), c.leg_index},
                          pt.t);
            if (std::abs(offset) / units::nm > tol) {
                std::ostringstream os;
                os.setf(std::ios::fixed);
                os.precision(2);
                os << "TERMINATION " << c.fix_ident << ": " << t.window.published << " reached "
                   << std::abs(offset) / units::nm << " NM " << (offset < 0 ? "after" : "before") << " the compiled turn";
                log(pt, "alert", os.str());
            }
            return;
        }
    }

    void heading_margin(const PlanLeg& leg, int leg_index, const Point& pt, CrossingRecord& r) {
        const auto it = heading_tracks_.find(leg_index);
        if (it == heading_tracks_.end() || it->second.time <= 0.0) {
            // Too short a straight part to measure: the drift prediction is kept.
            tr_.diagnostics.info("leg.heading_unmeasured",
                                 "the heading flown on " + leg.id +
                                     " was not measured: its straight part is too short (turning throughout)",
                                 leg.id);
            return;
        }
        const double mean_dev = it->second.dev / it->second.time;
        r.mean_drift_deg = it->second.drift / it->second.time;
        record_margin({"leg.heading." + leg.id, "termination", "deg", kHeadingTolerance - std::abs(mean_dev),
                       tolerance_for("deg"), leg_index},
                      pt.t);
    }

    // --- evaluation ---
    void evaluate(Point& pt) const {
        prepare_stage(pt.t, pt.x, P_.epoch_unix, ac_, wx_, P_.model, pt.ctx);
        // Seeded where the aircraft should be by now (one Newton step fewer).
        const double guess = d_.station_guess + std::max(0.0, pt.t - d_.station_guess_t) * d_.station_rate;
        pt.proj = route_.project({pt.x[kLat] / units::deg, pt.x[kLon] / units::deg}, d_.segment_hint, guess);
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
    // Soft-constraint class of a margin id (SoftConstraintPolicy): RTA windows,
    // leg/end altitude windows, leg/end speed windows and persisting limits.
    bool is_soft(const std::string& id) const {
        const SoftConstraintPolicy& sp = P_.soft;
        auto starts = [&](std::string_view p) { return id.rfind(p, 0) == 0; };
        if (starts("rta.")) return sp.time;
        if (starts("alt.") || id == "gate.altitude") return sp.altitude;
        if (starts("speed.") || id == "gate.speed" || starts("procedure.speed_persistence.")) return sp.speed;
        return false;
    }

    // A margin's unit (and with it its tolerance) is fixed when first recorded; a
    // constraint that changes unit (a CAS/Mach bound across the crossover) is
    // kept as a separate record "<id> [<unit>]", never mixed into the first.
    static std::string unit_key(const MarginSample& s) {
        return std::string(s.id) + " [" + std::string(s.unit) + "]";
    }

    // Index of the record a sample goes to (npos: none yet). Allocates only for
    // a constraint whose unit changed.
    std::size_t margin_slot(const MarginSample& s) const {
        const auto it = margin_index_.find(s.id);
        if (it == margin_index_.end()) return std::string::npos;
        if (tr_.margins[it->second].unit == s.unit) return it->second;
        const auto it2 = margin_index_.find(unit_key(s));
        return it2 == margin_index_.end() ? std::string::npos : it2->second;
    }

    void record_margin(const MarginSample& s, double t) {
        std::size_t slot = margin_slot(s);
        if (slot == std::string::npos) {
            const bool other_unit = margin_index_.find(s.id) != margin_index_.end();
            MarginRecord r;
            r.id = other_unit ? unit_key(s) : std::string(s.id);
            r.kind = std::string(s.kind);
            r.unit = std::string(s.unit);
            r.tolerance = s.tolerance;
            r.soft = is_soft(r.id);
            r.informational = r.id.rfind("vnav.", 0) == 0;
            slot = tr_.margins.size();
            margin_index_.emplace(r.id, slot);
            tr_.margins.push_back(std::move(r));
        }
        MarginRecord& r = tr_.margins[slot];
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

    void add(std::vector<MarginSample>& out, std::string_view id, std::string_view kind, std::string_view unit, double v,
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
            // max(limit, Vmin clean + 10 kt), compared in CAS (the IAS limit through
            // the configuration's calibration).
            add(out, "envelope.speed_limit", "procedure", "kt",
                (effective_speed_limit_cas(c, ac_, prof_) - air.cas) / kKt, leg);
        }
        const RouteSegment& seg = route_.segments()[static_cast<std::size_t>(f.pt.proj.segment)];
        const double seg_limit = seg.speed_limit_ias;
        if (seg_limit < 1e100) {
            add(out, "procedure.hold_speed", "speed", "kt", (seg_limit - air.ias) / kKt, leg);
        }
        for (const GuidanceState::SpeedCap& cap : d_.g.persistent_caps) {
            const SpeedBound b = cap.at(air.p);  // CAS below the crossover, Mach above
            const bool mach = b.basis == airdata::SpeedBasis::Mach;
            const double v = airdata::speed_in_basis(air, b.basis);
            const std::size_t li = static_cast<std::size_t>(cap.leg_index);
            static const std::string kNoLeg = "procedure.speed_persistence.";
            const std::string& pid = cap.leg_index >= 0 && li < persistence_ids_->size() ? (*persistence_ids_)[li] : kNoLeg;
            out.push_back({pid, "speed", mach ? "Mach" : "kt", (b.value - v) / (mach ? 1.0 : kKt),
                           tolerance_for(mach ? "Mach" : "kt"), cap.leg_index});
        }
        add(out, "route.corridor", "route", "NM",
            (seg.corridor_half_width - std::abs(f.pt.proj.cross_track)) / units::nm, leg);
        if (c.spoiler > 1e-6) {
            add(out, "config.speedbrake_flap", "configuration", "detent",
                static_cast<double>(ac_.speedbrake_max_flap_detent) - c.flap, leg);
        }
        // VNAV PATH tracking (informational): reference band less the deviation,
        // once a capture has converged.
        if (d_.g.mode == VerticalMode::Path && d_.path && d_.path->valid() && !d_.path_converging) {
            const double dev = c.air.pressure_altitude - d_.path->altitude_at(f.pt.proj.station);
            add(out, "vnav.path_deviation", "vnav", "ft", (kPathDeviationReference - std::abs(dev)) / units::ft, leg);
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
            // An HA window is a target only inside its own pattern (enter_hold), never a
            // floor before it: it must not level the aircraft before an earlier fix.
            if (!(leg.hold && cr[j].kind == CrossingKind::HoldPassage)) {
                for (const AltitudeWindow* w : altitude_windows(leg)) consider(*w);
            }
            if (cr[j].leg_index == gate_leg_) {
                if (P_.gate.altitude) consider(*P_.gate.altitude);
                break;
            }
        }
        return best;
    }

    // Climb ceiling: the most restrictive "at or below" restriction on the
    // crossings ahead that come before the top of descent (before it they are
    // climb constraints, after it descent constraints). margin = ceiling - altitude.
    Floor active_ceiling(const Point& pt) const {
        Floor best;
        const auto& legs = route_.plan().legs;
        const auto& cr = route_.crossings();
        auto consider = [&](const AltitudeWindow& w) {
            if (!w.has_upper()) return;
            const double h = altitude_in_datum(pt.ctx, w.datum, w.altimeter_setting);
            const double m = w.upper - h;
            if (!best.valid || m < best.margin) best = Floor{true, w.upper, w.datum, w.altimeter_setting, m};
        };
        const double tod = tod_station();
        for (std::size_t j = d_.next_crossing; j < cr.size(); ++j) {
            if (cr[j].station >= tod) break;
            const PlanLeg& leg = legs[static_cast<std::size_t>(cr[j].leg_index)];
            for (const AltitudeWindow* w : altitude_windows(leg)) consider(*w);
            if (cr[j].leg_index == gate_leg_) {
                if (P_.gate.altitude) consider(*P_.gate.altitude);
                break;
            }
        }
        // A ceiling at or above the cruise level never binds before the level-off.
        if (best.valid && best.datum == AltitudeDatum::PressureAltitude &&
            best.value >= prof_.cruise_pressure_altitude) {
            best.valid = false;
        }
        return best;
    }

    // Every altitude window of an HA leg met, with the margin check's own
    // tolerance (max(1 ft, the window's)): the exit predicate and the constraint
    // check agree.
    bool ha_altitude_met(const PlanLeg& leg, const Point& pt) const {
        for (const AltitudeWindow* w : altitude_windows(leg)) {
            if (!altitude_within(*w, pt, std::max(1.0 * units::ft, w->tolerance))) return false;
        }
        return true;
    }

    // Entering a holding pattern (the hold fix has just been passed, or the run
    // starts inside the pattern). HM/HF and timed holds are flown level at the
    // entry altitude, as an FMS holds at the cleared level. An HA hold climbs or
    // descends in the pattern to its window (20 ft inside the nearest bound) and
    // leaves at the first fix passage within it. The route profile resumes at
    // the exit passage.
    void enter_hold(const PlanLeg& hold_leg, const Point& pt) {
        d_.holding_level = true;
        d_.climb_ceiling_hold = false;
        d_.path_below = false;
        d_.g.hold_altitude = pt.ctx.air.pressure_altitude;
        d_.g.hold_datum = AltitudeDatum::PressureAltitude;
        d_.g.hold_setting = phys::p0;
        std::string why = "holding at " + hold_leg.fix_ident;
        if (hold_leg.hold && hold_leg.hold->exit == HoldSpec::Exit::Altitude) {
            for (const AltitudeWindow* w : altitude_windows(hold_leg)) {
                const double h = altitude_in_datum(pt.ctx, w->datum, w->altimeter_setting);
                const double inset = std::min(20.0 * units::ft, 0.25 * (w->upper - w->lower));
                double target = h;
                if (w->has_upper() && h > w->upper) target = w->upper - inset;
                if (w->has_lower() && h < w->lower) target = w->lower + inset;
                if (target != h) {
                    d_.g.hold_altitude = target;
                    d_.g.hold_datum = w->datum;
                    d_.g.hold_setting = w->altimeter_setting;
                    why = "hold to altitude at " + hold_leg.fix_ident + ": " +
                          std::to_string(std::lround(target / units::ft)) + " ft";
                    break;
                }
            }
        }
        set_mode(VerticalMode::AltitudeHold, pt, why);
    }

    // Cumulative persistence: a maximum speed (procedure fixes, or any fix when so
    // configured) stays in force afterwards until a fix clears it, in its own
    // basis. A CAS/Mach pair stays a pair; a cap is dropped only when another
    // in the same basis dominates it on both branches.
    void persist_speed_limits(const PlanLeg& leg, int leg_index, const Point& pt) {
        if (leg.clears_speed_limits && !d_.g.persistent_caps.empty()) {
            d_.g.persistent_caps.clear();
            log(pt, "speed", "persisting speed limits cleared at " + leg.fix_ident);
        }
        add_persisting_caps(d_.g.persistent_caps, leg, leg_index);
    }

    void add_persisting_caps(std::vector<GuidanceState::SpeedCap>& caps, const PlanLeg& leg, int leg_index) const {
        if (!((prof_.persist_procedure_speed_limits && is_procedure(leg)) || prof_.persist_all_speed_limits ||
              leg.speed_persists)) {
            return;
        }
        for (const SpeedWindow* w : speed_windows(leg)) {
            if (!w->has_upper() && !w->has_mach_upper()) continue;
            const GuidanceState::SpeedCap cap{w->has_upper() ? w->upper : w->mach_upper,
                                              w->has_upper() ? w->basis : airdata::SpeedBasis::Mach, leg_index,
                                              w->has_upper() ? w->mach_upper : kInf};
            auto dominates = [](const GuidanceState::SpeedCap& a, const GuidanceState::SpeedCap& b) {
                return a.basis == b.basis && a.value <= b.value && a.mach <= b.mach;
            };
            if (std::any_of(caps.begin(), caps.end(), [&](const auto& e) { return dominates(e, cap); })) continue;
            caps.erase(std::remove_if(caps.begin(), caps.end(), [&](const auto& e) { return dominates(cap, e); }),
                       caps.end());
            caps.push_back(cap);
        }
    }

    // --- VNAV PATH (path mode) ---
    // Persisting caps in force at station s: the present ones plus those of the
    // crossings between here and s (as on_crossing will apply them).
    std::vector<GuidanceState::SpeedCap> caps_at(double s) const {
        std::vector<GuidanceState::SpeedCap> caps = d_.g.persistent_caps;
        const auto& cr = route_.crossings();
        const auto& legs = route_.plan().legs;
        for (std::size_t j = d_.next_crossing; j < cr.size() && cr[j].station < s - 1.0; ++j) {
            if (cr[j].kind == CrossingKind::HoldPassage && cr[j].hold_lap < cr[j].hold_laps) continue;
            const PlanLeg& leg = legs[static_cast<std::size_t>(cr[j].leg_index)];
            if (leg.clears_speed_limits) caps.clear();
            add_persisting_caps(caps, leg, cr[j].leg_index);
        }
        return caps;
    }

    // The clean descent speed target at a predicted state on the path: the
    // guidance's own target with the restrictions ahead of s and the caps
    // persisting there (no previous path, no approach schedule).
    double planned_cas(const StageContext& ctx, double s, double schedule_cas = -1.0, bool cruise = false) const {
        GuidanceState& g = plan_state_;  // reused: only these fields are ever set
        g.mode = cruise ? VerticalMode::Cruise : VerticalMode::Path;
        g.descent_started = !cruise;
        g.decel_started = false;
        if (plan_caps_.empty()) {
            g.persistent_caps = caps_at(s);
        } else {
            // The caps table of this build: the last crossing before s - 1 m (caps_at's rule).
            const auto it = std::lower_bound(plan_caps_.begin() + 1, plan_caps_.end(), s - 1.0,
                                             [](const auto& e, double v) { return e.first < v; });
            g.persistent_caps = std::prev(it)->second;
        }
        GuidanceInputs in = gin_;
        in.path = nullptr;
        if (schedule_cas > 0) {  // the builder's own schedule term (a deceleration planned into the TOD)
            plan_schedule_ = prof_;
            plan_schedule_.descent_cas = schedule_cas;
            plan_schedule_.descent_mach = 10.0;
            in.profile = &plan_schedule_;
        }
        const auto it = std::lower_bound(speed_constraints_.begin(), speed_constraints_.end(), s - 1.0,
                                         [](const SpeedConstraintAhead& c, double v) { return c.station < v; });
        in.speed_constraints = std::span<const SpeedConstraintAhead>(speed_constraints_)
                                   .subspan(static_cast<std::size_t>(it - speed_constraints_.begin()));
        return speed_target_cas(ctx, s, g, in);
    }

    // Persisting caps by station for one path build, from the present caps and the
    // crossings ahead: entry k holds the caps once the k-th applied crossing is behind.
    std::vector<std::pair<double, std::vector<GuidanceState::SpeedCap>>> plan_caps_;
    mutable GuidanceState plan_state_;
    mutable ProfileParams plan_schedule_;

    void build_caps_table() {
        plan_caps_.clear();
        std::vector<GuidanceState::SpeedCap> caps = d_.g.persistent_caps;
        plan_caps_.push_back({-kInf, caps});
        const auto& cr = route_.crossings();
        const auto& legs = route_.plan().legs;
        for (std::size_t j = d_.next_crossing; j < cr.size(); ++j) {
            if (cr[j].kind == CrossingKind::HoldPassage && cr[j].hold_lap < cr[j].hold_laps) continue;
            const PlanLeg& leg = legs[static_cast<std::size_t>(cr[j].leg_index)];
            if (leg.clears_speed_limits) caps.clear();
            add_persisting_caps(caps, leg, cr[j].leg_index);
            plan_caps_.push_back({cr[j].station, caps});
        }
    }

    // Build the vertical path from the state at `pt` (path mode).
    void build_path(const Point& pt, const std::string& reason) {
        if (!path_mode()) return;
        build_caps_table();
        PathBuildContext c;
        c.aircraft = &ac_;
        c.route = &route_;
        c.weather = &wx_;
        c.model = P_.model;
        c.epoch_unix = P_.epoch_unix;
        c.profile = &prof_;
        c.sequence = seq_;
        // Once descending (a hold exit), the path starts at most from the present altitude: it never climbs.
        c.cruise_altitude = d_.g.descent_started
                                ? std::min(prof_.cruise_pressure_altitude, pt.ctx.air.pressure_altitude)
                                : prof_.cruise_pressure_altitude;
        c.end_station = gate_station_;
        c.end_leg = gate_leg_;
        if (P_.gate.altitude) c.end_windows.push_back(*P_.gate.altitude);
        if (gate_leg_ >= 0 && gate_leg_ < static_cast<int>(route_.plan().legs.size())) {
            for (const AltitudeWindow* w : altitude_windows(route_.plan().legs[static_cast<std::size_t>(gate_leg_)])) {
                c.end_windows.push_back(*w);
            }
        }
        if (P_.gate.speed) c.end_speeds.push_back(*P_.gate.speed);
        c.configure = P_.gate.min_flap_detent > 0 || P_.gate.gear_down;
        c.decel_rate = S_.gains.speed_constraint_decel;
        c.t = pt.t;
        c.station = pt.proj.station;
        c.mass = pt.x[kMass];
        c.ground_speed = pt.ctx.air.ground_speed;
        // Still to climb: the top of climb estimated at 3.5 NM per 1000 ft.
        const double to_climb = prof_.cruise_pressure_altitude - pt.ctx.air.pressure_altitude;
        c.top_of_climb = !d_.g.descent_started && to_climb > 200 * units::ft
                             ? pt.proj.station + to_climb / (1000 * units::ft) * 3.5 * units::nm
                             : pt.proj.station;
        if (!d_.g.descent_started) c.present_altitude = pt.ctx.air.pressure_altitude;
        c.speed_schedule = [this](const StageContext& ctx, double s, double sch) { return planned_cas(ctx, s, sch); };
        // The deceleration from the cruise speed is planned into a TOD still ahead.
        if (!d_.g.descent_started) {
            c.cruise_speed = [this](const StageContext& ctx, double s) { return planned_cas(ctx, s, -1.0, true); };
        }
        auto vp = std::make_shared<VerticalPath>(build_vertical_path(c, reason));
        plan_caps_.clear();
        std::ostringstream os;
        os.setf(std::ios::fixed);
        os.precision(1);
        os << "VNAV path (" << reason << "): ";
        if (!vp->valid()) {
            os << "no descent";
        } else {
            if (vp->descends()) {
                os << "T/D " << (gate_station_ - vp->tod_station) / units::nm << " NM before the end";
            } else {
                os << "no descent";
            }
            if (vp->decel_station < 1e100) os << ", DECEL " << (gate_station_ - vp->decel_station) / units::nm << " NM";
            os << ", " << vp->segments.size() << " segments";
            for (const std::string& n : vp->notes) os << "; " << n;
        }
        tr_.vertical_paths.push_back(*vp);
        d_.path = vp->valid() ? std::move(vp) : nullptr;
        gin_.path = d_.path.get();
        log(pt, "path", os.str());
    }

    // Deviation from the path (pressure altitude, m; + above).
    double path_deviation(const Point& pt) const {
        return d_.path ? pt.ctx.air.pressure_altitude - d_.path->altitude_at(pt.proj.station) : 0.0;
    }

    // Capture band (m of pressure altitude): the closure rate over the path gain.
    double path_capture_band(const Point& pt) const {
        const double dh_dz = datum_rate_factor(pt.ctx, AltitudeDatum::PressureAltitude);
        const double vg_along = std::max(30.0, pt.ctx.air.ground_speed * std::cos(pt.ctx.track - pt.proj.azimuth));
        const double path_rate = d_.path ? d_.path->gradient_at(pt.proj.station) * vg_along : 0.0;
        const double closure = std::abs(pt.ctx.v_ground[2] * dh_dz - path_rate);
        // Strictly inside the exit band whatever the gains, so leaving the path and
        // capturing it again can never alternate at one instant.
        const double cap = std::min(S_.gains.max_path_correction / S_.gains.k_path, 0.75 * kPathExitBand);
        return std::clamp(closure / S_.gains.k_path, std::min(50.0 * units::ft, cap), cap);
    }

    // Engage the descent on the path: on it (within the engage band), above it
    // (idle descent to capture it from above, speedbrake when needed) or below it
    // (level until the path comes down to the aircraft).
    void engage_path(const Point& pt, const std::string& why) {
        d_.climb_ceiling_hold = false;
        d_.path_below = false;
        if (!d_.path || !d_.path->valid()) {
            set_mode(VerticalMode::Descent, pt, why + ", no path");
            return;
        }
        const double dev = path_deviation(pt);
        if (dev > kPathEngageBand) {
            set_mode(VerticalMode::Descent, pt, why + ", above the path: idle descent to capture");
        } else if (dev < -kPathEngageBand) {
            d_.path_below = true;
            d_.g.hold_altitude = pt.ctx.air.pressure_altitude;
            d_.g.hold_datum = AltitudeDatum::PressureAltitude;
            d_.g.hold_setting = phys::p0;
            if (d_.g.mode == VerticalMode::AltitudeHold) {
                log(pt, "mode", "ALT_HOLD (" + why + ", below the path: level until the intercept)");
            } else {
                set_mode(VerticalMode::AltitudeHold, pt, why + ", below the path: level until the intercept");
            }
        } else {
            set_mode(VerticalMode::Path, pt, why);
        }
    }

    // On the path: speed above the band (> 0: drag required).
    double path_speed_excess(const Point& pt) const {
        const double target = speed_target_cas(pt.ctx, pt.proj.station, d_.g, gin_);
        const SpeedBand b = path_speed_band(pt.ctx, pt.proj.station, d_.g, gin_, target);
        return pt.ctx.air.cas - (target + std::max(b.high, 2.0 * kKt));
    }
    double path_speed_over_target(const Point& pt) const {
        return pt.ctx.air.cas - speed_target_cas(pt.ctx, pt.proj.station, d_.g, gin_);
    }
    // On the path with the speedbrake out: retract once the speed is half the low
    // band under its target (a deployment then lasts, instead of cycling at the target).
    double path_speed_release(const Point& pt) const {
        const double target = speed_target_cas(pt.ctx, pt.proj.station, d_.g, gin_);
        const SpeedBand b = path_speed_band(pt.ctx, pt.proj.station, d_.g, gin_, target);
        return (target - 0.5 * b.low) - pt.ctx.air.cas;
    }

    // Climb, cruise, or level at a climb constraint (an "at or below" window
    // before the TOD) when it binds before the cruise level - also at the start
    // and when resuming after a hold.
    void climb_or_cruise(const Point& pt, const std::string& why) {
        d_.climb_ceiling_hold = false;
        const double gap = prof_.cruise_pressure_altitude - pt.ctx.air.pressure_altitude;
        const Floor ceil = active_ceiling(pt);
        if (ceil.valid && ceil.margin < gap - 1.0 * units::ft) {
            if (ceil.margin <= capture_band(pt, ceil.datum, ceil.setting) + 50.0 * units::ft) {
                set_hold(ceil);
                d_.climb_ceiling_hold = true;
                set_mode(VerticalMode::AltitudeHold, pt,
                         "climb constraint " + std::to_string(std::lround(ceil.value / units::ft)) + " ft (" + why + ")");
            } else {
                set_mode(VerticalMode::Climb, pt, why);
            }
            return;
        }
        if (pt.ctx.air.pressure_altitude < prof_.cruise_pressure_altitude - 200 * units::ft) {
            set_mode(VerticalMode::Climb, pt, why);
        } else {
            d_.g.hold_altitude = prof_.cruise_pressure_altitude;
            d_.g.hold_datum = AltitudeDatum::PressureAltitude;
            d_.g.hold_setting = phys::p0;
            set_mode(VerticalMode::Cruise, pt, why);
        }
    }

    double capture_band(const Point& pt, AltitudeDatum datum, double setting = phys::p0) const {
        const double vs = std::abs(pt.ctx.v_ground[2] * datum_rate_factor(pt.ctx, datum, setting));
        return vs / S_.gains.k_alt;
    }

    void set_hold(const Floor& f) {
        d_.g.hold_altitude = f.value;
        d_.g.hold_datum = f.datum;
        d_.g.hold_setting = f.setting;
    }

    void enter_descent_or_hold(const Point& pt) {
        if (path_mode()) {
            engage_path(pt, "descent");
            return;
        }
        d_.climb_ceiling_hold = false;
        const Floor f = active_floor(pt);
        if (f.valid && f.margin <= capture_band(pt, f.datum, f.setting) + 50.0 * units::ft) {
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
        if (m != VerticalMode::Descent && m != VerticalMode::Path && d_.drag_management) release_drag(pt, "level-off");
        if (m != VerticalMode::AltitudeHold) d_.path_below = false;
    }

    std::string leg_id(int leg_index) const {
        const auto& legs = route_.plan().legs;
        return leg_index >= 0 && leg_index < static_cast<int>(legs.size()) ? legs[static_cast<std::size_t>(leg_index)].id
                                                                            : std::string();
    }

    bool altitude_within(const AltitudeWindow& w, const Point& pt, double tol) const {
        const double h = altitude_in_datum(pt.ctx, w.datum, w.altimeter_setting);
        return (!w.has_lower() || h >= w.lower - tol) && (!w.has_upper() || h <= w.upper + tol);
    }

    // --- descent drag management ("DRAG REQUIRED") ---
    struct DragNeed {
        bool valid = false;
        double required = 0;  // altitude (plus deceleration energy) to lose per ground metre
        double idle = 0;      // clean idle descent gradient at the current speed
    };

    DragNeed drag_need(const Point& pt) const {
        // The governing demand is the steepest over every "at or below" deadline
        // ahead through the gate (all windows, all datums), each including the
        // clean-configuration energy of the slowdown required by then.
        DragNeed need;
        const auto& legs = route_.plan().legs;
        const auto& cr = route_.crossings();
        const StageContext& c = pt.ctx;
        auto consider = [&](const AltitudeWindow& w, std::size_t j) {
            if (!w.has_upper()) return;
            const double dist = std::max(cr[j].station - pt.proj.station, 1000.0);
            double v_end = c.air.cas;
            for (const auto& sc : speed_constraints_) {
                if (sc.station < pt.proj.station - 1.0 || sc.station > cr[j].station + 1.0) continue;
                if (const auto up = sc.window.upper_at(c.air.p)) v_end = std::min(v_end, to_cas(c, ac_, up->value, up->basis));
            }
            for (const GuidanceState::SpeedCap& cap : d_.g.persistent_caps) {
                const SpeedBound b = cap.at(c.air.p);
                v_end = std::min(v_end, to_cas(c, ac_, b.value, b.basis));
            }
            if (prof_.speed_limit_ias > 0 && w.upper < prof_.speed_limit_altitude) {
                v_end = std::min(v_end, effective_speed_limit_cas(c, ac_, prof_));
            }
            // Below the clean minimum speed the slowdown happens with flaps and gear,
            // whose drag does the work; only the clean part must come from the descent.
            v_end = std::max(v_end, min_operating_cas(c, ac_) + 5.0 * kKt);
            const double v_end_tas = v_end * (1.0 + 0.02 * std::max(0.0, w.upper) / units::ft / 1000.0);
            const double excess = altitude_in_datum(c, w.datum, w.altimeter_setting) - w.upper;
            const double energy = std::max(0.0, (c.V * c.V - v_end_tas * v_end_tas) / (2.0 * c.g));
            need.valid = true;
            need.required = std::max(need.required, std::max(0.0, excess + energy) / dist);
        };
        for (std::size_t j = d_.next_crossing; j < cr.size(); ++j) {
            const PlanLeg& leg = legs[static_cast<std::size_t>(cr[j].leg_index)];
            for (const AltitudeWindow* w : altitude_windows(leg)) consider(*w, j);
            if (cr[j].leg_index == gate_leg_) {
                if (P_.gate.altitude) consider(*P_.gate.altitude, j);
                break;
            }
        }
        if (!need.valid) return need;
        StageContext clean = c;
        clean.spoiler = 0.0;
        const double drag = aero_forces(clean, ac_, std::cos(c.gamma)).drag;
        const double sin_idle = (c.thrust_idle - drag) / (c.mass * c.g);
        need.idle = std::max(1e-4, -sin_idle * c.V / std::max(c.air.ground_speed, 30.0));
        return need;
    }

    // Path mode, above the path: drag needed to rejoin it by the next pinned
    // restriction (or within 30 NM), against the clean idle gradient.
    DragNeed rejoin_need(const Point& pt) const {
        DragNeed need;
        if (!d_.path || !d_.path->valid()) return need;
        const double s = pt.proj.station;
        const double s_r =
            std::max(s + 2 * units::nm, std::min(d_.path->next_pin_after(s + 1 * units::nm), s + 30 * units::nm));
        const double dh_dz = datum_rate_factor(pt.ctx, AltitudeDatum::PressureAltitude);
        const double excess = (pt.ctx.air.pressure_altitude - d_.path->altitude_at(s_r)) / dh_dz;
        need.valid = true;
        need.required = std::max(0.0, excess) / (s_r - s);
        StageContext clean = pt.ctx;
        clean.spoiler = 0.0;
        const double drag = aero_forces(clean, ac_, std::cos(pt.ctx.gamma)).drag;
        const double sin_idle = (pt.ctx.thrust_idle - drag) / (pt.ctx.mass * pt.ctx.g);
        need.idle = std::max(1e-4, -sin_idle * pt.ctx.V / std::max(pt.ctx.air.ground_speed, 30.0));
        return need;
    }

    bool drag_management_eligible() const {
        const bool mode_ok = d_.g.mode == VerticalMode::Descent || (path_mode() && d_.g.mode == VerticalMode::Path);
        return prof_.automatic_speedbrake && d_.g.descent_started && mode_ok &&
               !d_.drag_management && !d_.flap_waiting_for_speedbrake && !d_.spoiler.moving &&
               d_.spoiler.target <= 0.0 && d_.flap.target <= ac_.speedbrake_max_flap_detent;
    }

    void release_drag(const Point& pt, const std::string& why) {
        d_.drag_management = false;
        d_.g.drag_out = false;
        if (!d_.flap_waiting_for_speedbrake) {
            start_linear(d_.spoiler, pt.x[kSpoiler], 0.0, ac_.speedbrake_extend_rate, ac_.speedbrake_retract_rate, pt.t);
        }
        log(pt, "drag", "speedbrake retract (" + why + ")");
    }

    void log(const Point& pt, const std::string& kind, const std::string& detail) {
        tr_.events.push_back({pt.t, pt.proj.station, kind, detail});
    }

    // --- configuration sequencing ---
    // Permission margin of a speed-limited configuration step, in CAS (m/s):
    // placard converted to CAS at the current air data and configuration, minus
    // the current CAS, minus the permission buffer. One function serves both the
    // event (localization) and the command, whatever the placard's basis.
    double permission_margin(const ConfigStep& step, const Point& pt) const {
        const double slack = prof_.placard_margin - 1.0 * kKt;
        const SpeedPlacard* placard = nullptr;
        if (step.kind == ConfigStep::Kind::Flap) placard = &ac_.flaps[static_cast<std::size_t>(step.detent)].vfe;
        if (step.kind == ConfigStep::Kind::GearDown) placard = &ac_.vlo_extend;
        if (!placard || !placard->active()) return kInf;
        return to_cas(pt.ctx, ac_, placard->value, placard->basis) - pt.ctx.air.cas - slack;
    }

    bool step_permitted(const ConfigStep& step, const Point& pt) const { return permission_margin(step, pt) >= 0.0; }

    double gate_value(const Point& pt) const { return permission_margin((*seq_)[d_.g.next_config_step], pt); }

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
            // Steps the configuration already satisfies (a partial start with flaps
            // or gear out) are passed over: the sequence never retracts.
            if ((step.kind == ConfigStep::Kind::Flap &&
                 step.detent <= std::max(pt.x[kFlap], d_.flap.target) + 1e-9) ||
                (step.kind == ConfigStep::Kind::GearDown && std::max(pt.x[kGear], d_.gear.target) >= 1.0 - 1e-9)) {
                ++d_.g.next_config_step;
                continue;
            }
            if (!step_permitted(step, pt)) return;
            switch (step.kind) {
                case ConfigStep::Kind::Flap: {
                    const double target = step.detent;
                    if (target > ac_.speedbrake_max_flap_detent && (pt.x[kSpoiler] > 1e-9 || d_.spoiler.target > 0)) {
                        d_.drag_management = false;
                        d_.g.drag_out = false;
                        if (pt.x[kSpoiler] > 1e-9) {
                            // Physically deployed: retract, and select the flap only once
                            // it has arrived (re-checking the flap permission then).
                            start_linear(d_.spoiler, pt.x[kSpoiler], 0.0, ac_.speedbrake_extend_rate,
                                         ac_.speedbrake_retract_rate, pt.t);
                            d_.flap_waiting_for_speedbrake = true;
                            log(pt, "config", "speedbrake retract before flap " +
                                                  ac_.flaps[static_cast<std::size_t>(step.detent)].name);
                            return;
                        }
                        // Commanded but not yet moved: cancel the extension, no wait needed.
                        d_.spoiler = Motion{0.0, 0.0, 0.0, kInf, false};
                        log(pt, "config", "speedbrake extension cancelled for flap " +
                                              ac_.flaps[static_cast<std::size_t>(step.detent)].name);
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
            // Retraction complete: the sequencer re-evaluates the pending flap step
            // (its speed permission may have changed during the retraction).
            d_.flap_waiting_for_speedbrake = false;
            log(pt, "config", "speedbrake retracted; flap step re-evaluated");
        }
    }

    // --- events ---
    EventList active_events() const {
        EventList ev;
        if (d_.next_crossing < route_.crossings().size()) ev.push_back({EventKind::Crossing, static_cast<int>(d_.next_crossing)});
        if (!d_.g.descent_started && tod_station() < 1e100) ev.push_back({EventKind::Tod, 0});
        if (!d_.g.decel_started && decel_station() < 1e100) ev.push_back({EventKind::Decel, 0});
        if (d_.g.mode == VerticalMode::Climb) ev.push_back({EventKind::ClimbCapture, 0});
        // Capturing a valid path from above (path mode), the path itself keeps every
        // floor: a floor capture there would level the aircraft below the path.
        const bool path_capture = path_mode() && d_.g.descent_started && d_.path && d_.path->valid();
        if (d_.g.mode == VerticalMode::Descent && !path_capture) ev.push_back({EventKind::DescentCapture, 0});
        if (config_gate_active()) ev.push_back({EventKind::ConfigGate, 0});
        if (drag_management_eligible()) ev.push_back({EventKind::DragRequired, 0});
        if (d_.drag_management) ev.push_back({EventKind::DragReleased, 0});
        ev.push_back({EventKind::Fuel, 0});
        for (int k = 0; k < kGuardCount; ++k) ev.push_back({EventKind::Guard, k});
        if (path_mode() && d_.path) {
            if (!d_.g.descent_started && !d_.path_refreshed && d_.path->descends()) ev.push_back({EventKind::PathUpdate, 0});
            if (d_.g.descent_started && !d_.holding_level &&
                (d_.g.mode == VerticalMode::Descent || (d_.g.mode == VerticalMode::AltitudeHold && d_.path_below))) {
                ev.push_back({EventKind::PathCapture, 0});
            }
            if (d_.g.mode == VerticalMode::Path) ev.push_back({EventKind::PathDeviation, 0});
        }
        return ev;
    }

    // Event value: the event fires when it moves from < 0 to >= 0.
    double event_value(const EventDef& e, const Point& pt) const {
        switch (e.kind) {
            case EventKind::Crossing:
                return pt.proj.station - route_.crossings()[static_cast<std::size_t>(e.index)].station;
            case EventKind::Tod: {
                // Path mode: the pitch-over is anticipated (path_anticipation_time).
                const double lead = path_mode() ? path_anticipation_time(pt.ctx, ac_) * pt.ctx.air.ground_speed : 0.0;
                return pt.proj.station - (tod_station() - lead);
            }
            case EventKind::Decel: return pt.proj.station - decel_station();
            case EventKind::ClimbCapture: {
                const double cruise = pt.ctx.air.pressure_altitude -
                                      (prof_.cruise_pressure_altitude - capture_band(pt, AltitudeDatum::PressureAltitude));
                const Floor c = active_ceiling(pt);
                return c.valid ? std::max(cruise, capture_band(pt, c.datum, c.setting) - c.margin) : cruise;
            }
            case EventKind::DescentCapture: {
                const Floor f = active_floor(pt);
                if (!f.valid) return -kInf;
                return capture_band(pt, f.datum, f.setting) - f.margin;
            }
            case EventKind::ConfigGate: return gate_value(pt);
            case EventKind::DragRequired: {
                if (path_mode() && d_.g.mode == VerticalMode::Path) return path_speed_excess(pt);
                const DragNeed need = path_mode() ? rejoin_need(pt) : drag_need(pt);
                return need.valid ? need.required - 1.10 * need.idle : -kInf;
            }
            case EventKind::DragReleased: {
                // On the path: retract once the speed is under its target (path_speed_release).
                if (path_mode() && d_.g.mode == VerticalMode::Path) return path_speed_release(pt);
                const DragNeed need = path_mode() ? rejoin_need(pt) : drag_need(pt);
                return need.valid ? 0.95 * need.idle - need.required : 1.0;
            }
            case EventKind::PathUpdate: return pt.proj.station - (d_.path->tod_station - kPathRefreshDistance);
            case EventKind::PathCapture: {
                // From above: the deviation closes to the capture band; from below:
                // the path comes down to the aircraft.
                const double dev = path_deviation(pt);
                const double band = path_capture_band(pt);
                return d_.g.mode == VerticalMode::Descent ? band - dev : band + dev;
            }
            case EventKind::PathDeviation: return std::abs(path_deviation(pt)) - kPathExitBand;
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
                log(pt, "phase", d_.holding_level ? "top of descent (in a hold: descent starts at the exit)"
                                                  : "top of descent");
                if (!d_.holding_level) enter_descent_or_hold(pt);
                break;
            case EventKind::Decel:
                d_.g.decel_started = true;
                log(pt, "phase", "deceleration onset (" + (seq_ ? describe(*seq_, ac_) : std::string("no sequence")) + ")");
                advance_config(pt);
                break;
            case EventKind::ClimbCapture: {
                const Floor c = active_ceiling(pt);
                const double cruise_gap = prof_.cruise_pressure_altitude - pt.ctx.air.pressure_altitude;
                if (c.valid && c.margin <= capture_band(pt, c.datum, c.setting) + 1.0 &&
                    !(cruise_gap <= capture_band(pt, AltitudeDatum::PressureAltitude) && cruise_gap <= c.margin)) {
                    set_hold(c);
                    d_.climb_ceiling_hold = true;
                    set_mode(VerticalMode::AltitudeHold, pt,
                             "climb constraint " + std::to_string(std::lround(c.value / units::ft)) + " ft");
                    break;
                }
                d_.climb_ceiling_hold = false;
                d_.g.hold_altitude = prof_.cruise_pressure_altitude;
                d_.g.hold_datum = AltitudeDatum::PressureAltitude;
                d_.g.hold_setting = phys::p0;
                set_mode(VerticalMode::Cruise, pt, "cruise level capture");
                break;
            }
            case EventKind::DescentCapture: {
                const Floor f = active_floor(pt);
                if (f.valid) set_hold(f);
                set_mode(VerticalMode::AltitudeHold, pt, "altitude capture");
                break;
            }
            case EventKind::ConfigGate: advance_config(pt); break;
            case EventKind::DragRequired: {
                const bool on_path = path_mode() && d_.g.mode == VerticalMode::Path;
                const DragNeed need = path_mode() ? rejoin_need(pt) : drag_need(pt);
                d_.drag_management = true;
                d_.g.drag_out = true;
                start_linear(d_.spoiler, pt.x[kSpoiler], 1.0, ac_.speedbrake_extend_rate, ac_.speedbrake_retract_rate,
                             pt.t);
                std::ostringstream os;
                os.precision(3);
                if (on_path) {
                    os << "DRAG REQUIRED: speedbrake extend (on the path, " << path_speed_over_target(pt) / kKt
                       << " kt above the target)";
                } else {
                    os << "DRAG REQUIRED: speedbrake extend (" << (path_mode() ? "rejoin the path: " : "") << "needs "
                       << need.required * 6076.12 << " ft/NM, idle " << need.idle * 6076.12 << " ft/NM)";
                }
                log(pt, "drag", os.str());
                break;
            }
            case EventKind::DragReleased: release_drag(pt, "path regained"); break;
            case EventKind::PathUpdate:
                d_.path_refreshed = true;
                build_path(pt, "update before T/D");
                break;
            case EventKind::PathCapture:
                // A capture transient is not a tracking deviation - unless tracking was
                // lost before (a recapture after a path exit), and for 120 s at most.
                d_.path_converging = !d_.path_left;
                d_.path_converging_until = pt.t + 120.0;
                if (d_.g.mode == VerticalMode::Descent) {
                    set_mode(VerticalMode::Path, pt, "path capture from above");
                } else {
                    d_.path_below = false;
                    set_mode(VerticalMode::Path, pt, "path intercept from below");
                }
                break;
            case EventKind::PathDeviation: {
                std::ostringstream os;
                os << "path deviation " << std::lround(path_deviation(pt) / units::ft) << " ft";
                log(pt, "vnav", os.str());
                d_.path_left = true;
                engage_path(pt, os.str());
                break;
            }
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
        r.lat_deg = pt.x[kLat] / units::deg;
        r.lon_deg = geo::wrap180(pt.x[kLon] / units::deg);
        // A fly-by is crossed at its bisector, measured from the path; an explicit
        // gate passage tolerance is geographic (distance from the fix).
        const bool geographic_gate = c.leg_index == gate_leg_ && P_.gate.passage_tolerance.has_value();
        r.miss_distance = c.kind == CrossingKind::FlyByBisector && !geographic_gate
                              ? std::abs(pt.proj.cross_track)
                              : geo::inverse({r.lat_deg, r.lon_deg}, c.position).distance;
        if (c.kind != CrossingKind::HoldPassage) {
            termination_margin(j, leg, pt, r);
            if (is_heading_leg(leg.type)) heading_margin(leg, c.leg_index, pt, r);
        }
        tr_.crossings.push_back(r);
        // A crossing counts only if it happens within the passage tolerance.
        if (!(c.kind == CrossingKind::HoldPassage && c.hold_lap < c.hold_laps)) {
            double tol = leg.corridor_half_width;
            if (c.leg_index == gate_leg_ && P_.gate.passage_tolerance) tol = *P_.gate.passage_tolerance;
            record_margin({"passage." + leg.id, "route", "NM", (tol - r.miss_distance) / units::nm,
                           tolerance_for("NM"), c.leg_index},
                          pt.t);
        }

        // Intermediate fix passage of a hold: decide whether to leave now.
        if (c.kind == CrossingKind::HoldPassage && c.hold_lap < c.hold_laps && leg.hold) {
            const HoldSpec& hs = *leg.hold;
            bool leave = false;
            if (hs.exit == HoldSpec::Exit::Time) {
                leave = pt.t >= hs.exit_time;
            } else if (hs.exit == HoldSpec::Exit::Altitude) {
                leave = ha_altitude_met(leg, pt);  // the same test as the crossing's altitude margins
            }
            log(pt, "hold", "lap " + std::to_string(c.hold_lap) + " at " + c.fix_ident + (leave ? ": exit" : ""));
            d_.next_crossing = j + 1;
            if (!leave) return;
            // Leave the hold: jump along the unrolled circuits to the final passage
            // (the same fix) and evaluate the hold leg's exit crossing there.
            std::size_t jf = j + 1;
            const auto& cr = route_.crossings();
            while (jf + 1 < cr.size() && cr[jf].leg_index == c.leg_index && cr[jf].hold_lap < cr[jf].hold_laps) ++jf;
            d_.segment_hint = route_.segment_at(cr[jf].station + 0.5);
            d_.station_guess = cr[jf].station;
            d_.station_guess_t = pt.t;
            d_.station_rate = 0;
            evaluate(pt);
            on_crossing(jf, pt);
            return;
        }
        // The exit passage of an HA hold: leaving at the lap limit with the altitude
        // unmet is a failed path terminator (always hard, even with soft altitudes).
        if (c.kind == CrossingKind::HoldPassage && leg.hold && leg.hold->exit == HoldSpec::Exit::Altitude) {
            const bool met = ha_altitude_met(leg, pt);
            record_margin({"hold.termination." + leg.id, "termination", "state", met ? 0.0 : -1.0, 0.0, c.leg_index},
                          pt.t);
            if (!met) {
                log(pt, "alert", "HOLD " + c.fix_ident + ": altitude not reached in " + std::to_string(c.hold_laps) +
                                     " laps (hold exit limit)");
            }
        }
        if (c.kind == CrossingKind::HoldPassage && leg.hold && leg.hold->exit == HoldSpec::Exit::Time) {
            record_margin({"hold.exit_time." + leg.id, "time", "s", pt.t - leg.hold->exit_time, tolerance_for("s"),
                           c.leg_index},
                          pt.t);
        }
        log(pt, "crossing", c.fix_ident + " (" + c.leg_id + ")");

        // Each restriction is a box in its own basis, met within its tolerance;
        // a miss also raises the FMS alert with its shortfall.
        auto altitude_margin = [&](const AltitudeWindow& w, const std::string& id) {
            const double h = altitude_in_datum(ctx, w.datum, w.altimeter_setting);
            const double low = w.has_lower() ? h - w.lower : kInf, high = w.has_upper() ? w.upper - h : kInf;
            const double m = std::min(low, high) / units::ft;
            const double tol = std::max(tolerance_for("ft"), w.tolerance / units::ft);
            record_margin({id, "altitude", "ft", m, tol, c.leg_index}, pt.t);
            if (m < -tol) {
                std::ostringstream os;
                os << "UNABLE ALT " << c.fix_ident << ": " << std::lround(-m - tol) << " ft "
                   << (high < low ? "high" : "low") << " (" << w.published << ")";
                log(pt, "alert", os.str());
                alert_text_[id] = os.str();
            }
        };
        auto speed_margin = [&](const SpeedWindow& w, const std::string& id) {
            // The bounds in force at this altitude: CAS below each pair's crossover, Mach above.
            double best = kInf, best_tol = 0;
            const char* best_unit = "kt";
            bool fast = false;
            auto eval = [&](const std::optional<SpeedBound>& b, bool upper) {
                if (!b) return;
                const bool mach = b->basis == airdata::SpeedBasis::Mach;
                const double scale = mach ? 1.0 : kKt;
                const double v = airdata::speed_in_basis(ctx.air, b->basis);
                const double m = (upper ? b->value - v : v - b->value) / scale;
                const char* unit = mach ? "Mach" : "kt";
                const double tol = std::max(tolerance_for(unit), w.tolerance_for(b->basis) / scale);
                // Compare in a common scale (0.01 Mach ~ 6 kt).
                const double score = (m + tol) * (mach ? 600.0 : 1.0);
                const double best_score = (best + best_tol) * (std::string(best_unit) == "Mach" ? 600.0 : 1.0);
                if (best == kInf || score < best_score) {
                    best = m;
                    best_tol = tol;
                    best_unit = unit;
                    fast = upper;
                }
            };
            eval(w.lower_at(ctx.air.p), false);
            eval(w.upper_at(ctx.air.p), true);
            if (best == kInf) return;
            record_margin({id, "speed", best_unit, best, best_tol, c.leg_index}, pt.t);
            if (best < -best_tol) {
                std::ostringstream os;
                os.setf(std::ios::fixed);
                os.precision(std::string(best_unit) == "Mach" ? 3 : 1);
                os << "UNABLE SPD " << c.fix_ident << ": " << (-best - best_tol) << " " << best_unit << " "
                   << (fast ? "fast" : "slow") << " (" << w.published << ")";
                log(pt, "alert", os.str());
                alert_text_[id] = os.str();
            }
        };
        {
            int n = 0;
            // A CA/FA/VA window is the leg's termination (leg.termination margin), not a crossing check.
            for (const AltitudeWindow* w : altitude_windows(leg)) {
                if (has_altitude_termination(leg.type)) break;
                altitude_margin(*w, "alt." + leg.id + (n++ ? "#" + std::to_string(n) : std::string()));
            }
            n = 0;
            for (const SpeedWindow* w : speed_windows(leg)) {
                speed_margin(*w, "speed." + leg.id + (n++ ? "#" + std::to_string(n) : std::string()));
            }
        }
        // Cumulative persistence: a maximum speed (procedure fixes, or any fix when
        // so configured) stays in force afterwards until cleared, in its own basis
        // (a CAS/Mach pair stays a pair); within one basis the tighter cap wins.
        persist_speed_limits(leg, c.leg_index, pt);
        if (leg.rta) {
            const TimeWindow& w = *leg.rta;
            const double m = std::min(w.has_earliest() ? pt.t - w.earliest : kInf, w.has_latest() ? w.latest - pt.t : kInf);
            const double tol = std::max(tolerance_for("s"), w.tolerance);
            record_margin({"rta." + leg.id, "time", "s", m, tol, c.leg_index}, pt.t);
            if (m < -tol) {
                std::ostringstream os;
                os.setf(std::ios::fixed);
                os.precision(1);
                const bool late = w.has_latest() && pt.t > w.latest;
                os << "UNABLE RTA " << c.fix_ident << ": " << (-m - tol) << " s " << (late ? "late" : "early");
                log(pt, "alert", os.str());
                alert_text_["rta." + leg.id] = os.str();
            }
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

        // A climb constraint passed: resume the climb (or a lower ceiling binds next).
        if (!d_.g.descent_started && d_.climb_ceiling_hold && d_.g.mode == VerticalMode::AltitudeHold) {
            const Floor ceil = active_ceiling(pt);
            if (!ceil.valid || ceil.margin > capture_band(pt, ceil.datum, ceil.setting) + 100.0 * units::ft) {
                climb_or_cruise(pt, "climb constraint passed");
            } else {
                set_hold(ceil);
            }
        }
        // Floors may have changed: leave a hold whose constraint is now behind us.
        if (d_.g.descent_started && d_.g.mode == VerticalMode::AltitudeHold && !d_.holding_level && !d_.path_below) {
            const Floor f = active_floor(pt);
            if (!f.valid || f.margin > capture_band(pt, f.datum, f.setting) + 100.0 * units::ft) {
                if (path_mode()) engage_path(pt, "constraint passed");
                else set_mode(VerticalMode::Descent, pt, "constraint passed");
            } else if (f.valid) {
                set_hold(f);
                // Never climb back to a floor in descent: hold the present altitude,
                // measured in the new floor's datum.
                if (f.margin < 0) d_.g.hold_altitude = altitude_in_datum(ctx, f.datum, f.setting);
            }
        }

        // Holding patterns: an HM/HF or timed hold is flown level at the entry
        // altitude (as an FMS holds at the cleared level); an HA hold climbs or
        // descends in the pattern until its altitude is reached. The vertical
        // profile resumes at the hold exit.
        const auto& plan_legs = route_.plan().legs;
        // The hold is the next route crossing's leg (a merged IF can sit in between).
        const auto& crs = route_.crossings();
        const RouteCrossing* nx = j + 1 < crs.size() ? &crs[j + 1] : nullptr;
        if (c.kind != CrossingKind::HoldPassage && nx && nx->kind == CrossingKind::HoldPassage &&
            plan_legs[static_cast<std::size_t>(nx->leg_index)].hold) {
            enter_hold(plan_legs[static_cast<std::size_t>(nx->leg_index)], pt);
        } else if (c.kind == CrossingKind::HoldPassage && d_.holding_level) {
            d_.holding_level = false;  // the exit passage
            if (d_.g.descent_started) {
                if (path_mode()) build_path(pt, "hold exit");  // the path resumes from here
                enter_descent_or_hold(pt);
            } else {
                climb_or_cruise(pt, "hold exit");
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
        if (d_.path && d_.path->descends()) s.path_altitude = d_.path->altitude_at(f.pt.proj.station);
        tr_.samples.push_back(s);
        last_sample_t_ = f.pt.t;
    }

    void record_continuous(const FullEval& f) {
        continuous_margins(f, scratch_margins_);
        for (const auto& m : scratch_margins_) record_margin(m, f.pt.t);
        if (f.pt.ctx.out_of_domain && !tr_.diagnostics.contains("model.table_domain")) {
            tr_.diagnostics.warning("model.table_domain", "an engine or aero table was evaluated outside its domain",
                                    "t=" + std::to_string(f.pt.t));
        }
    }

    void accept(const FullEval& f, bool force_sample) {
        if (d_.path_converging &&
            (std::abs(path_deviation(f.pt)) < 50.0 * units::ft || f.pt.t > d_.path_converging_until)) {
            d_.path_converging = false;
        }
        record_continuous(f);
        if (!terms_.empty()) track_terminations(f.pt);
        track_headings(f);
        if (force_sample || f.pt.t >= last_sample_t_ + S_.sample_interval - 1e-9) sample(f);
        // Note once when the regulatory limit is raised to the minimum clean speed.
        if (!speed_limit_raised_logged_ && prof_.speed_limit_ias > 0 &&
            atmosphere::baro_altitude(f.pt.ctx.air.p, P_.qnh) < prof_.speed_limit_altitude) {
            const double limit = effective_speed_limit_cas(f.pt.ctx, ac_, prof_);
            if (limit > to_cas(f.pt.ctx, ac_, prof_.speed_limit_ias, airdata::SpeedBasis::IAS) + 0.01) {
                speed_limit_raised_logged_ = true;
                std::ostringstream os;
                os.setf(std::ios::fixed);
                os.precision(1);
                os << "speed limit raised to the minimum clean speed + 10 kt: " << limit / kKt << " kt CAS";
                log(f.pt, "speed", os.str());
            }
        }
    }
    bool speed_limit_raised_logged_ = false;

    bool is_active(const EventDef& e) const {
        for (const EventDef& a : active_events()) {
            if (a.kind == e.kind && a.index == e.index) return true;
        }
        return false;
    }

    // Fire every level-triggered event that holds at this instant, refreshing the
    // stage after each, until nothing changes (a stable discrete state).
    void settle(Point& pt) {
        const auto& crossings = route_.crossings();
        for (int iter = 0; iter < 64 && !d_.terminated; ++iter) {
            if (d_.next_crossing < crossings.size() && crossings[d_.next_crossing].station <= pt.proj.station) {
                on_crossing(d_.next_crossing, pt);
            } else {
                bool fired = false;
                for (const EventDef& e : active_events()) {
                    if (e.kind == EventKind::Guard || e.kind == EventKind::Crossing) continue;  // edge-triggered
                    if (event_value(e, pt) >= 0) {
                        fire(e, pt);
                        fired = true;
                        break;
                    }
                }
                if (!fired) return;
            }
            d_.segment_hint = pt.proj.segment;
            d_.station_guess = pt.proj.station;
            d_.station_guess_t = pt.t;
            d_.station_rate = pt.ctx.air.ground_speed;
            evaluate(pt);
        }
    }

    // Interior extremum search between two accepted points (replay mode).
    // Interior extremum search between two accepted points (replay mode): every
    // margin is sampled at quarter-step points; around the lowest sample a
    // parabola through its neighbours locates an interior minimum, which is then
    // evaluated exactly (re-integrated) and recorded.
    void extremum_search(const Point& a, const Point& b) {
        const double h = b.t - a.t;
        if (h <= 1e-6) return;
        constexpr int kParts = 4;
        auto at = [&](double tau) {
            Point p;
            p.t = a.t + tau;
            p.x = integrate(a.t, a.x, tau);
            evaluate(p);
            return full(p);
        };
        std::array<std::vector<MarginSample>, kParts + 1> ms;
        std::array<double, kParts + 1> ts{};
        continuous_margins(full(a), ms[0]);
        ts[0] = a.t;
        for (int k = 1; k < kParts; ++k) {
            const FullEval f = at(h * k / kParts);
            continuous_margins(f, ms[static_cast<std::size_t>(k)]);
            ts[static_cast<std::size_t>(k)] = f.pt.t;
        }
        continuous_margins(full(b), ms[kParts]);
        ts[kParts] = b.t;
        auto find = [](const std::vector<MarginSample>& v, std::string_view id) -> const MarginSample* {
            for (const auto& s : v) {
                if (s.id == id) return &s;
            }
            return nullptr;
        };
        // Every interior sample is recorded, including margins that are inactive
        // at the left end (gear starting to extend, a speed-limit band entered
        // and left inside the step): a sampled violation is never discarded.
        for (int k = 1; k < kParts; ++k) {
            for (const auto& s : ms[static_cast<std::size_t>(k)]) {
                if (!find(ms[0], s.id)) record_margin(s, ts[static_cast<std::size_t>(k)]);
            }
        }
        for (const auto& s0 : ms[0]) {
            std::array<const MarginSample*, kParts + 1> v{};
            bool complete = true;
            for (int k = 0; k <= kParts; ++k) {
                v[static_cast<std::size_t>(k)] = k == 0 ? &s0 : find(ms[static_cast<std::size_t>(k)], s0.id);
                if (!v[static_cast<std::size_t>(k)]) complete = false;
            }
            for (int k = 1; k < kParts; ++k) {
                if (v[static_cast<std::size_t>(k)]) record_margin(*v[static_cast<std::size_t>(k)], ts[static_cast<std::size_t>(k)]);
            }
            if (!complete) continue;
            int kmin = 1;
            for (int k = 1; k < kParts; ++k) {
                if (v[static_cast<std::size_t>(k)]->value < v[static_cast<std::size_t>(kmin)]->value) kmin = k;
            }
            const double ya = v[static_cast<std::size_t>(kmin - 1)]->value;
            const double yb = v[static_cast<std::size_t>(kmin)]->value;
            const double yc = v[static_cast<std::size_t>(kmin + 1)]->value;
            const double d = h / kParts;
            const double curv = ya - 2.0 * yb + yc;
            if (curv <= 0.0) continue;
            const double offset = 0.5 * d * (ya - yc) / curv;  // from the middle sample
            if (std::abs(offset) >= d) continue;
            const double predicted = yb - 0.25 * (ya - yc) * offset / d;
            const std::size_t slot = margin_slot(s0);
            const double running = slot == std::string::npos ? kInf : tr_.margins[slot].margin;
            if (predicted < yb - 0.1 * s0.tolerance && predicted < running + s0.tolerance) {
                const FullEval fx = at(h * kmin / kParts + offset);
                std::vector<MarginSample> mx;
                continuous_margins(fx, mx);
                if (const MarginSample* sx = find(mx, s0.id)) record_margin(*sx, fx.pt.t);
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
            case EventKind::PathUpdate: return 1;
            case EventKind::PathCapture: return 4;
            case EventKind::PathDeviation: return 4;
        }
        return 9;
    }
};

Trajectory Engine::run() {
    Point cur;
    if (!start(cur)) return tr_;
    loop(cur, nullptr);
    return finish(cur);
}

bool Engine::start(Point& cur) {
    wall0_ = std::chrono::steady_clock::now();
    tr_.epoch_unix = P_.epoch_unix;
    tr_.integrator = S_.integrator == IntegratorKind::RK4 ? "RK4 (event-aligned)" : "Dormand-Prince 5(4) adaptive";
    tr_.model_version = ac_.id + "@" + ac_.version;
    tr_.weather_version = wx_.version();

    const auto x0 = make_initial_state(P_, tr_.diagnostics);
    if (!x0) {
        tr_.status = RunStatus::InvalidInitialState;
        tr_.status_detail = tr_.diagnostics.first_error() ? tr_.diagnostics.first_error()->message : "invalid";
        return false;
    }
    if (prof_.config_sequence >= 0 && !seq_ && !P_.config_sequences.empty()) {
        tr_.diagnostics.error("profile.sequence", "configuration sequence index out of range", "profile");
    }
    cur = Point{};
    cur.t = P_.initial.elapsed;
    tr_.t_start = cur.t;
    cur.x = *x0;
    tr_.mass_start = cur.x[kMass];
    {
        // Locate the start along the whole route (it may be anywhere on it). A
        // station hint picks among equally near occurrences (holding laps).
        PathProjection p0 = route_.nearest(P_.initial.position);
        if (std::isfinite(P_.initial.station_hint)) {
            const PathProjection ph = route_.project(P_.initial.position, route_.segment_at(P_.initial.station_hint),
                                                     P_.initial.station_hint);
            if (std::abs(ph.cross_track) <= std::abs(p0.cross_track) + 50.0 &&
                std::abs(ph.station - P_.initial.station_hint) < 2.0 * units::nm) {
                p0 = ph;
            }
        }
        d_.segment_hint = p0.segment;
        d_.station_guess = p0.station;
        d_.station_guess_t = cur.t;
        d_.station_rate = 0;
    }
    evaluate(cur);
    d_.segment_hint = cur.proj.segment;
    d_.station_guess = cur.proj.station;
    d_.station_guess_t = cur.t;
    d_.station_rate = cur.ctx.air.ground_speed;
    evaluate(cur);

    // Initial discrete state.
    d_.flap = Motion{cur.x[kFlap], 0, cur.x[kFlap], kInf, false};
    d_.gear = Motion{cur.x[kGear], 0, cur.x[kGear], kInf, false};
    d_.spoiler = Motion{cur.x[kSpoiler], 0, cur.x[kSpoiler], kInf, false};
    const auto& crossings = route_.crossings();
    while (d_.next_crossing < crossings.size() && crossings[d_.next_crossing].station < cur.proj.station - 1.0) {
        // Not evaluated, but its continuing effect (a persisting speed limit, or
        // a fix that clears them) is in force at the start.
        const RouteCrossing& c = crossings[d_.next_crossing];
        log(cur, "crossing", c.fix_ident + " behind initial position (not evaluated)");
        if (c.kind != CrossingKind::HoldPassage) {
            persist_speed_limits(route_.plan().legs[static_cast<std::size_t>(c.leg_index)], c.leg_index, cur);
        }
        ++d_.next_crossing;
    }
    while (d_.next_speed_constraint < speed_constraints_.size() &&
           speed_constraints_[d_.next_speed_constraint].station < cur.proj.station - 1.0) {
        ++d_.next_speed_constraint;
    }
    guidance_inputs();
    log(cur, "start", format_utc(P_.epoch_unix + cur.t));
    if (path_mode()) {
        // The FMS path from the start state; within the update distance it is final.
        build_path(cur, "start");
        if (d_.path && d_.path->descends() && cur.proj.station >= d_.path->tod_station - kPathRefreshDistance) {
            d_.path_refreshed = true;
        }
    }
    if (cur.proj.station >= tod_station() || P_.initial.descending) {
        d_.g.descent_started = true;
        d_.g.mode = VerticalMode::Cruise;  // forces a logged transition below
        log(cur, "phase", P_.initial.descending ? "top of descent (descending at the start)"
                                                : "top of descent (at or before the start)");
        enter_descent_or_hold(cur);
    } else {
        // Climb, cruise, or level at a climb constraint that binds first.
        climb_or_cruise(cur, "start");
    }
    {
        // A start inside a holding pattern takes the hold's vertical behaviour. Laps
        // share geometry, so the lap is the nearest occurrence along the route.
        const RouteSegment& seg0 = route_.segments()[static_cast<std::size_t>(cur.proj.segment)];
        if ((seg0.role == "hold" || seg0.role == "hold-entry") && seg0.leg_index >= 0) {
            enter_hold(route_.plan().legs[static_cast<std::size_t>(seg0.leg_index)], cur);
            tr_.diagnostics.info("initial.in_hold",
                                 "the start lies inside the hold at " +
                                     route_.plan().legs[static_cast<std::size_t>(seg0.leg_index)].fix_ident +
                                     "; its lap is taken as the nearest occurrence along the route",
                                 "initial");
        }
    }
    // A speedbrake already out at the start (a restart, or a declared state) is
    // either managed drag (descending with automatic speedbrake: retracted by the
    // usual release logic) or retracted now; it is never left without an owner.
    if (cur.x[kSpoiler] > 1e-9 && !d_.drag_management) {
        const bool mode_ok = d_.g.mode == VerticalMode::Descent || (path_mode() && d_.g.mode == VerticalMode::Path);
        if (prof_.automatic_speedbrake && d_.g.descent_started && mode_ok) {
            d_.drag_management = true;
            d_.g.drag_out = true;
            start_linear(d_.spoiler, cur.x[kSpoiler], 1.0, ac_.speedbrake_extend_rate, ac_.speedbrake_retract_rate,
                         cur.t);
            log(cur, "drag", "speedbrake out at the start: managed drag");
        } else {
            release_drag(cur, "out at the start");
        }
    }
    for (int k = 0; k < kGuardCount; ++k) d_.guard_violated[static_cast<std::size_t>(k)] = guard_value(k, cur) < 0;
    accept(full(cur), true);
    // A crossing within 1 m ahead of the start position counts as at the start.
    if (d_.next_crossing < crossings.size() && std::abs(crossings[d_.next_crossing].station - cur.proj.station) <= 1.0) {
        on_crossing(d_.next_crossing, cur);
    }
    // Admissibility pass: everything already true at t = 0 (past the deceleration
    // onset, inside a capture band, drag required, no usable fuel, ...).
    settle(cur);
    if (!d_.terminated) accept(full(cur), true);
    progress_t_ = cur.t;
    progress_s_ = cur.proj.station;
    return true;
}

void Engine::loop(Point& cur, const CommitHook* hook) {
    while (!d_.terminated) {
        if (cur.t - P_.initial.elapsed >= S_.max_duration) {
            tr_.status = RunStatus::TimeLimit;
            tr_.status_detail = "maximum duration reached before the gate";
            log(cur, "terminate", "time limit");
            break;
        }
        if (S_.max_wall_time < kInf && (tr_.steps & 63) == 0 &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0_).count() > S_.max_wall_time) {
            tr_.status = RunStatus::TimeLimit;
            tr_.status_detail = "wall-clock limit reached before the gate";
            log(cur, "terminate", "wall-clock limit");
            break;
        }
        // Step size.
        double h = S_.integrator == IntegratorKind::RK4
                       ? (d_.g.descent_started || d_.g.decel_started ? S_.step_terminal : S_.step_enroute)
                       : h_adaptive_;
        h = std::min(h, P_.initial.elapsed + S_.max_duration - cur.t);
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
                // A non-finite error estimate (NaN state or weather) is a rejection
                // with the largest reduction, never an acceptance.
                const double factor = !std::isfinite(err) ? 0.2
                                      : err > 0          ? std::clamp(0.9 * std::pow(err, -0.2), 0.2, 5.0)
                                                         : 5.0;
                if (err <= 1.0) {
                    h_adaptive_ = std::min(h * factor, S_.max_step);
                    break;
                }
                h *= std::max(factor, 0.2);
                scheduled = false;
                if (h < 1e-4) {
                    // Never commit a rejected state: stop explicitly instead.
                    tr_.status = RunStatus::IntegrationFailure;
                    tr_.status_detail = "error-controlled step rejected at the minimum step size";
                    tr_.diagnostics.error("integration.step", tr_.status_detail, "t=" + std::to_string(cur.t));
                    log(cur, "terminate", "integration failure");
                    d_.terminated = true;
                    break;
                }
            }
            if (d_.terminated) break;
        }
        nxt.t = cur.t + h;
        evaluate(nxt);

        // State events.
        const EventList events = active_events();
        std::array<double, kMaxEvents> v0{};
        for (std::size_t i = 0; i < events.size(); ++i) v0[i] = event_value(events[i], cur);
        std::array<std::size_t, kMaxEvents> crossed{};
        std::size_t n_crossed = 0;
        for (std::size_t i = 0; i < events.size(); ++i) {
            if (v0[i] < 0 && event_value(events[i], nxt) >= 0) crossed[n_crossed++] = i;
        }
        if (n_crossed > 0) {
            Point best = nxt;
            for (std::size_t q = 0; q < n_crossed; ++q) {
                const std::size_t i = crossed[q];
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
        d_.station_guess_t = cur.t;
        d_.station_rate = cur.ctx.air.ground_speed;
    d_.station_guess_t = cur.t;
    d_.station_rate = cur.ctx.air.ground_speed;

        // Events that happened at this time.
        std::array<std::pair<int, EventDef>, kMaxEvents> fired{};
        std::size_t n_fired = 0;
        for (std::size_t i = 0; i < events.size(); ++i) {
            if (v0[i] < 0 && event_value(events[i], cur) >= 0) fired[n_fired++] = {event_priority(events[i].kind), events[i]};
        }
        const bool any_event = scheduled || n_fired > 0;
        // Commit the pre-event side of the boundary: margins under the discrete
        // state that governed the step (e.g. VLO while the gear was still moving).
        if (any_event) record_continuous(full(cur));
        if (scheduled) {
            actuator_arrivals(cur);
            evaluate(cur);
        }
        // Fire in priority order; each is re-validated against the state left by
        // the ones before it (eligibility and sign), then the stage is refreshed.
        std::stable_sort(fired.begin(), fired.begin() + static_cast<std::ptrdiff_t>(n_fired),
                         [](const auto& a, const auto& b) { return a.first < b.first; });
        for (std::size_t q = 0; q < n_fired; ++q) {
            const auto& fe = fired[q];
            if (d_.terminated) break;
            if (!is_active(fe.second) || event_value(fe.second, cur) < 0) continue;
            fire(fe.second, cur);
            d_.segment_hint = cur.proj.segment;
            d_.station_guess = cur.proj.station;
            d_.station_guess_t = cur.t;
            d_.station_rate = cur.ctx.air.ground_speed;
        d_.station_guess_t = cur.t;
        d_.station_rate = cur.ctx.air.ground_speed;
    d_.station_guess_t = cur.t;
    d_.station_rate = cur.ctx.air.ground_speed;
            evaluate(cur);
        }
        // Anything now true at this instant (passed crossings, captures, gates,
        // drag management, TOD/deceleration after a hold exit) fires to a fixed point.
        if (any_event) settle(cur);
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
        // A committed step: the whole engine plus `cur` determines the rest of the run.
        if (hook && !d_.terminated) (*hook)(*this, cur);
    }
}

Trajectory Engine::finish(Point& cur) {
    // Endpoint accounting.
    tr_.t_end = cur.t;
    tr_.mass_end = cur.x[kMass];
    tr_.fuel_used = tr_.mass_start - tr_.mass_end;
    tr_.objective = tr_.fuel_used + P_.time_cost * (tr_.t_end - P_.initial.elapsed);
    const double fuel_left = tr_.mass_end - P_.initial.zero_fuel_mass;
    record_margin({"fuel.reserve", "fuel", "kg",
                   fuel_left - P_.reserve.burn_gate_to_landing - P_.reserve.final_reserve, 0.1, gate_leg_},
                  cur.t);
    if (P_.gate.landing) {
        record_margin({"mass.landing", "mass", "kg", ac_.mlw - (tr_.mass_end - P_.reserve.burn_gate_to_landing), 0.1,
                       gate_leg_},
                      cur.t);
    }
    if (tr_.status != RunStatus::ReachedGate) {
        record_margin({"gate.reached", "termination", "state", -1.0, 0.0, gate_leg_}, cur.t);
    }
    // Soft constraints missed: penalty w (s^2 + a s) per miss, and the UNABLE list.
    const SoftConstraintPolicy& sp = P_.soft;
    for (const MarginRecord& m : tr_.margins) {
        if (!m.soft || m.met()) continue;
        double s = m.slack(), w = 0, a = 0;
        const char* what = "";
        if (m.id.rfind("rta.", 0) == 0) {
            w = sp.w_time, a = sp.a_time, what = "RTA";
        } else if (m.kind == "altitude") {
            w = sp.w_altitude, a = sp.a_altitude, what = "ALT";
        } else {
            if (m.unit == "Mach") s *= 600.0;  // 0.01 Mach ~ 6 kt
            w = sp.w_speed, a = sp.a_speed, what = "SPD";
        }
        tr_.penalty += w * (s * s + a * s);
        if (const auto it = alert_text_.find(m.id); it != alert_text_.end()) {
            tr_.unable.push_back(it->second);
        } else {
            std::ostringstream os;
            os.setf(std::ios::fixed);
            os.precision(m.unit == "Mach" ? 3 : 1);
            os << "UNABLE " << what << " " << m.leg_id << ": " << m.slack() << " " << m.unit << " beyond " << m.id;
            tr_.unable.push_back(os.str());
        }
    }
    tr_.objective += tr_.penalty;
    tr_.wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0_).count();
    return tr_;
}

}  // namespace

Trajectory simulate(const Problem& problem, const ProfileParams& profile, const SimSettings& settings) {
    Engine engine(problem, profile, settings);
    return engine.run();
}

// ---------------------------------------------------------------------------
// Prefix cache

namespace {

// Every schedule field except the two decision stations. Keep in sync with
// ProfileParams: a field missing here would let different schedules share a
// prefix.
bool same_except_stations(const ProfileParams& a, const ProfileParams& b) {
    return a.cruise_pressure_altitude == b.cruise_pressure_altitude && a.cruise_mach == b.cruise_mach &&
           a.climb_cas == b.climb_cas && a.climb_mach == b.climb_mach && a.descent_cas == b.descent_cas &&
           a.descent_mach == b.descent_mach && a.config_sequence == b.config_sequence &&
           a.approach_ias == b.approach_ias && a.placard_margin == b.placard_margin &&
           a.speed_limit_ias == b.speed_limit_ias && a.speed_limit_altitude == b.speed_limit_altitude &&
           a.persist_procedure_speed_limits == b.persist_procedure_speed_limits &&
           a.persist_all_speed_limits == b.persist_all_speed_limits &&
           a.automatic_speedbrake == b.automatic_speedbrake && a.descent_mode == b.descent_mode &&
           a.path_speed_band == b.path_speed_band;
}

// Path mode: the TOD and deceleration onset come from the path, and the descent
// schedule (descent CAS/Mach) acts only through the path and the descent - except
// that the cruise below the crossover is capped by max(climb CAS, descent CAS).
// Schedules equal in everything else share the prefix up to their first decision
// station (Engine::decision_station).
bool same_path_family(const ProfileParams& a, const ProfileParams& b) {
    ProfileParams x = a, y = b;
    x.tod_station = y.tod_station = 0;
    x.decel_station = y.decel_station = 0;
    // That cap never binds when the cruise Mach's CAS, 2000 ft below the cruise level
    // (the lowest a cruise is held at), is under the climb CAS: then every descent CAS
    // flies the same cruise.
    auto cruise_cap = [](const ProfileParams& p) {
        const double mach_cas = airdata::cas_from_mach(
            p.cruise_mach, atmosphere::isa_pressure(p.cruise_pressure_altitude - 2000 * units::ft));
        return mach_cas < p.climb_cas ? 0.0 : std::max(p.climb_cas, p.descent_cas);
    };
    x.descent_cas = y.descent_cas = cruise_cap(a);
    if (cruise_cap(b) != x.descent_cas) return false;
    x.descent_mach = y.descent_mach = 0;
    return same_except_stations(x, y);
}

}  // namespace

struct RolloutCache::Impl {
    const Problem& problem;
    SimSettings settings;
    double spacing;
    std::size_t max_families;
    std::vector<double> ceiling_stations;  // crossings with an "at or below" window, in station order
    Stats stats;
    long clock = 0;

    struct Snapshot {
        Engine engine;
        Point cur;
        double station;
    };
    struct Family {
        ProfileParams key;
        int ceilings = 0;  // climb constraints in force (those before the TOD)
        std::vector<Snapshot> snaps;  // increasing station
        std::vector<std::pair<ProfileParams, Trajectory>> results;
        long last_use = 0;
    };
    std::vector<Family> families;

    Impl(const Problem& p, const SimSettings& s, double sp, std::size_t mf)
        : problem(p), settings(s), spacing(sp), max_families(mf) {
        const auto& legs = p.route.plan().legs;
        for (const RouteCrossing& c : p.route.crossings()) {
            for (const AltitudeWindow* w : altitude_windows(legs[static_cast<std::size_t>(c.leg_index)])) {
                if (w->has_upper()) {
                    ceiling_stations.push_back(c.station);
                    break;
                }
            }
        }
        if (p.gate.altitude && p.gate.altitude->has_upper()) {
            const int g = p.gate.leg_index >= 0 ? p.gate.leg_index : static_cast<int>(legs.size()) - 1;
            if (const RouteCrossing* gc = p.route.crossing_for_leg(g)) ceiling_stations.push_back(gc->station);
        }
        std::sort(ceiling_stations.begin(), ceiling_stations.end());
    }

    int ceilings_before(double tod) const {
        return static_cast<int>(std::lower_bound(ceiling_stations.begin(), ceiling_stations.end(), tod) -
                                ceiling_stations.begin());
    }

    Family& family_for(const ProfileParams& p, double tod) {
        const int c = ceilings_before(tod);
        const bool path = p.descent_mode == DescentMode::Path;
        for (Family& f : families) {
            if (f.ceilings == c && (path ? same_path_family(f.key, p) : same_except_stations(f.key, p))) return f;
        }
        if (families.size() >= max_families) {  // evict the least recently used
            auto lru = std::min_element(families.begin(), families.end(),
                                        [](const Family& a, const Family& b) { return a.last_use < b.last_use; });
            families.erase(lru);
        }
        families.push_back(Family{p, c, {}, {}, 0});
        return families.back();
    }
};

RolloutCache::RolloutCache(const Problem& problem, const SimSettings& settings, double spacing,
                           std::size_t max_families)
    : impl_(std::make_unique<Impl>(problem, settings, spacing, max_families)) {}

RolloutCache::~RolloutCache() = default;

const RolloutCache::Stats& RolloutCache::stats() const { return impl_->stats; }

Trajectory RolloutCache::simulate(const ProfileParams& profile, double max_wall_time) {
    Impl& I = *impl_;
    if (profile.descent_mode == DescentMode::Path) {
        // Path mode: the TOD and deceleration onset come from the start path, so a
        // fresh engine is started first (it builds that path); a snapshot before its
        // first decision station is then resumed with it.
        SimSettings settings = I.settings;
        settings.max_wall_time = std::min(settings.max_wall_time, max_wall_time);
        Engine probe(I.problem, profile, settings);
        Point c0;
        if (!probe.start(c0)) return Engine(I.problem, profile, settings).run();
        const double decision = probe.decision_station();
        Impl::Family& fam = I.family_for(profile, probe.tod_station());
        fam.last_use = ++I.clock;
        for (const auto& [params, result] : fam.results) {
            if (params.descent_cas == profile.descent_cas && params.descent_mach == profile.descent_mach) {
                ++I.stats.exact_hits;
                I.stats.skipped_time += result.t_end - I.problem.initial.elapsed;
                return result;
            }
        }
        const Impl::Snapshot* from = nullptr;
        for (const Impl::Snapshot& s : fam.snaps) {
            if (s.station < decision - 1.0) from = &s;
        }
        std::optional<Engine> engine;
        Point cur;
        if (from) {
            engine.emplace(from->engine);
            engine->resume_with(profile, settings.max_wall_time, probe);
            cur = from->cur;
            ++I.stats.prefix_hits;
            I.stats.skipped_time += cur.t - I.problem.initial.elapsed;
        } else {
            engine.emplace(std::move(probe));
            engine->rebind();
            cur = c0;
            ++I.stats.misses;
        }
        const double t_resume = cur.t;
        double next = fam.snaps.empty() ? cur.proj.station + I.spacing : fam.snaps.back().station + I.spacing;
        const Engine::CommitHook hook = [&](const Engine& e, const Point& p) {
            if (p.proj.station >= next && p.proj.station < decision - 1.0) {
                fam.snaps.push_back(Impl::Snapshot{e, p, p.proj.station});
                next = p.proj.station + I.spacing;
            }
        };
        engine->loop(cur, &hook);
        Trajectory t = engine->finish(cur);
        I.stats.flown_time += t.t_end - t_resume;
        if (t.status != RunStatus::TimeLimit) fam.results.push_back({profile, t});
        return t;
    }
    Impl::Family& fam = I.family_for(profile, profile.tod_station);
    fam.last_use = ++I.clock;
    // Exact repeat.
    for (const auto& [params, result] : fam.results) {
        if (params.tod_station == profile.tod_station && params.decel_station == profile.decel_station) {
            ++I.stats.exact_hits;
            I.stats.skipped_time += result.t_end - I.problem.initial.elapsed;
            return result;
        }
    }
    // The first decision station: everything before it is shared.
    const double decision = std::min(profile.tod_station, profile.decel_station);
    const Impl::Snapshot* from = nullptr;
    for (const Impl::Snapshot& s : fam.snaps) {
        if (s.station < decision - 1.0) from = &s;
    }
    SimSettings settings = I.settings;
    settings.max_wall_time = std::min(settings.max_wall_time, max_wall_time);
    std::optional<Engine> engine;
    Point cur;
    if (from) {
        engine.emplace(from->engine);
        engine->resume_with(profile, settings.max_wall_time);
        cur = from->cur;
        ++I.stats.prefix_hits;
        I.stats.skipped_time += cur.t - I.problem.initial.elapsed;
    } else {
        engine.emplace(I.problem, profile, settings);
        if (!engine->start(cur)) return engine->run();  // invalid initial state: report it as a plain run does
        ++I.stats.misses;
    }
    const double t_resume = cur.t;
    // Record snapshots further along this prefix, `spacing` apart, strictly
    // before this schedule's first decision station.
    double next = fam.snaps.empty() ? cur.proj.station + I.spacing : fam.snaps.back().station + I.spacing;
    const Engine::CommitHook hook = [&](const Engine& e, const Point& p) {
        if (p.proj.station >= next && p.proj.station < decision - 1.0) {
            fam.snaps.push_back(Impl::Snapshot{e, p, p.proj.station});
            next = p.proj.station + I.spacing;
        }
    };
    engine->loop(cur, &hook);
    Trajectory t = engine->finish(cur);
    I.stats.flown_time += t.t_end - t_resume;
    if (t.status != RunStatus::TimeLimit) fam.results.push_back({profile, t});
    return t;
}

ReplayReport replay(const Problem& problem, const ProfileParams& profile, const Trajectory& candidate,
                    const ReplayTolerances& tol, const SimSettings* rollout) {
    // Same behaviour (guidance gains, durations, ...) as the rollout being
    // verified; only the numerics change: an independent adaptive integrator and
    // interior sampling of every margin.
    SimSettings s = rollout ? *rollout : SimSettings{};
    s.integrator = IntegratorKind::DormandPrince45;
    s.rel_tol = tol.rel_tol;
    s.max_step = tol.max_step;
    s.verify_extrema = true;
    s.record_samples = true;
    s.sample_interval = 10.0;
    ReplayReport rep;
    rep.replay = simulate(problem, profile, s);
    rep.resolution = tol.max_step / 4.0;
    rep.verification_note =
        "margins sampled at accepted steps, events, quarter-step interior points and parabolic extrema; "
        "an excursion shorter than about " + std::to_string(rep.resolution) +
        " s between samples can be missed (sampled check, not an interval bound)";
    // Ordered, one-to-one crossing identities.
    bool same_sequence = rep.replay.crossings.size() == candidate.crossings.size();
    for (std::size_t i = 0; same_sequence && i < candidate.crossings.size(); ++i) {
        const CrossingRecord& c = candidate.crossings[i];
        const CrossingRecord& r = rep.replay.crossings[i];
        if (r.leg_index != c.leg_index || r.fix != c.fix || r.kind != c.kind) {
            same_sequence = false;
            break;
        }
        rep.max_crossing_time_error = std::max(rep.max_crossing_time_error, std::abs(r.t - c.t));
    }
    rep.fuel_error = std::abs(rep.replay.fuel_used - candidate.fuel_used);
    const double fuel_tol = std::max(tol.fuel_absolute, tol.fuel_fraction * candidate.fuel_used);
    // A candidate carrying slack on soft constraints is accepted only if replay
    // reproduces each shortfall (no new misses, same size within tolerance).
    // Over the union of soft margin ids (ids carry their unit): met vs missed must
    // agree (a zero-slack candidate cannot replay with a miss, nor the reverse),
    // and shortfalls must agree within the slack tolerance.
    std::string slack_disagreement;
    auto check_soft = [&](const MarginRecord& any_rec) {
        if (!slack_disagreement.empty() || !any_rec.soft) return;
        const MarginRecord* c = candidate.margin(any_rec.id);
        const MarginRecord* r = rep.replay.margin(any_rec.id);
        if ((c && r && c->unit != r->unit)) {
            slack_disagreement = any_rec.id + " (unit)";
            return;
        }
        const double sc = c ? c->slack() : 0.0, sr = r ? r->slack() : 0.0;
        const double t = any_rec.kind == "time"       ? tol.slack_time
                         : any_rec.kind == "altitude" ? tol.slack_altitude
                         : any_rec.unit == "Mach"     ? tol.slack_speed / 600.0
                                                      : tol.slack_speed;
        if ((sc > 0.0) != (sr > 0.0) || std::abs(sr - sc) > t) slack_disagreement = any_rec.id;
    };
    for (const MarginRecord& m : rep.replay.margins) check_soft(m);
    for (const MarginRecord& m : candidate.margins) check_soft(m);
    if (!candidate.feasible()) {
        rep.reason = "the candidate itself violates constraints";
    } else if (!rep.replay.reached_gate()) {
        rep.reason = "replay did not reach the gate: " + rep.replay.status_detail;
    } else if (!rep.replay.feasible()) {
        const auto v = rep.replay.violations();
        rep.reason = "replay found " + std::to_string(v.size()) + " violated constraint(s), first " +
                     (v.empty() ? std::string() : v.front()->id);
    } else if (!same_sequence) {
        rep.reason = "replay crossed a different sequence of fixes";
    } else if (rep.max_crossing_time_error > tol.crossing_time) {
        rep.reason = "crossing-time disagreement exceeds tolerance";
    } else if (rep.fuel_error > fuel_tol) {
        rep.reason = "fuel disagreement exceeds tolerance";
    } else if (!slack_disagreement.empty()) {
        rep.reason = "replay disagrees on the shortfall of " + slack_disagreement;
    } else {
        rep.accepted = true;
        rep.reason = "accepted";
    }
    return rep;
}

}  // namespace strangetide
