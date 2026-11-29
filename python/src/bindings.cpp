// nanobind Python bindings for strangetide (`strangetide._core`).
//
// Exposes the existing public C++ API without altering core behaviour:
//   - scenario loading (file, JSON string, first-build target) and diagnostics
//   - problem inspection (aircraft, compiled route, legs, restrictions, initial state, gate, reserve, soft policy)
//   - simulate, replay, optimize with GIL released during native work
//   - Trajectory with 1D NumPy arrays for time, coordinates, altitudes, speeds, mass, fuel, thrust, config
//   - simulate_many / optimize_many backed by a deterministic std::thread pool with GIL released
//     and an optional summary-only mode that skips recording/copying per-sample states.

#include <nanobind/nanobind.h>
#include <nanobind/make_iterator.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/string_view.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <atomic>
#include <cfenv>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <exception>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "strangetide/airdata.hpp"
#include "strangetide/atmosphere.hpp"
#include "strangetide/diagnostics.hpp"
#include "strangetide/flight_plan.hpp"
#include "strangetide/geodesy.hpp"
#include "strangetide/guidance.hpp"
#include "strangetide/optimizer.hpp"
#include "strangetide/platform.hpp"
#include "strangetide/report.hpp"
#include "strangetide/route.hpp"
#include "strangetide/scenario.hpp"
#include "strangetide/simulator.hpp"
#include "strangetide/units.hpp"
#include "strangetide/weather.hpp"

namespace nb = nanobind;
using namespace strangetide;

namespace {

using ArrayF64 = nb::ndarray<nb::numpy, double, nb::ndim<1>>;
using ArrayI32 = nb::ndarray<nb::numpy, std::int32_t, nb::ndim<1>>;

template <typename Fn>
ArrayF64 make_1d_f64(std::size_t n, Fn&& fn) {
    auto* data = new double[n];
    for (std::size_t i = 0; i < n; ++i) data[i] = fn(i);
    nb::capsule owner(data, [](void* p) noexcept { delete[] static_cast<double*>(p); });
    return ArrayF64(data, {n}, owner);
}

template <typename Fn>
ArrayI32 make_1d_i32(std::size_t n, Fn&& fn) {
    auto* data = new std::int32_t[n];
    for (std::size_t i = 0; i < n; ++i) data[i] = fn(i);
    nb::capsule owner(data, [](void* p) noexcept { delete[] static_cast<std::int32_t*>(p); });
    return ArrayI32(data, {n}, owner);
}

template <typename MemberFn>
ArrayF64 sample_col(const Trajectory& tr, MemberFn&& fn) {
    return make_1d_f64(tr.samples.size(), [&](std::size_t i) { return fn(tr.samples[i]); });
}

// Lightweight summary returned by batch calls when summary_only=True so sweeps
// never copy or retain per-sample state vectors.
struct TrajectorySummary {
    RunStatus status = RunStatus::ReachedGate;
    std::string status_detail;
    bool reached_gate = false;
    bool feasible = false;
    bool all_met = false;
    double fuel_used = 0;
    double t_end = 0;
    double objective = 0;
    double penalty = 0;
    std::optional<MarginRecord> worst_margin;
    std::vector<std::string> unable;
    long steps = 0;
    long rhs_evaluations = 0;
    long event_localizations = 0;
    double wall_time = 0;
};

TrajectorySummary summarize_trajectory(const Trajectory& tr) {
    TrajectorySummary s;
    s.status = tr.status;
    s.status_detail = tr.status_detail;
    s.reached_gate = tr.reached_gate();
    s.feasible = tr.feasible();
    s.all_met = tr.all_met();
    s.fuel_used = tr.fuel_used;
    s.t_end = tr.t_end;
    s.objective = tr.objective;
    s.penalty = tr.penalty;
    if (const MarginRecord* wm = tr.worst_margin()) s.worst_margin = *wm;
    s.unable = tr.unable;
    s.steps = tr.steps;
    s.rhs_evaluations = tr.rhs_evaluations;
    s.event_localizations = tr.event_localizations;
    s.wall_time = tr.wall_time;
    return s;
}

struct OptimizationSummary {
    OptimizationOutcome outcome = OptimizationOutcome::SearchExhausted;
    std::string reason;
    ProfileParams best;
    RunStatus status = RunStatus::ReachedGate;
    bool feasible = false;
    bool all_met = false;
    bool replay_accepted = false;
    double fuel_used = 0;
    double t_end = 0;
    double objective = 0;
    double penalty = 0;
    double replay_objective = kNaN;
    double baseline_objective = 0;
    double baseline_replay_objective = kNaN;
    std::optional<MarginRecord> worst_margin;
    std::vector<std::string> unable;
    int rollouts = 0;
    int replays = 0;
    double wall_time = 0;
};

OptimizationSummary summarize_optimization(const OptimizationResult& r) {
    OptimizationSummary s;
    s.outcome = r.outcome;
    s.reason = r.reason;
    s.best = r.best;
    s.status = r.trajectory.status;
    s.feasible = r.trajectory.feasible();
    s.all_met = r.trajectory.all_met();
    s.replay_accepted = r.replay.has_value() && r.replay->accepted;
    s.fuel_used = r.trajectory.fuel_used;
    s.t_end = r.trajectory.t_end;
    s.objective = r.trajectory.objective;
    s.penalty = r.trajectory.penalty;
    s.replay_objective = r.replay_objective;
    s.baseline_objective = r.baseline.objective;
    s.baseline_replay_objective = r.baseline_replay_objective;
    if (const MarginRecord* wm = r.trajectory.worst_margin()) s.worst_margin = *wm;
    s.unable = r.unable;
    s.rollouts = r.rollouts;
    s.replays = r.replays;
    s.wall_time = r.wall_time;
    return s;
}

// Deterministic std::thread pool: each job index writes exclusively into out[idx].
template <typename Result, typename WorkerFn>
std::vector<Result> run_thread_pool(std::size_t count, int requested_threads, WorkerFn&& fn) {
    std::vector<Result> out(count);
    if (count == 0) return out;

    unsigned int hw = std::thread::hardware_concurrency();
    if (hw == 0) hw = 1;
    const std::size_t n_threads = std::min<std::size_t>(
        count, requested_threads <= 0 ? static_cast<std::size_t>(hw) : static_cast<std::size_t>(requested_threads));

    if (n_threads <= 1) {
        for (std::size_t i = 0; i < count; ++i) out[i] = fn(i);
        return out;
    }

    // Workers run in the caller's floating-point environment, so a job gives the
    // same bits on any thread (MinGW: its x87-based libm follows the x87
    // precision control, which differs between the main and new threads).
    std::fenv_t caller_env;
    std::fegetenv(&caller_env);
    std::atomic<std::size_t> next{0};
    std::mutex err_mu;
    std::exception_ptr first_err;
    std::vector<std::thread> workers;
    workers.reserve(n_threads);
    for (std::size_t w = 0; w < n_threads; ++w) {
        workers.emplace_back([&]() {
            std::fesetenv(&caller_env);
            try {
                for (;;) {
                    const std::size_t idx = next.fetch_add(1, std::memory_order_relaxed);
                    if (idx >= count) break;
                    out[idx] = fn(idx);
                }
            } catch (...) {
                std::lock_guard<std::mutex> lk(err_mu);
                if (!first_err) first_err = std::current_exception();
            }
        });
    }
    for (auto& th : workers) th.join();
    if (first_err) std::rethrow_exception(first_err);
    return out;
}

struct SimJob {
    const Problem* problem = nullptr;
    ProfileParams profile;
    SimSettings settings;
};

struct OptJob {
    const Problem* problem = nullptr;
    ProfileParams baseline;
    OptimizerSettings settings;
};

// Sample the compiled route centreline and geodesic corridor edges at `step_m`.
nb::dict sample_compiled_route(const CompiledRoute& route, double step_m) {
    const double step = std::max(50.0, step_m);
    std::vector<double> st, lat, lon, az, corr, l_lat, l_lon, r_lat, r_lon;
    std::vector<std::int32_t> leg_idx;

    const auto& segs = route.segments();
    for (std::size_t si = 0; si < segs.size(); ++si) {
        const RouteSegment& seg = segs[si];
        const double len = seg.length();
        const int n = std::max(1, static_cast<int>(std::ceil(len / step)));
        const int start_k = (si == 0) ? 0 : 1;
        for (int k = start_k; k <= n; ++k) {
            const double s = std::min(seg.s_end, seg.s_start + len * (static_cast<double>(k) / static_cast<double>(n)));
            const PathPoint pp = route.point_at(s);
            const geo::DirectResult left = geo::direct(pp.position, geo::wrap360(pp.azimuth_deg - 90.0), seg.corridor_half_width);
            const geo::DirectResult right = geo::direct(pp.position, geo::wrap360(pp.azimuth_deg + 90.0), seg.corridor_half_width);
            st.push_back(s);
            lat.push_back(pp.position.lat_deg);
            lon.push_back(geo::wrap180(pp.position.lon_deg));
            az.push_back(geo::wrap360(pp.azimuth_deg));
            corr.push_back(seg.corridor_half_width);
            l_lat.push_back(left.point.lat_deg);
            l_lon.push_back(geo::wrap180(left.point.lon_deg));
            r_lat.push_back(right.point.lat_deg);
            r_lon.push_back(geo::wrap180(right.point.lon_deg));
            leg_idx.push_back(static_cast<std::int32_t>(seg.leg_index));
        }
    }

    const std::size_t m = st.size();
    nb::dict out;
    out["station"] = make_1d_f64(m, [&](std::size_t i) { return st[i]; });
    out["lat_deg"] = make_1d_f64(m, [&](std::size_t i) { return lat[i]; });
    out["lon_deg"] = make_1d_f64(m, [&](std::size_t i) { return lon[i]; });
    out["azimuth_deg"] = make_1d_f64(m, [&](std::size_t i) { return az[i]; });
    out["corridor_half_width"] = make_1d_f64(m, [&](std::size_t i) { return corr[i]; });
    out["left_lat_deg"] = make_1d_f64(m, [&](std::size_t i) { return l_lat[i]; });
    out["left_lon_deg"] = make_1d_f64(m, [&](std::size_t i) { return l_lon[i]; });
    out["right_lat_deg"] = make_1d_f64(m, [&](std::size_t i) { return r_lat[i]; });
    out["right_lon_deg"] = make_1d_f64(m, [&](std::size_t i) { return r_lon[i]; });
    out["leg_index"] = make_1d_i32(m, [&](std::size_t i) { return leg_idx[i]; });
    return out;
}

}  // namespace

#ifdef STRANGETIDE_PYTHON_NLP
namespace strangetide::python {
void register_nlp(nb::module_& m);  // bindings_nlp.cpp
}
#endif

NB_MODULE(_core, m) {
#if defined(__MINGW32__)
    // MinGW: its x87-based libm follows the x87 precision control, which a
    // MinGW executable sets to extended (_fpreset at start-up) but the MSVC-built
    // Python leaves at double. Match the MinGW CLI, so results agree bit for bit
    // (the thread pool copies this environment into its workers).
    _fpreset();
#endif
    m.doc() = "Native C++20 nanobind extension for strangetide 4D trajectory prediction and optimization.";
    request_full_cpu_performance();
    m.def("request_full_cpu_performance", &request_full_cpu_performance);

    // -----------------------------------------------------------------------
    // Constants / units
    nb::module_ u = m.def_submodule("units", "SI unit conversion factors");
    u.attr("pi") = units::pi;
    u.attr("deg") = units::deg;
    u.attr("ft") = units::ft;
    u.attr("nm") = units::nm;
    u.attr("kt") = units::kt;
    u.attr("fpm") = units::fpm;
    u.attr("lb") = units::lb;
    u.attr("lbf") = units::lbf;
    u.attr("hpa") = units::hpa;
    u.attr("inhg") = units::inhg;
    m.attr("K_INF") = kInf;

    // -----------------------------------------------------------------------
    // Enums
    nb::enum_<Severity>(m, "Severity")
        .value("Info", Severity::Info)
        .value("Warning", Severity::Warning)
        .value("Error", Severity::Error);

    nb::enum_<airdata::SpeedBasis>(m, "SpeedBasis")
        .value("IAS", airdata::SpeedBasis::IAS)
        .value("CAS", airdata::SpeedBasis::CAS)
        .value("EAS", airdata::SpeedBasis::EAS)
        .value("TAS", airdata::SpeedBasis::TAS)
        .value("Mach", airdata::SpeedBasis::Mach)
        .value("GroundSpeed", airdata::SpeedBasis::GroundSpeed);

    nb::enum_<LegType>(m, "LegType")
        .value("IF", LegType::IF)
        .value("TF", LegType::TF)
        .value("RF", LegType::RF)
        .value("CF", LegType::CF)
        .value("DF", LegType::DF)
        .value("FA", LegType::FA)
        .value("FC", LegType::FC)
        .value("FD", LegType::FD)
        .value("FM", LegType::FM)
        .value("CA", LegType::CA)
        .value("CD", LegType::CD)
        .value("CI", LegType::CI)
        .value("CR", LegType::CR)
        .value("VA", LegType::VA)
        .value("VD", LegType::VD)
        .value("VI", LegType::VI)
        .value("VM", LegType::VM)
        .value("VR", LegType::VR)
        .value("AF", LegType::AF)
        .value("HA", LegType::HA)
        .value("HF", LegType::HF)
        .value("HM", LegType::HM)
        .value("PI", LegType::PI)
        .value("Unknown", LegType::Unknown);

    nb::enum_<AltitudeDatum>(m, "AltitudeDatum")
        .value("PressureAltitude", AltitudeDatum::PressureAltitude)
        .value("Qnh", AltitudeDatum::Qnh)
        .value("Msl", AltitudeDatum::Msl)
        .value("Ellipsoidal", AltitudeDatum::Ellipsoidal);

    nb::enum_<TurnDirection>(m, "TurnDirection")
        .value("NONE", TurnDirection::None)
        .value("Left", TurnDirection::Left)
        .value("Right", TurnDirection::Right);

    nb::enum_<ConstraintForm>(m, "ConstraintForm")
        .value("At", ConstraintForm::At)
        .value("AtOrAbove", ConstraintForm::AtOrAbove)
        .value("AtOrBelow", ConstraintForm::AtOrBelow)
        .value("Between", ConstraintForm::Between);

    nb::enum_<HoldSpec::Exit>(m, "HoldExit")
        .value("Laps", HoldSpec::Exit::Laps)
        .value("Time", HoldSpec::Exit::Time)
        .value("Altitude", HoldSpec::Exit::Altitude);

    nb::enum_<SegmentKind>(m, "SegmentKind")
        .value("Geodesic", SegmentKind::Geodesic)
        .value("Arc", SegmentKind::Arc);

    nb::enum_<CrossingKind>(m, "CrossingKind")
        .value("FixPassage", CrossingKind::FixPassage)
        .value("FlyByBisector", CrossingKind::FlyByBisector)
        .value("RouteEnd", CrossingKind::RouteEnd)
        .value("HoldPassage", CrossingKind::HoldPassage);

    nb::enum_<VerticalMode>(m, "VerticalMode")
        .value("Climb", VerticalMode::Climb)
        .value("Cruise", VerticalMode::Cruise)
        .value("Descent", VerticalMode::Descent)
        .value("AltitudeHold", VerticalMode::AltitudeHold)
        .value("Path", VerticalMode::Path);

    nb::enum_<DescentMode>(m, "DescentMode")
        .value("Path", DescentMode::Path)
        .value("Speed", DescentMode::Speed);

    nb::enum_<ConfigStep::Kind>(m, "ConfigStepKind")
        .value("Flap", ConfigStep::Kind::Flap)
        .value("GearDown", ConfigStep::Kind::GearDown)
        .value("SpeedbrakeExtend", ConfigStep::Kind::SpeedbrakeExtend)
        .value("SpeedbrakeRetract", ConfigStep::Kind::SpeedbrakeRetract);

    nb::enum_<IntegratorKind>(m, "IntegratorKind")
        .value("RK4", IntegratorKind::RK4)
        .value("DormandPrince45", IntegratorKind::DormandPrince45);

    nb::enum_<RunStatus>(m, "RunStatus")
        .value("ReachedGate", RunStatus::ReachedGate)
        .value("FuelExhausted", RunStatus::FuelExhausted)
        .value("TimeLimit", RunStatus::TimeLimit)
        .value("NoProgress", RunStatus::NoProgress)
        .value("InvalidInitialState", RunStatus::InvalidInitialState)
        .value("IntegrationFailure", RunStatus::IntegrationFailure);

    nb::enum_<OptimizationOutcome>(m, "OptimizationOutcome")
        .value("VerifiedFeasible", OptimizationOutcome::VerifiedFeasible)
        .value("VerifiedWithSlack", OptimizationOutcome::VerifiedWithSlack)
        .value("InvalidInput", OptimizationOutcome::InvalidInput)
        .value("DemonstrablyUnreachable", OptimizationOutcome::DemonstrablyUnreachable)
        .value("SearchExhausted", OptimizationOutcome::SearchExhausted);

    // -----------------------------------------------------------------------
    // Diagnostics
    nb::class_<Diagnostic>(m, "Diagnostic")
        .def(nb::init<>())
        .def_rw("severity", &Diagnostic::severity)
        .def_rw("code", &Diagnostic::code)
        .def_rw("message", &Diagnostic::message)
        .def_rw("source_id", &Diagnostic::source_id)
        .def("__repr__", [](const Diagnostic& d) {
            const char* sev = d.severity == Severity::Error ? "ERROR"
                              : d.severity == Severity::Warning ? "WARNING" : "INFO";
            std::string s = "Diagnostic(" + std::string(sev) + ", code='" + d.code + "'";
            if (!d.source_id.empty()) s += ", source_id='" + d.source_id + "'";
            s += ", message='" + d.message + "')";
            return s;
        });

    nb::class_<Diagnostics>(m, "Diagnostics")
        .def(nb::init<>())
        .def_prop_ro("items", [](const Diagnostics& d) { return d.items(); })
        .def_prop_ro("has_errors", &Diagnostics::has_errors)
        .def_prop_ro("empty", &Diagnostics::empty)
        .def_prop_ro("first_error", [](const Diagnostics& d) -> std::optional<Diagnostic> {
            if (const Diagnostic* e = d.first_error()) return *e;
            return std::nullopt;
        })
        .def("contains", &Diagnostics::contains, nb::arg("code"))
        .def("to_string", &Diagnostics::to_string)
        .def("__len__", [](const Diagnostics& d) { return d.items().size(); })
        .def("__bool__", [](const Diagnostics& d) { return !d.empty(); })
        .def("__iter__", [](const Diagnostics& d) {
            return nb::make_iterator(nb::type<Diagnostics>(), "diag_iter", d.items().begin(), d.items().end());
        }, nb::keep_alive<0, 1>())
        .def("__str__", &Diagnostics::to_string)
        .def("__repr__", [](const Diagnostics& d) {
            return "Diagnostics(count=" + std::to_string(d.items().size()) +
                   ", has_errors=" + (d.has_errors() ? "True" : "False") + ")";
        });

    // -----------------------------------------------------------------------
    // Geodesy & flight-plan types
    nb::class_<geo::LatLon>(m, "LatLon")
        .def(nb::init<>())
        .def(nb::init<double, double>(), nb::arg("lat_deg"), nb::arg("lon_deg"))
        .def_rw("lat_deg", &geo::LatLon::lat_deg)
        .def_rw("lon_deg", &geo::LatLon::lon_deg)
        .def("__repr__", [](const geo::LatLon& p) {
            return "LatLon(lat_deg=" + std::to_string(p.lat_deg) + ", lon_deg=" + std::to_string(p.lon_deg) + ")";
        });

    nb::module_ g = m.def_submodule("geo", "WGS-84 geodesics and local tangent plane");
    nb::class_<geo::DirectResult>(g, "DirectResult")
        .def_ro("point", &geo::DirectResult::point)
        .def_ro("azi2_deg", &geo::DirectResult::azi2_deg);

    nb::class_<geo::InverseResult>(g, "InverseResult")
        .def_ro("distance", &geo::InverseResult::distance)
        .def_ro("azi1_deg", &geo::InverseResult::azi1_deg)
        .def_ro("azi2_deg", &geo::InverseResult::azi2_deg);

    g.def("direct", &geo::direct, nb::arg("origin"), nb::arg("azi1_deg"), nb::arg("distance"));
    g.def("inverse", &geo::inverse, nb::arg("a"), nb::arg("b"));
    g.def("wrap180", &geo::wrap180, nb::arg("deg"));
    g.def("wrap360", &geo::wrap360, nb::arg("deg"));

    nb::class_<geo::LocalTangentPlane>(g, "LocalTangentPlane")
        .def(nb::init<geo::LatLon>(), nb::arg("origin"))
        .def_prop_ro("origin", &geo::LocalTangentPlane::origin)
        .def("forward", [](const geo::LocalTangentPlane& ltp, geo::LatLon p) {
            const auto en = ltp.forward(p);
            return std::make_pair(en[0], en[1]);
        }, nb::arg("point"))
        .def("reverse", &geo::LocalTangentPlane::reverse, nb::arg("east"), nb::arg("north"))
        .def("forward_many", [](const geo::LocalTangentPlane& ltp,
                                nb::ndarray<const double, nb::ndim<1>, nb::c_contig, nb::device::cpu> lat_deg,
                                nb::ndarray<const double, nb::ndim<1>, nb::c_contig, nb::device::cpu> lon_deg) {
            const std::size_t n = lat_deg.shape(0);
            if (lon_deg.shape(0) != n) throw std::invalid_argument("lat_deg and lon_deg must have equal length");
            const double* lats = lat_deg.data();
            const double* lons = lon_deg.data();
            auto* east = new double[n];
            auto* north = new double[n];
            {
                nb::gil_scoped_release release;
                for (std::size_t i = 0; i < n; ++i) {
                    const auto en = ltp.forward(geo::LatLon{lats[i], lons[i]});
                    east[i] = en[0];
                    north[i] = en[1];
                }
            }
            nb::capsule e_own(east, [](void* p) noexcept { delete[] static_cast<double*>(p); });
            nb::capsule n_own(north, [](void* p) noexcept { delete[] static_cast<double*>(p); });
            return std::make_pair(ArrayF64(east, {n}, e_own), ArrayF64(north, {n}, n_own));
        }, nb::arg("lat_deg"), nb::arg("lon_deg"))
        .def("reverse_many", [](const geo::LocalTangentPlane& ltp,
                                nb::ndarray<const double, nb::ndim<1>, nb::c_contig, nb::device::cpu> east_arr,
                                nb::ndarray<const double, nb::ndim<1>, nb::c_contig, nb::device::cpu> north_arr) {
            const std::size_t n = east_arr.shape(0);
            if (north_arr.shape(0) != n) throw std::invalid_argument("east and north must have equal length");
            const double* es = east_arr.data();
            const double* ns = north_arr.data();
            auto* lats = new double[n];
            auto* lons = new double[n];
            {
                nb::gil_scoped_release release;
                for (std::size_t i = 0; i < n; ++i) {
                    const geo::LatLon p = ltp.reverse(es[i], ns[i]);
                    lats[i] = p.lat_deg;
                    lons[i] = p.lon_deg;
                }
            }
            nb::capsule lat_own(lats, [](void* p) noexcept { delete[] static_cast<double*>(p); });
            nb::capsule lon_own(lons, [](void* p) noexcept { delete[] static_cast<double*>(p); });
            return std::make_pair(ArrayF64(lats, {n}, lat_own), ArrayF64(lons, {n}, lon_own));
        }, nb::arg("east"), nb::arg("north"));

    nb::class_<AltitudeWindow>(m, "AltitudeWindow")
        .def(nb::init<>())
        .def_rw("lower", &AltitudeWindow::lower)
        .def_rw("upper", &AltitudeWindow::upper)
        .def_rw("datum", &AltitudeWindow::datum)
        .def_rw("altimeter_setting", &AltitudeWindow::altimeter_setting)
        .def_rw("tolerance", &AltitudeWindow::tolerance)
        .def_rw("published", &AltitudeWindow::published)
        .def_prop_ro("has_lower", &AltitudeWindow::has_lower)
        .def_prop_ro("has_upper", &AltitudeWindow::has_upper)
        .def_prop_ro("form", &AltitudeWindow::form);

    nb::class_<SpeedBound>(m, "SpeedBound")
        .def(nb::init<>())
        .def_rw("value", &SpeedBound::value)
        .def_rw("basis", &SpeedBound::basis);

    nb::class_<SpeedWindow>(m, "SpeedWindow")
        .def(nb::init<>())
        .def_rw("lower", &SpeedWindow::lower)
        .def_rw("upper", &SpeedWindow::upper)
        .def_rw("basis", &SpeedWindow::basis)
        .def_rw("mach_lower", &SpeedWindow::mach_lower)
        .def_rw("mach_upper", &SpeedWindow::mach_upper)
        .def_rw("tolerance", &SpeedWindow::tolerance)
        .def_rw("mach_tolerance", &SpeedWindow::mach_tolerance)
        .def_rw("published", &SpeedWindow::published)
        .def_prop_ro("has_lower", &SpeedWindow::has_lower)
        .def_prop_ro("has_upper", &SpeedWindow::has_upper)
        .def_prop_ro("has_mach_lower", &SpeedWindow::has_mach_lower)
        .def_prop_ro("has_mach_upper", &SpeedWindow::has_mach_upper)
        .def_prop_ro("form", &SpeedWindow::form)
        .def("lower_at", &SpeedWindow::lower_at, nb::arg("pressure_pa"))
        .def("upper_at", &SpeedWindow::upper_at, nb::arg("pressure_pa"));

    nb::class_<TimeWindow>(m, "TimeWindow")
        .def(nb::init<>())
        .def_rw("earliest", &TimeWindow::earliest)
        .def_rw("latest", &TimeWindow::latest)
        .def_rw("tolerance", &TimeWindow::tolerance)
        .def_rw("published", &TimeWindow::published)
        .def_prop_ro("has_earliest", &TimeWindow::has_earliest)
        .def_prop_ro("has_latest", &TimeWindow::has_latest)
        .def_prop_ro("form", &TimeWindow::form)
        .def_prop_ro("earliest_met", &TimeWindow::earliest_met)
        .def_prop_ro("latest_met", &TimeWindow::latest_met)
        .def_prop_ro("target", &TimeWindow::target);

    nb::class_<HoldSpec>(m, "HoldSpec")
        .def(nb::init<>())
        .def_rw("inbound_course_deg", &HoldSpec::inbound_course_deg)
        .def_rw("turn", &HoldSpec::turn)
        .def_rw("leg_distance", &HoldSpec::leg_distance)
        .def_rw("leg_time", &HoldSpec::leg_time)
        .def_rw("exit", &HoldSpec::exit)
        .def_rw("laps", &HoldSpec::laps)
        .def_rw("exit_time", &HoldSpec::exit_time)
        .def_rw("max_laps", &HoldSpec::max_laps)
        .def_rw("speed_limit", &HoldSpec::speed_limit);

    nb::class_<LegPathSpec>(m, "LegPathSpec")
        .def(nb::init<>())
        .def_rw("course_deg", &LegPathSpec::course_deg)
        .def_rw("published_course_deg", &LegPathSpec::published_course_deg)
        .def_rw("magnetic_variation_deg", &LegPathSpec::magnetic_variation_deg)
        .def_rw("navaid_ident", &LegPathSpec::navaid_ident)
        .def_rw("navaid", &LegPathSpec::navaid)
        .def_rw("dme_distance", &LegPathSpec::dme_distance)
        .def_rw("radial_deg", &LegPathSpec::radial_deg)
        .def_rw("leg_distance", &LegPathSpec::leg_distance)
        .def_rw("pt_course_deg", &LegPathSpec::pt_course_deg)
        .def_rw("pt_limit", &LegPathSpec::pt_limit)
        .def_rw("resolved_length", &LegPathSpec::resolved_length)
        .def_rw("manual_length", &LegPathSpec::manual_length)
        .def_rw("manual_time", &LegPathSpec::manual_time)
        .def_rw("drift_deg", &LegPathSpec::drift_deg)
        .def_rw("termination_tolerance", &LegPathSpec::termination_tolerance);

    nb::class_<PlanLeg>(m, "PlanLeg")
        .def(nb::init<>())
        .def_rw("id", &PlanLeg::id)
        .def_rw("type", &PlanLeg::type)
        .def_rw("fix_ident", &PlanLeg::fix_ident)
        .def_rw("fix", &PlanLeg::fix)
        .def_rw("fly_over", &PlanLeg::fly_over)
        .def_rw("turn", &PlanLeg::turn)
        .def_rw("arc_center_ident", &PlanLeg::arc_center_ident)
        .def_rw("arc_center", &PlanLeg::arc_center)
        .def_rw("arc_radius", &PlanLeg::arc_radius)
        .def_rw("altitude", &PlanLeg::altitude)
        .def_rw("speed", &PlanLeg::speed)
        .def_rw("rta", &PlanLeg::rta)
        .def_rw("extra_altitudes", &PlanLeg::extra_altitudes)
        .def_rw("extra_speeds", &PlanLeg::extra_speeds)
        .def_rw("hold", &PlanLeg::hold)
        .def_rw("path", &PlanLeg::path)
        .def_rw("corridor_half_width", &PlanLeg::corridor_half_width)
        .def_rw("design_ground_speed", &PlanLeg::design_ground_speed)
        .def_rw("clears_speed_limits", &PlanLeg::clears_speed_limits)
        .def_rw("speed_persists", &PlanLeg::speed_persists)
        .def_rw("source", &PlanLeg::source)
        .def_rw("vertical_angle", &PlanLeg::vertical_angle)
        .def("copy", [](const PlanLeg& leg) { return PlanLeg(leg); })
        .def("altitude_windows", [](const PlanLeg& leg) {
            std::vector<AltitudeWindow> out;
            for (const AltitudeWindow* w : altitude_windows(leg)) out.push_back(*w);
            return out;
        })
        .def("speed_windows", [](const PlanLeg& leg) {
            std::vector<SpeedWindow> out;
            for (const SpeedWindow* w : speed_windows(leg)) out.push_back(*w);
            return out;
        })
        .def("__repr__", [](const PlanLeg& l) {
            return "PlanLeg(" + std::string(to_string(l.type)) + " '" + l.fix_ident + "', id='" + l.id + "')";
        });

    nb::class_<FlightPlan>(m, "FlightPlan")
        .def(nb::init<>())
        .def_rw("id", &FlightPlan::id)
        .def_rw("legs", &FlightPlan::legs)
        .def("copy", [](const FlightPlan& fp) { return FlightPlan(fp); });

    nb::class_<CompileOptions>(m, "CompileOptions")
        .def(nb::init<>())
        .def_rw("design_ground_speed", &CompileOptions::design_ground_speed)
        .def_rw("design_bank", &CompileOptions::design_bank)
        .def_rw("flyover_intercept", &CompileOptions::flyover_intercept)
        .def_rw("min_turn_deg", &CompileOptions::min_turn_deg)
        .def_rw("max_flyby_turn_deg", &CompileOptions::max_flyby_turn_deg)
        .def_rw("rf_radius_tolerance", &CompileOptions::rf_radius_tolerance)
        .def_rw("joint_tolerance", &CompileOptions::joint_tolerance)
        .def_rw("rf_tangent_tolerance_deg", &CompileOptions::rf_tangent_tolerance_deg)
        .def_rw("intercept_angle_deg", &CompileOptions::intercept_angle_deg)
        .def_rw("course_alignment_deg", &CompileOptions::course_alignment_deg)
        .def_rw("af_radius_tolerance", &CompileOptions::af_radius_tolerance)
        .def_rw("start_altitude_estimate", &CompileOptions::start_altitude_estimate)
        .def_rw("climb_gradient_estimate", &CompileOptions::climb_gradient_estimate)
        .def_rw("min_conditional_length", &CompileOptions::min_conditional_length)
        .def_rw("manual_termination_distance", &CompileOptions::manual_termination_distance)
        .def_rw("pi_leg_time", &CompileOptions::pi_leg_time)
        .def_rw("max_intercept_range", &CompileOptions::max_intercept_range);

    nb::class_<RouteSegment>(m, "RouteSegment")
        .def_ro("kind", &RouteSegment::kind)
        .def_ro("s_start", &RouteSegment::s_start)
        .def_ro("s_end", &RouteSegment::s_end)
        .def_ro("leg_index", &RouteSegment::leg_index)
        .def_ro("role", &RouteSegment::role)
        .def_ro("corridor_half_width", &RouteSegment::corridor_half_width)
        .def_ro("speed_limit_ias", &RouteSegment::speed_limit_ias)
        .def_ro("center", &RouteSegment::center)
        .def_ro("radius", &RouteSegment::radius)
        .def_ro("sweep_deg", &RouteSegment::sweep_deg)
        .def_prop_ro("length", &RouteSegment::length)
        .def_prop_ro("curvature", &RouteSegment::curvature);

    nb::class_<RouteCrossing>(m, "RouteCrossing")
        .def_ro("leg_index", &RouteCrossing::leg_index)
        .def_ro("fix_ident", &RouteCrossing::fix_ident)
        .def_ro("leg_id", &RouteCrossing::leg_id)
        .def_ro("station", &RouteCrossing::station)
        .def_ro("kind", &RouteCrossing::kind)
        .def_ro("hold_lap", &RouteCrossing::hold_lap)
        .def_ro("hold_laps", &RouteCrossing::hold_laps);

    nb::class_<PathPoint>(m, "PathPoint")
        .def_ro("position", &PathPoint::position)
        .def_ro("azimuth_deg", &PathPoint::azimuth_deg)
        .def_ro("curvature", &PathPoint::curvature);

    nb::class_<PathProjection>(m, "PathProjection")
        .def_ro("segment", &PathProjection::segment)
        .def_ro("station", &PathProjection::station)
        .def_ro("cross_track", &PathProjection::cross_track)
        .def_ro("azimuth", &PathProjection::azimuth)
        .def_ro("curvature", &PathProjection::curvature);

    nb::class_<CompiledRoute>(m, "CompiledRoute")
        .def_prop_ro("plan", &CompiledRoute::plan, nb::rv_policy::reference_internal)
        .def_prop_ro("legs", [](const CompiledRoute& r) -> const std::vector<PlanLeg>& { return r.plan().legs; },
                     nb::rv_policy::reference_internal)
        .def_prop_ro("segments", &CompiledRoute::segments, nb::rv_policy::reference_internal)
        .def_prop_ro("crossings", &CompiledRoute::crossings, nb::rv_policy::reference_internal)
        .def_prop_ro("length", &CompiledRoute::length)
        .def_prop_ro("transition_radius", &CompiledRoute::transition_radius)
        .def("segment_at", &CompiledRoute::segment_at, nb::arg("station"))
        .def("point_at", &CompiledRoute::point_at, nb::arg("station"))
        .def("nearest", &CompiledRoute::nearest, nb::arg("position"))
        .def("crossing_for_leg", [](const CompiledRoute& r, int leg_index) -> std::optional<RouteCrossing> {
            if (const RouteCrossing* c = r.crossing_for_leg(leg_index)) return *c;
            return std::nullopt;
        }, nb::arg("leg_index"))
        .def("sample_path", &sample_compiled_route, nb::arg("step_m") = 2000.0);

    // -----------------------------------------------------------------------
    // Aircraft inspection
    nb::class_<SpeedPlacard>(m, "SpeedPlacard")
        .def_ro("value", &SpeedPlacard::value)
        .def_ro("basis", &SpeedPlacard::basis)
        .def_prop_ro("active", &SpeedPlacard::active);

    nb::class_<FlapDetent>(m, "FlapDetent")
        .def_ro("name", &FlapDetent::name)
        .def_ro("cd_min", &FlapDetent::cd_min)
        .def_ro("cl_at_cd_min", &FlapDetent::cl_at_cd_min)
        .def_ro("k_induced", &FlapDetent::k_induced)
        .def_ro("cl_max", &FlapDetent::cl_max)
        .def_ro("min_speed_ratio", &FlapDetent::min_speed_ratio)
        .def_ro("vfe", &FlapDetent::vfe)
        .def_ro("extend_time", &FlapDetent::extend_time)
        .def_ro("retract_time", &FlapDetent::retract_time)
        .def_ro("n_struct_max", &FlapDetent::n_struct_max);

    nb::class_<AircraftModel>(m, "AircraftModel")
        .def_ro("id", &AircraftModel::id)
        .def_ro("name", &AircraftModel::name)
        .def_ro("airframe", &AircraftModel::airframe)
        .def_ro("engine_variant", &AircraftModel::engine_variant)
        .def_ro("version", &AircraftModel::version)
        .def_ro("provenance", &AircraftModel::provenance)
        .def_ro("synthetic", &AircraftModel::synthetic)
        .def_ro("wing_area", &AircraftModel::wing_area)
        .def_ro("wing_span", &AircraftModel::wing_span)
        .def_ro("oew", &AircraftModel::oew)
        .def_ro("mzfw", &AircraftModel::mzfw)
        .def_ro("mtow", &AircraftModel::mtow)
        .def_ro("mlw", &AircraftModel::mlw)
        .def_ro("max_fuel", &AircraftModel::max_fuel)
        .def_ro("flaps", &AircraftModel::flaps)
        .def_ro("vmo", &AircraftModel::vmo)
        .def_ro("mmo", &AircraftModel::mmo)
        .def_ro("vle", &AircraftModel::vle)
        .def_ro("vlo_extend", &AircraftModel::vlo_extend)
        .def_ro("vlo_retract", &AircraftModel::vlo_retract)
        .def_ro("vspeedbrake", &AircraftModel::vspeedbrake)
        .def_ro("max_operating_pressure_altitude", &AircraftModel::max_operating_pressure_altitude)
        .def_ro("bank_max_cmd", &AircraftModel::bank_max_cmd)
        .def_ro("bank_max_phys", &AircraftModel::bank_max_phys)
        .def_prop_ro("detent_count", &AircraftModel::detent_count)
        .def_prop_ro("aspect_ratio", &AircraftModel::aspect_ratio)
        .def("detent_index", &AircraftModel::detent_index, nb::arg("name"))
        .def("cas_from_ias", &AircraftModel::cas_from_ias, nb::arg("ias"), nb::arg("flap_position") = 0.0)
        .def("ias_from_cas", &AircraftModel::ias_from_cas, nb::arg("cas"), nb::arg("flap_position") = 0.0);

    // -----------------------------------------------------------------------
    // Weather, Problem, InitialState, GateSpec, ReserveSpec, SoftConstraintPolicy
    nb::class_<WindLayer>(m, "WindLayer")
        .def(nb::init<>())
        .def(nb::init<double, double, double>(), nb::arg("h_msl"), nb::arg("east"), nb::arg("north"))
        .def_rw("h_msl", &WindLayer::h_msl)
        .def_rw("east", &WindLayer::east)
        .def_rw("north", &WindLayer::north);

    m.def("wind_from", &wind_from, nb::arg("h_msl"), nb::arg("from_deg"), nb::arg("speed"));

    nb::class_<WeatherModel>(m, "WeatherModel")
        .def_prop_ro("version", &WeatherModel::version);

    m.def("make_column_weather", [](double msl_pressure, double isa_deviation, double geoid,
                                    double from_deg, double speed_low, double speed_high) -> std::shared_ptr<const WeatherModel> {
        return make_column_weather(msl_pressure, isa_deviation, geoid, from_deg, speed_low, speed_high);
    }, nb::arg("msl_pressure") = 101325.0, nb::arg("isa_deviation") = 0.0, nb::arg("geoid") = 0.0,
       nb::arg("from_deg") = 270.0, nb::arg("speed_low") = 0.0, nb::arg("speed_high") = 0.0);

    m.def("make_layered_weather", [](double msl_pressure, double isa_deviation,
                                     std::vector<WindLayer> profile, double geoid) -> std::shared_ptr<const WeatherModel> {
        return std::make_shared<ColumnWeather>(
            atmosphere::AtmosphereColumn(msl_pressure, isa_deviation), std::move(profile), geoid);
    }, nb::arg("msl_pressure") = 101325.0, nb::arg("isa_deviation") = 0.0,
       nb::arg("profile") = std::vector<WindLayer>{}, nb::arg("geoid") = 0.0);

    nb::class_<InitialState>(m, "InitialState")
        .def(nb::init<>())
        .def_rw("position", &InitialState::position)
        .def_rw("altitude", &InitialState::altitude)
        .def_rw("altitude_datum", &InitialState::altitude_datum)
        .def_rw("speed", &InitialState::speed)
        .def_rw("speed_basis", &InitialState::speed_basis)
        .def_rw("heading_deg", &InitialState::heading_deg)
        .def_rw("flight_path_angle", &InitialState::flight_path_angle)
        .def_rw("vertical_speed", &InitialState::vertical_speed)
        .def_rw("bank", &InitialState::bank)
        .def_rw("zero_fuel_mass", &InitialState::zero_fuel_mass)
        .def_rw("fuel", &InitialState::fuel)
        .def_rw("flap_detent", &InitialState::flap_detent)
        .def_rw("gear_down", &InitialState::gear_down)
        .def_rw("speedbrake", &InitialState::speedbrake)
        .def_rw("thrust", &InitialState::thrust)
        .def_rw("elapsed", &InitialState::elapsed)
        .def_rw("descending", &InitialState::descending)
        .def_rw("station_hint", &InitialState::station_hint);

    nb::class_<GateSpec>(m, "GateSpec")
        .def(nb::init<>())
        .def_rw("leg_index", &GateSpec::leg_index)
        .def_rw("altitude", &GateSpec::altitude)
        .def_rw("speed", &GateSpec::speed)
        .def_rw("min_flap_detent", &GateSpec::min_flap_detent)
        .def_rw("gear_down", &GateSpec::gear_down)
        .def_rw("speedbrake_retracted", &GateSpec::speedbrake_retracted)
        .def_rw("passage_tolerance", &GateSpec::passage_tolerance)
        .def_rw("landing", &GateSpec::landing);

    nb::class_<ReserveSpec>(m, "ReserveSpec")
        .def(nb::init<>())
        .def_rw("final_reserve", &ReserveSpec::final_reserve)
        .def_rw("burn_gate_to_landing", &ReserveSpec::burn_gate_to_landing);

    nb::class_<SoftConstraintPolicy>(m, "SoftConstraintPolicy")
        .def(nb::init<>())
        .def_rw("time", &SoftConstraintPolicy::time)
        .def_rw("altitude", &SoftConstraintPolicy::altitude)
        .def_rw("speed", &SoftConstraintPolicy::speed)
        .def_rw("w_time", &SoftConstraintPolicy::w_time)
        .def_rw("a_time", &SoftConstraintPolicy::a_time)
        .def_rw("w_altitude", &SoftConstraintPolicy::w_altitude)
        .def_rw("a_altitude", &SoftConstraintPolicy::a_altitude)
        .def_rw("w_speed", &SoftConstraintPolicy::w_speed)
        .def_rw("a_speed", &SoftConstraintPolicy::a_speed)
        .def_prop_ro("any", &SoftConstraintPolicy::any);

    nb::class_<ModelOptions>(m, "ModelOptions")
        .def(nb::init<>())
        .def_rw("earth_frame_terms", &ModelOptions::earth_frame_terms)
        .def_rw("gravity_varies_with_height", &ModelOptions::gravity_varies_with_height);

    nb::class_<ConfigStep>(m, "ConfigStep")
        .def(nb::init<>())
        .def_rw("kind", &ConfigStep::kind)
        .def_rw("detent", &ConfigStep::detent);

    nb::class_<Problem>(m, "Problem")
        .def(nb::init<>())
        .def_rw("aircraft", &Problem::aircraft)
        .def_prop_ro("aircraft_name", [](const Problem& p) { return p.aircraft.name; })
        .def_prop_ro("aircraft_id", [](const Problem& p) { return p.aircraft.id; })
        .def_rw("weather", &Problem::weather)
        .def_rw("route", &Problem::route)
        .def_rw("epoch_unix", &Problem::epoch_unix)
        .def_rw("qnh", &Problem::qnh)
        .def_rw("initial", &Problem::initial)
        .def_rw("gate", &Problem::gate)
        .def_rw("reserve", &Problem::reserve)
        .def_rw("config_sequences", &Problem::config_sequences)
        .def_prop_ro("config_sequence_descriptions", [](const Problem& p) {
            std::vector<std::string> out;
            out.reserve(p.config_sequences.size());
            for (const auto& seq : p.config_sequences) out.push_back(describe(seq, p.aircraft));
            return out;
        })
        .def_rw("model", &Problem::model)
        .def_rw("time_cost", &Problem::time_cost)
        .def_rw("soft", &Problem::soft)
        .def_prop_ro("weather_version", [](const Problem& p) {
            return p.weather ? p.weather->version() : std::string();
        })
        .def("copy", [](const Problem& p) { return Problem(p); })
        .def("__repr__", [](const Problem& p) {
            return "Problem(aircraft='" + p.aircraft.name + "', legs=" +
                   std::to_string(p.route.plan().legs.size()) + ", length_nm=" +
                   std::to_string(p.route.length() / units::nm) + ")";
        });

    // -----------------------------------------------------------------------
    // Profile, guidance gains, simulation & optimizer settings (C++ defaults)
    nb::class_<ProfileParams>(m, "ProfileParams")
        .def(nb::init<>())
        .def_rw("cruise_pressure_altitude", &ProfileParams::cruise_pressure_altitude)
        .def_rw("cruise_mach", &ProfileParams::cruise_mach)
        .def_rw("climb_cas", &ProfileParams::climb_cas)
        .def_rw("climb_mach", &ProfileParams::climb_mach)
        .def_rw("descent_cas", &ProfileParams::descent_cas)
        .def_rw("descent_mach", &ProfileParams::descent_mach)
        .def_rw("tod_station", &ProfileParams::tod_station)
        .def_rw("decel_station", &ProfileParams::decel_station)
        .def_rw("config_sequence", &ProfileParams::config_sequence)
        .def_rw("approach_ias", &ProfileParams::approach_ias)
        .def_rw("placard_margin", &ProfileParams::placard_margin)
        .def_rw("speed_limit_ias", &ProfileParams::speed_limit_ias)
        .def_rw("speed_limit_altitude", &ProfileParams::speed_limit_altitude)
        .def_rw("persist_procedure_speed_limits", &ProfileParams::persist_procedure_speed_limits)
        .def_rw("persist_all_speed_limits", &ProfileParams::persist_all_speed_limits)
        .def_rw("automatic_speedbrake", &ProfileParams::automatic_speedbrake)
        .def_rw("descent_mode", &ProfileParams::descent_mode)
        .def_rw("path_speed_band", &ProfileParams::path_speed_band)
        .def("copy", [](const ProfileParams& p) { return ProfileParams(p); });

    nb::class_<GuidanceGains>(m, "GuidanceGains")
        .def(nb::init<>())
        .def_rw("k_speed", &GuidanceGains::k_speed)
        .def_rw("max_accel", &GuidanceGains::max_accel)
        .def_rw("max_decel", &GuidanceGains::max_decel)
        .def_rw("k_alt", &GuidanceGains::k_alt)
        .def_rw("max_vs_hold", &GuidanceGains::max_vs_hold)
        .def_rw("l1_time", &GuidanceGains::l1_time)
        .def_rw("track_tau", &GuidanceGains::track_tau)
        .def_rw("anticipation_time", &GuidanceGains::anticipation_time)
        .def_rw("gamma_min", &GuidanceGains::gamma_min)
        .def_rw("gamma_max", &GuidanceGains::gamma_max)
        .def_rw("speed_constraint_decel", &GuidanceGains::speed_constraint_decel);

    nb::class_<SimSettings>(m, "SimSettings")
        .def(nb::init<>())
        .def_rw("integrator", &SimSettings::integrator)
        .def_rw("step_enroute", &SimSettings::step_enroute)
        .def_rw("step_terminal", &SimSettings::step_terminal)
        .def_rw("rel_tol", &SimSettings::rel_tol)
        .def_rw("max_step", &SimSettings::max_step)
        .def_rw("event_time_tolerance", &SimSettings::event_time_tolerance)
        .def_rw("max_duration", &SimSettings::max_duration)
        .def_rw("max_wall_time", &SimSettings::max_wall_time)
        .def_rw("sample_interval", &SimSettings::sample_interval)
        .def_rw("verify_extrema", &SimSettings::verify_extrema)
        .def_rw("record_samples", &SimSettings::record_samples)
        .def_rw("gains", &SimSettings::gains)
        .def("copy", [](const SimSettings& s) { return SimSettings(s); });

    nb::class_<ReplayTolerances>(m, "ReplayTolerances")
        .def(nb::init<>())
        .def_rw("crossing_time", &ReplayTolerances::crossing_time)
        .def_rw("fuel_fraction", &ReplayTolerances::fuel_fraction)
        .def_rw("fuel_absolute", &ReplayTolerances::fuel_absolute)
        .def_rw("rel_tol", &ReplayTolerances::rel_tol)
        .def_rw("max_step", &ReplayTolerances::max_step)
        .def_rw("slack_time", &ReplayTolerances::slack_time)
        .def_rw("slack_altitude", &ReplayTolerances::slack_altitude)
        .def_rw("slack_speed", &ReplayTolerances::slack_speed);

    nb::class_<DecisionBounds>(m, "DecisionBounds")
        .def(nb::init<>())
        .def_rw("mach_min", &DecisionBounds::mach_min)
        .def_rw("mach_max", &DecisionBounds::mach_max)
        .def_rw("mach_grid", &DecisionBounds::mach_grid)
        .def_rw("tod_window", &DecisionBounds::tod_window)
        .def_rw("tod_refine_window", &DecisionBounds::tod_refine_window)
        .def_rw("decel_min_distance", &DecisionBounds::decel_min_distance)
        .def_rw("decel_max_distance", &DecisionBounds::decel_max_distance)
        .def_rw("tod_grid", &DecisionBounds::tod_grid)
        .def_rw("decel_grid", &DecisionBounds::decel_grid)
        .def_rw("refine_brackets", &DecisionBounds::refine_brackets)
        .def_rw("sequences", &DecisionBounds::sequences);

    nb::class_<OptimizerSettings>(m, "OptimizerSettings")
        .def(nb::init<>())
        .def_rw("bounds", &OptimizerSettings::bounds)
        .def_rw("station_tolerance", &OptimizerSettings::station_tolerance)
        .def_rw("time_budget", &OptimizerSettings::time_budget)
        .def_rw("verification_reserve", &OptimizerSettings::verification_reserve)
        .def_rw("rollout", &OptimizerSettings::rollout)
        .def_rw("replay", &OptimizerSettings::replay)
        .def_rw("ground_speed_bound", &OptimizerSettings::ground_speed_bound)
        .def("copy", [](const OptimizerSettings& s) { return OptimizerSettings(s); });

    // -----------------------------------------------------------------------
    // Trajectory, crossings, events, margins, replay, optimization results
    nb::class_<CrossingRecord>(m, "CrossingRecord")
        .def_ro("leg_index", &CrossingRecord::leg_index)
        .def_ro("fix", &CrossingRecord::fix)
        .def_ro("leg_id", &CrossingRecord::leg_id)
        .def_ro("t", &CrossingRecord::t)
        .def_ro("station", &CrossingRecord::station)
        .def_ro("pressure_altitude", &CrossingRecord::pressure_altitude)
        .def_ro("qnh_altitude", &CrossingRecord::qnh_altitude)
        .def_ro("h_msl", &CrossingRecord::h_msl)
        .def_ro("ias", &CrossingRecord::ias)
        .def_ro("cas", &CrossingRecord::cas)
        .def_ro("mach", &CrossingRecord::mach)
        .def_ro("ground_speed", &CrossingRecord::ground_speed)
        .def_ro("mass", &CrossingRecord::mass)
        .def_ro("flap", &CrossingRecord::flap)
        .def_ro("gear", &CrossingRecord::gear)
        .def_ro("kind", &CrossingRecord::kind)
        .def_ro("lat_deg", &CrossingRecord::lat_deg)
        .def_ro("lon_deg", &CrossingRecord::lon_deg)
        .def_ro("miss_distance", &CrossingRecord::miss_distance);

    nb::class_<EventRecord>(m, "EventRecord")
        .def_ro("t", &EventRecord::t)
        .def_ro("station", &EventRecord::station)
        .def_ro("kind", &EventRecord::kind)
        .def_ro("detail", &EventRecord::detail);

    nb::class_<MarginRecord>(m, "MarginRecord")
        .def_ro("id", &MarginRecord::id)
        .def_ro("kind", &MarginRecord::kind)
        .def_ro("unit", &MarginRecord::unit)
        .def_ro("margin", &MarginRecord::margin)
        .def_ro("t", &MarginRecord::t)
        .def_ro("leg_index", &MarginRecord::leg_index)
        .def_ro("leg_id", &MarginRecord::leg_id)
        .def_ro("tolerance", &MarginRecord::tolerance)
        .def_ro("evaluated", &MarginRecord::evaluated)
        .def_ro("soft", &MarginRecord::soft)
        .def_prop_ro("hard", [](const MarginRecord& r) { return !r.soft; })
        .def_prop_ro("met", &MarginRecord::met)
        .def_prop_ro("satisfied", &MarginRecord::satisfied)
        .def_prop_ro("slack", &MarginRecord::slack);

    nb::class_<Trajectory>(m, "Trajectory")
        .def_ro("status", &Trajectory::status)
        .def_ro("status_detail", &Trajectory::status_detail)
        .def_ro("crossings", &Trajectory::crossings)
        .def_ro("events", &Trajectory::events)
        .def_ro("margins", &Trajectory::margins)
        .def_ro("diagnostics", &Trajectory::diagnostics)
        .def_ro("epoch_unix", &Trajectory::epoch_unix)
        .def_ro("t_start", &Trajectory::t_start)
        .def_ro("t_end", &Trajectory::t_end)
        .def_ro("mass_start", &Trajectory::mass_start)
        .def_ro("mass_end", &Trajectory::mass_end)
        .def_ro("fuel_used", &Trajectory::fuel_used)
        .def_ro("objective", &Trajectory::objective)
        .def_ro("penalty", &Trajectory::penalty)
        .def_ro("unable", &Trajectory::unable)
        .def_ro("steps", &Trajectory::steps)
        .def_ro("rhs_evaluations", &Trajectory::rhs_evaluations)
        .def_ro("event_localizations", &Trajectory::event_localizations)
        .def_ro("wall_time", &Trajectory::wall_time)
        .def_ro("integrator", &Trajectory::integrator)
        .def_ro("model_version", &Trajectory::model_version)
        .def_ro("weather_version", &Trajectory::weather_version)
        .def_prop_ro("sample_count", [](const Trajectory& tr) { return tr.samples.size(); })
        .def_prop_ro("reached_gate", &Trajectory::reached_gate)
        .def_prop_ro("feasible", &Trajectory::feasible)
        .def_prop_ro("all_met", &Trajectory::all_met)
        .def_prop_ro("worst_margin", [](const Trajectory& tr) -> std::optional<MarginRecord> {
            if (const MarginRecord* m_rec = tr.worst_margin()) return *m_rec;
            return std::nullopt;
        })
        .def_prop_ro("violations", [](const Trajectory& tr) {
            std::vector<MarginRecord> out;
            for (const MarginRecord* m_rec : tr.violations()) out.push_back(*m_rec);
            return out;
        })
        .def("margin", [](const Trajectory& tr, std::string_view id) -> std::optional<MarginRecord> {
            if (const MarginRecord* m_rec = tr.margin(id)) return *m_rec;
            return std::nullopt;
        }, nb::arg("id"))
        .def("crossing", [](const Trajectory& tr, std::string_view fix) -> std::optional<CrossingRecord> {
            if (const CrossingRecord* c = tr.crossing(fix)) return *c;
            return std::nullopt;
        }, nb::arg("fix"))
        // 1D NumPy arrays over samples (each owns its buffer via nb::capsule, so use move policy)
        .def_prop_ro("t", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.t; }); }, nb::rv_policy::move)
        .def_prop_ro("lat_deg", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.lat_deg; }); }, nb::rv_policy::move)
        .def_prop_ro("lon_deg", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.lon_deg; }); }, nb::rv_policy::move)
        .def_prop_ro("h_ell", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.h_ell; }); }, nb::rv_policy::move)
        .def_prop_ro("h_msl", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.h_msl; }); }, nb::rv_policy::move)
        .def_prop_ro("pressure_altitude", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.pressure_altitude; }); }, nb::rv_policy::move)
        .def_prop_ro("qnh_altitude", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.qnh_altitude; }); }, nb::rv_policy::move)
        .def_prop_ro("tas", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.tas; }); }, nb::rv_policy::move)
        .def_prop_ro("cas", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.cas; }); }, nb::rv_policy::move)
        .def_prop_ro("ias", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.ias; }); }, nb::rv_policy::move)
        .def_prop_ro("mach", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.mach; }); }, nb::rv_policy::move)
        .def_prop_ro("ground_speed", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.ground_speed; }); }, nb::rv_policy::move)
        .def_prop_ro("track_deg", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.track_deg; }); }, nb::rv_policy::move)
        .def_prop_ro("heading_deg", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.heading_deg; }); }, nb::rv_policy::move)
        .def_prop_ro("gamma_deg", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.gamma_deg; }); }, nb::rv_policy::move)
        .def_prop_ro("bank_deg", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.bank_deg; }); }, nb::rv_policy::move)
        .def_prop_ro("mass", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.mass; }); }, nb::rv_policy::move)
        .def_prop_ro("fuel", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.fuel_used; }); }, nb::rv_policy::move)
        .def_prop_ro("thrust", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.thrust; }); }, nb::rv_policy::move)
        .def_prop_ro("fuel_flow", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.fuel_flow; }); }, nb::rv_policy::move)
        .def_prop_ro("flap", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.flap; }); }, nb::rv_policy::move)
        .def_prop_ro("speedbrake", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.speedbrake; }); }, nb::rv_policy::move)
        .def_prop_ro("gear", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.gear; }); }, nb::rv_policy::move)
        .def_prop_ro("load_factor", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.load_factor; }); }, nb::rv_policy::move)
        .def_prop_ro("station", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.station; }); }, nb::rv_policy::move)
        .def_prop_ro("cross_track", [](const Trajectory& tr) { return sample_col(tr, [](const TrajectorySample& s) { return s.cross_track; }); }, nb::rv_policy::move)
        .def_prop_ro("mode_codes", [](const Trajectory& tr) {
            return make_1d_i32(tr.samples.size(), [&](std::size_t i) {
                return static_cast<std::int32_t>(tr.samples[i].mode);
            });
        }, nb::rv_policy::move)
        .def_prop_ro("mode", [](const Trajectory& tr) {
            std::vector<VerticalMode> out;
            out.reserve(tr.samples.size());
            for (const auto& s : tr.samples) out.push_back(s.mode);
            return out;
        })
        .def("summary", &summarize_trajectory);

    nb::class_<TrajectorySummary>(m, "TrajectorySummary")
        .def_ro("status", &TrajectorySummary::status)
        .def_ro("status_detail", &TrajectorySummary::status_detail)
        .def_ro("reached_gate", &TrajectorySummary::reached_gate)
        .def_ro("feasible", &TrajectorySummary::feasible)
        .def_ro("all_met", &TrajectorySummary::all_met)
        .def_ro("fuel_used", &TrajectorySummary::fuel_used)
        .def_ro("t_end", &TrajectorySummary::t_end)
        .def_ro("objective", &TrajectorySummary::objective)
        .def_ro("penalty", &TrajectorySummary::penalty)
        .def_ro("worst_margin", &TrajectorySummary::worst_margin)
        .def_ro("unable", &TrajectorySummary::unable)
        .def_ro("steps", &TrajectorySummary::steps)
        .def_ro("rhs_evaluations", &TrajectorySummary::rhs_evaluations)
        .def_ro("event_localizations", &TrajectorySummary::event_localizations)
        .def_ro("wall_time", &TrajectorySummary::wall_time);

    nb::class_<ReplayReport>(m, "ReplayReport")
        .def_ro("replay", &ReplayReport::replay)
        .def_ro("accepted", &ReplayReport::accepted)
        .def_ro("max_crossing_time_error", &ReplayReport::max_crossing_time_error)
        .def_ro("fuel_error", &ReplayReport::fuel_error)
        .def_ro("resolution", &ReplayReport::resolution)
        .def_ro("reason", &ReplayReport::reason)
        .def_ro("verification_note", &ReplayReport::verification_note);

    nb::class_<RolloutCache::Stats>(m, "RolloutCacheStats")
        .def_ro("exact_hits", &RolloutCache::Stats::exact_hits)
        .def_ro("prefix_hits", &RolloutCache::Stats::prefix_hits)
        .def_ro("misses", &RolloutCache::Stats::misses)
        .def_ro("skipped_time", &RolloutCache::Stats::skipped_time)
        .def_ro("flown_time", &RolloutCache::Stats::flown_time);

    nb::class_<CandidateSummary>(m, "CandidateSummary")
        .def_ro("params", &CandidateSummary::params)
        .def_ro("feasible", &CandidateSummary::feasible)
        .def_ro("objective", &CandidateSummary::objective)
        .def_ro("rta_time", &CandidateSummary::rta_time)
        .def_ro("replay_objective", &CandidateSummary::replay_objective)
        .def_ro("note", &CandidateSummary::note);

    nb::class_<OptimizationResult>(m, "OptimizationResult")
        .def_ro("outcome", &OptimizationResult::outcome)
        .def_ro("reason", &OptimizationResult::reason)
        .def_ro("best", &OptimizationResult::best)
        .def_prop_ro("decisions", [](const OptimizationResult& r) -> const ProfileParams& { return r.best; },
                     nb::rv_policy::reference_internal)
        .def_ro("trajectory", &OptimizationResult::trajectory)
        .def_ro("replay", &OptimizationResult::replay)
        .def_prop_ro("replay_accepted", [](const OptimizationResult& r) { return r.replay.has_value() && r.replay->accepted; })
        .def_prop_ro("replay_status", [](const OptimizationResult& r) {
            return r.replay ? r.replay->reason : std::string("not_replayed");
        })
        .def_ro("baseline", &OptimizationResult::baseline)
        .def_ro("baseline_verified", &OptimizationResult::baseline_verified)
        .def_ro("baseline_admissible", &OptimizationResult::baseline_admissible)
        .def_ro("replay_objective", &OptimizationResult::replay_objective)
        .def_ro("baseline_replay_objective", &OptimizationResult::baseline_replay_objective)
        .def_ro("tie_tolerance", &OptimizationResult::tie_tolerance)
        .def_prop_ro("objective_components", [](const OptimizationResult& r) {
            const double fuel = r.trajectory.fuel_used;
            const double penalty = r.trajectory.penalty;
            const double total = r.trajectory.objective;
            const double time_term = total - fuel - penalty;
            nb::dict d;
            d["fuel"] = fuel;
            d["time"] = time_term;
            d["penalty"] = penalty;
            d["total"] = total;
            d["replay_objective"] = r.replay_objective;
            d["baseline_objective"] = r.baseline.objective;
            d["baseline_replay_objective"] = r.baseline_replay_objective;
            d["tie_tolerance"] = r.tie_tolerance;
            return d;
        })
        .def_ro("candidates", &OptimizationResult::candidates)
        .def_ro("unable", &OptimizationResult::unable)
        .def_ro("rollouts", &OptimizationResult::rollouts)
        .def_ro("replays", &OptimizationResult::replays)
        .def_ro("cache", &OptimizationResult::cache)
        .def_ro("wall_time", &OptimizationResult::wall_time)
        .def_ro("diagnostics", &OptimizationResult::diagnostics)
        .def("summary", &summarize_optimization);

    nb::class_<OptimizationSummary>(m, "OptimizationSummary")
        .def_ro("outcome", &OptimizationSummary::outcome)
        .def_ro("reason", &OptimizationSummary::reason)
        .def_ro("best", &OptimizationSummary::best)
        .def_ro("status", &OptimizationSummary::status)
        .def_ro("feasible", &OptimizationSummary::feasible)
        .def_ro("all_met", &OptimizationSummary::all_met)
        .def_ro("replay_accepted", &OptimizationSummary::replay_accepted)
        .def_ro("fuel_used", &OptimizationSummary::fuel_used)
        .def_ro("t_end", &OptimizationSummary::t_end)
        .def_ro("objective", &OptimizationSummary::objective)
        .def_ro("penalty", &OptimizationSummary::penalty)
        .def_ro("replay_objective", &OptimizationSummary::replay_objective)
        .def_ro("baseline_objective", &OptimizationSummary::baseline_objective)
        .def_ro("baseline_replay_objective", &OptimizationSummary::baseline_replay_objective)
        .def_ro("worst_margin", &OptimizationSummary::worst_margin)
        .def_ro("unable", &OptimizationSummary::unable)
        .def_ro("rollouts", &OptimizationSummary::rollouts)
        .def_ro("replays", &OptimizationSummary::replays)
        .def_ro("wall_time", &OptimizationSummary::wall_time);

    nb::class_<Scenario>(m, "Scenario")
        .def_ro("name", &Scenario::name)
        .def_rw("problem", &Scenario::problem)
        .def_rw("baseline", &Scenario::baseline)
        .def_rw("optimizer", &Scenario::optimizer)
        .def_ro("diagnostics", &Scenario::diagnostics)
        .def("__repr__", [](const Scenario& sc) {
            return "Scenario(name='" + sc.name + "', aircraft='" + sc.problem.aircraft.name + "')";
        });

    nb::class_<VerticalPlan>(m, "VerticalPlan")
        .def_ro("cruise_pressure_altitude", &VerticalPlan::cruise_pressure_altitude)
        .def_ro("tod_station", &VerticalPlan::tod_station)
        .def_ro("decel_station", &VerticalPlan::decel_station)
        .def_ro("descent", &VerticalPlan::descent)
        .def_ro("note", &VerticalPlan::note);

    // -----------------------------------------------------------------------
    // Scenario loading (returns pair<optional<Scenario>, Diagnostics>)
    m.def("_load_scenario_file", [](const std::string& path) {
        Diagnostics diags;
        std::optional<Scenario> sc;
        {
            nb::gil_scoped_release release;
            sc = load_scenario_file(path, diags);
        }
        return std::make_pair(std::move(sc), std::move(diags));
    }, nb::arg("path"));

    m.def("_parse_scenario_json", [](const std::string& text, const std::string& base_dir) {
        Diagnostics diags;
        std::optional<Scenario> sc;
        {
            nb::gil_scoped_release release;
            sc = parse_scenario_json(text, base_dir, diags);
        }
        return std::make_pair(std::move(sc), std::move(diags));
    }, nb::arg("text"), nb::arg("base_dir") = ".");

    m.def("make_first_build_scenario", &make_first_build_scenario, nb::arg("headwind_kt") = 40.0,
          nb::call_guard<nb::gil_scoped_release>());

    // -----------------------------------------------------------------------
    // Core simulation, replay, optimization (all release GIL)
    m.def("_simulate", &simulate, nb::arg("problem"), nb::arg("profile"), nb::arg("settings"),
          nb::call_guard<nb::gil_scoped_release>());

    m.def("_replay", [](const Problem& problem, const ProfileParams& profile, const Trajectory& candidate,
                        const ReplayTolerances& tolerances, const std::optional<SimSettings>& rollout) {
        nb::gil_scoped_release release;
        return replay(problem, profile, candidate, tolerances, rollout ? &*rollout : nullptr);
    }, nb::arg("problem"), nb::arg("profile"), nb::arg("candidate"),
       nb::arg("tolerances") = ReplayTolerances{}, nb::arg("rollout") = std::nullopt);

    m.def("_optimize", &optimize, nb::arg("problem"), nb::arg("baseline"), nb::arg("settings"),
          nb::call_guard<nb::gil_scoped_release>());

    // -----------------------------------------------------------------------
    // Batch execution on a native std::thread pool with GIL released
    m.def("_simulate_many", [](nb::sequence jobs_seq, int threads, bool summary_only) -> nb::object {
        std::vector<SimJob> jobs;
        std::vector<nb::object> kept_problems;
        const std::size_t n = nb::len(jobs_seq);
        jobs.reserve(n);
        kept_problems.reserve(n);
        for (nb::handle item : jobs_seq) {
            nb::tuple tup = nb::cast<nb::tuple>(item);
            nb::object prob_obj = nb::borrow(tup[0]);
            const Problem* prob = nb::cast<const Problem*>(prob_obj);
            ProfileParams prof = nb::cast<ProfileParams>(tup[1]);
            SimSettings st = nb::cast<SimSettings>(tup[2]);
            if (summary_only) st.record_samples = false;
            kept_problems.push_back(std::move(prob_obj));
            jobs.push_back(SimJob{prob, std::move(prof), std::move(st)});
        }

        if (summary_only) {
            std::vector<TrajectorySummary> out;
            {
                nb::gil_scoped_release release;
                out = run_thread_pool<TrajectorySummary>(jobs.size(), threads, [&](std::size_t i) {
                    const Trajectory tr = simulate(*jobs[i].problem, jobs[i].profile, jobs[i].settings);
                    return summarize_trajectory(tr);
                });
            }
            return nb::cast(std::move(out));
        }

        std::vector<Trajectory> out;
        {
            nb::gil_scoped_release release;
            out = run_thread_pool<Trajectory>(jobs.size(), threads, [&](std::size_t i) {
                return simulate(*jobs[i].problem, jobs[i].profile, jobs[i].settings);
            });
        }
        return nb::cast(std::move(out));
    }, nb::arg("jobs"), nb::arg("threads") = 0, nb::arg("summary_only") = false);

    m.def("_optimize_many", [](nb::sequence jobs_seq, int threads, bool summary_only) -> nb::object {
        std::vector<OptJob> jobs;
        std::vector<nb::object> kept_problems;
        const std::size_t n = nb::len(jobs_seq);
        jobs.reserve(n);
        kept_problems.reserve(n);
        for (nb::handle item : jobs_seq) {
            nb::tuple tup = nb::cast<nb::tuple>(item);
            nb::object prob_obj = nb::borrow(tup[0]);
            const Problem* prob = nb::cast<const Problem*>(prob_obj);
            ProfileParams base = nb::cast<ProfileParams>(tup[1]);
            OptimizerSettings os = nb::cast<OptimizerSettings>(tup[2]);
            kept_problems.push_back(std::move(prob_obj));
            jobs.push_back(OptJob{prob, std::move(base), std::move(os)});
        }

        if (summary_only) {
            std::vector<OptimizationSummary> out;
            {
                nb::gil_scoped_release release;
                out = run_thread_pool<OptimizationSummary>(jobs.size(), threads, [&](std::size_t i) {
                    const OptimizationResult res = optimize(*jobs[i].problem, jobs[i].baseline, jobs[i].settings);
                    return summarize_optimization(res);
                });
            }
            return nb::cast(std::move(out));
        }

        std::vector<OptimizationResult> out;
        {
            nb::gil_scoped_release release;
            out = run_thread_pool<OptimizationResult>(jobs.size(), threads, [&](std::size_t i) {
                return optimize(*jobs[i].problem, jobs[i].baseline, jobs[i].settings);
            });
        }
        return nb::cast(std::move(out));
    }, nb::arg("jobs"), nb::arg("threads") = 0, nb::arg("summary_only") = false);

    // -----------------------------------------------------------------------
    // Route compilation, warm-start restart/splice, and scenario assembly
    m.def("_compile_plan", [](const FlightPlan& plan, const CompileOptions& options) {
        Diagnostics diags;
        std::optional<CompiledRoute> route;
        {
            nb::gil_scoped_release release;
            route = compile_plan(plan, options, diags);
        }
        return std::make_pair(std::move(route), std::move(diags));
    }, nb::arg("plan"), nb::arg("options") = CompileOptions{});

    m.def("_restart_problem", [](const Problem& to, const Trajectory& previous, double t_restart) {
        Diagnostics diags;
        std::optional<Problem> prob;
        {
            nb::gil_scoped_release release;
            prob = restart_problem(to, previous, t_restart, diags);
        }
        return std::make_pair(std::move(prob), std::move(diags));
    }, nb::arg("to"), nb::arg("previous"), nb::arg("t_restart"));

    m.def("splice_trajectory", &splice_trajectory,
          nb::arg("prefix"), nb::arg("suffix"), nb::arg("t_split"),
          nb::arg("time_cost") = 0.0, nb::arg("soft") = SoftConstraintPolicy{},
          nb::call_guard<nb::gil_scoped_release>());

    m.def("remap_schedule", [](const ProfileParams& previous, const Problem& from, const Problem& to) {
        std::string note;
        return remap_schedule(previous, from, to, &note);
    }, nb::arg("previous"), nb::arg("from_problem"), nb::arg("to_problem"));

    m.def("distance_to_gate", &distance_to_gate, nb::arg("problem"), nb::arg("station"));
    m.def("station_at_distance_to_gate", &station_at_distance_to_gate, nb::arg("problem"), nb::arg("distance"));
    m.def("default_config_sequences", &default_config_sequences, nb::arg("aircraft"));
    m.def("auto_flap_detent", &auto_flap_detent, nb::arg("problem"));
    m.def("plan_fuel", [](const Problem& problem, const ProfileParams& baseline, const SimSettings& rollout) {
        Diagnostics diags;
        double fuel = 0.0;
        {
            nb::gil_scoped_release release;
            fuel = plan_fuel(problem, baseline, rollout, &diags);
        }
        return fuel;
    }, nb::arg("problem"), nb::arg("baseline") = ProfileParams{}, nb::arg("rollout") = SimSettings{});

    // -----------------------------------------------------------------------
    // Helpers & reporting
    m.def("pressure_altitude_of", &pressure_altitude_of,
          nb::arg("problem"), nb::arg("value"), nb::arg("datum"), nb::arg("setting"));
    m.def("estimate_tod_station", &estimate_tod_station, nb::arg("problem"), nb::arg("params"));
    m.def("plan_vertical_profile", &plan_vertical_profile,
          nb::arg("problem"), nb::arg("params"), nb::arg("auto_cruise") = false,
          nb::arg("decel_distance") = 30.0 * units::nm, nb::arg("tod_early") = 8.0 * units::nm);
    m.def("describe_profile", &describe_profile, nb::arg("profile"), nb::arg("problem"));
    m.def("trajectory_summary", &trajectory_summary, nb::arg("trajectory"));
    m.def("crossing_report", &crossing_report, nb::arg("trajectory"));
    m.def("margin_report", &margin_report, nb::arg("trajectory"), nb::arg("only_violations") = false);
    m.def("optimization_report", &optimization_report, nb::arg("result"), nb::arg("problem"));
    m.def("trajectory_json", &trajectory_json, nb::arg("trajectory"), nb::arg("profile"), nb::arg("problem"));
    m.def("format_utc", &format_utc, nb::arg("t_unix"));
    m.def("parse_utc", &parse_utc, nb::arg("iso8601"));
    m.def("baro_altitude", &atmosphere::baro_altitude, nb::arg("pressure_pa"), nb::arg("altimeter_setting_pa"));
    m.def("isa_pressure", &atmosphere::isa_pressure, nb::arg("pressure_altitude_m"));
    m.def("pressure_at_baro_altitude", &atmosphere::pressure_at_baro_altitude,
          nb::arg("baro_altitude_m"), nb::arg("altimeter_setting_pa"));
    m.def("cas_from_mach", &airdata::cas_from_mach, nb::arg("mach"), nb::arg("pressure_pa"));

    // EXPERIMENTAL sparse NLP (bindings_nlp.cpp): only in builds with the NLP.
#ifdef STRANGETIDE_PYTHON_NLP
    strangetide::python::register_nlp(m);
    m.attr("nlp_available") = true;
#else
    m.attr("nlp_available") = false;
#endif
}
