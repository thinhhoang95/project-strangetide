#include "strangetide/aircraft.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "strangetide/atmosphere.hpp"

namespace strangetide {

double SpeedPlacard::margin(const airdata::AirDataState& air) const {
    if (!active()) return kInf;
    return value - airdata::speed_in_basis(air, basis);
}

int AircraftModel::detent_index(const std::string& detent_name) const {
    for (std::size_t i = 0; i < flaps.size(); ++i) {
        if (flaps[i].name == detent_name) return static_cast<int>(i);
    }
    return -1;
}

AircraftModel::AeroCoeffs AircraftModel::aero_at(double flap_position) const {
    const double maxpos = static_cast<double>(flaps.size() - 1);
    const double pos = std::clamp(flap_position, 0.0, maxpos);
    const auto k = static_cast<std::size_t>(std::floor(pos));
    const FlapDetent& a = flaps[k];
    if (k + 1 >= flaps.size()) {
        return {a.cd_min, a.cl_at_cd_min, a.k_induced, a.cl_max, a.min_speed_ratio, a.n_struct_max};
    }
    const FlapDetent& b = flaps[k + 1];
    const double f = pos - static_cast<double>(k);
    auto lerp = [f](double x, double y) { return x + f * (y - x); };
    // Structural limit: the more restrictive of the two detents while in transit.
    const double nmax = f > 0.0 ? std::min(a.n_struct_max, b.n_struct_max) : a.n_struct_max;
    return {lerp(a.cd_min, b.cd_min),       lerp(a.cl_at_cd_min, b.cl_at_cd_min),
            lerp(a.k_induced, b.k_induced), lerp(a.cl_max, b.cl_max),
            lerp(a.min_speed_ratio, b.min_speed_ratio), nmax};
}

const SpeedPlacard& AircraftModel::vfe_for_position(double flap_position) const {
    static const SpeedPlacard kNone{};
    if (flap_position <= 1e-9) return flaps.empty() ? kNone : flaps.front().vfe;
    const auto idx = static_cast<std::size_t>(std::ceil(flap_position - 1e-9));
    return flaps[std::min(idx, flaps.size() - 1)].vfe;
}

namespace {
double correction(const FlapDetent& d, double ias) { return d.ias_correction.empty() ? 0.0 : d.ias_correction(ias); }
}  // namespace

double AircraftModel::cas_from_ias(double ias, double flap_position) const {
    const double maxpos = static_cast<double>(flaps.size() - 1);
    const double pos = std::clamp(flap_position, 0.0, maxpos);
    const auto k = static_cast<std::size_t>(std::floor(pos));
    const double f = pos - static_cast<double>(k);
    double delta = correction(flaps[k], ias);
    if (f > 0.0 && k + 1 < flaps.size()) delta += f * (correction(flaps[k + 1], ias) - delta);
    return ias + delta;
}

double AircraftModel::ias_from_cas(double cas, double flap_position) const {
    // CAS(IAS) is strictly increasing (validated), so bisection on a bracket is
    // exact to the tolerance for any calibration slope - unlike a fixed-point
    // iteration, which can stop short where the correction varies steeply.
    {
        const double maxpos = static_cast<double>(flaps.size() - 1);
        const double pos = std::clamp(flap_position, 0.0, maxpos);
        const auto k = static_cast<std::size_t>(std::floor(pos));
        const bool upper_empty = k + 1 >= flaps.size() || pos == static_cast<double>(k) ||
                                 flaps[k + 1].ias_correction.empty();
        if (flaps[k].ias_correction.empty() && upper_empty) return cas;  // identity calibration
    }
    double lo = cas - 60.0 * units::kt, hi = cas + 60.0 * units::kt;
    while (cas_from_ias(lo, flap_position) > cas) lo -= 60.0 * units::kt;
    while (cas_from_ias(hi, flap_position) < cas) hi += 60.0 * units::kt;
    for (int i = 0; i < 60 && hi - lo > 1e-9; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (cas_from_ias(mid, flap_position) < cas) lo = mid; else hi = mid;
    }
    return 0.5 * (lo + hi);
}

double AircraftModel::stall_eas(double mass, double flap_position, double n) const {
    const double clmax = aero_at(flap_position).cl_max;
    return std::sqrt(2.0 * mass * phys::g0 * std::max(n, 0.0) / (phys::rho0 * wing_area * clmax));
}

double AircraftModel::max_climb_thrust(double pressure_altitude, double mach, double isa_dev,
                                       bool* out_of_domain) const {
    const double per_engine = engines.max_climb_thrust(pressure_altitude, mach, out_of_domain);
    const double hot = std::max(0.0, isa_dev - engines.flat_rating_isa_dev);
    const double lapse = std::max(0.0, 1.0 - engines.thrust_lapse_per_K * hot);
    return engines.count * per_engine * lapse;
}

double AircraftModel::idle_thrust(double pressure_altitude, double mach, bool* out_of_domain) const {
    return engines.count * engines.idle_thrust(pressure_altitude, mach, out_of_domain);
}

double AircraftModel::fuel_flow(double total_thrust, double pressure_altitude, double mach, double ambient_T,
                                bool* out_of_domain) const {
    // Look up per-engine flow at the actual thrust per engine, then sum.
    const double per_engine_thrust = std::max(0.0, total_thrust / engines.count);
    const double ff_isa = engines.fuel_flow(pressure_altitude, mach, per_engine_thrust, out_of_domain);
    // Corrected-flow scaling: at fixed pressure altitude, Mach and thrust the
    // flow scales with sqrt(theta) between ISA and the actual temperature.
    const double t_isa = atmosphere::isa_temperature(pressure_altitude);
    return engines.count * ff_isa * std::sqrt(ambient_T / t_isa);
}

double AircraftModel::buffet_load_factor(double q, double mach, double mass, bool* ood) const {
    return q * wing_area * buffet_onset_cl(mach, ood) / (mass * phys::g0);
}

// ---------------------------------------------------------------------------
// Validation

namespace {

void require(bool ok, Diagnostics& d, const char* code, const std::string& msg, const std::string& where) {
    if (!ok) d.error(code, msg, where);
}

}  // namespace

void validate_aircraft(const AircraftModel& ac, Diagnostics& d) {
    const std::string id = ac.id.empty() ? "aircraft" : ac.id;
    require(ac.wing_area > 0, d, "aircraft.geometry", "wing area must be positive", id);
    require(ac.wing_span > 0, d, "aircraft.geometry", "wing span must be positive", id);
    if (ac.wing_area > 0 && ac.wing_span > 0) {
        const double ar = ac.aspect_ratio();
        if (ar < 4.0 || ar > 16.0) {
            d.warning("aircraft.aspect_ratio", "aspect ratio " + std::to_string(ar) + " is outside 4..16", id);
        }
    }
    require(ac.oew > 0 && ac.oew < ac.mzfw, d, "aircraft.mass", "require 0 < OEW < MZFW", id);
    require(ac.mzfw <= ac.mlw && ac.mlw <= ac.mtow, d, "aircraft.mass", "require MZFW <= MLW <= MTOW", id);
    require(ac.max_fuel > 0, d, "aircraft.mass", "max fuel must be positive", id);

    if (ac.flaps.empty()) {
        d.error("aircraft.flaps", "at least one (clean) flap detent is required", id);
    }
    for (std::size_t i = 0; i < ac.flaps.size(); ++i) {
        const FlapDetent& f = ac.flaps[i];
        const std::string w = id + ".flaps[" + f.name + "]";
        require(f.cd_min > 0, d, "aircraft.aero", "cd_min must be positive", w);
        require(f.k_induced > 0, d, "aircraft.aero", "k_induced must be positive", w);
        require(f.cl_max > 0, d, "aircraft.aero", "cl_max must be positive", w);
        require(f.min_speed_ratio >= 1.0, d, "aircraft.aero", "min_speed_ratio must be >= 1", w);
        require(f.n_struct_max > 1.0, d, "aircraft.limits", "structural load limit must exceed 1 g", w);
        if (i > 0) {
            require(f.extend_time > 0 && f.retract_time > 0, d, "aircraft.actuator",
                    "flap travel times must be positive", w);
            require(f.vfe.active(), d, "aircraft.placard", "extended detent needs a VFE placard", w);
            if (f.cl_max < ac.flaps[i - 1].cl_max) {
                d.warning("aircraft.aero", "cl_max decreases with flap extension", w);
            }
            if (i > 1 && f.vfe.active() && ac.flaps[i - 1].vfe.active()) {
                require(f.vfe.basis == ac.flaps[i - 1].vfe.basis, d, "aircraft.placard",
                        "VFE placards must share a speed basis", w);
                require(f.vfe.value <= ac.flaps[i - 1].vfe.value, d, "aircraft.placard",
                        "VFE must not increase with further extension", w);
            }
        }
        if (!f.ias_correction.empty()) {
            Diagnostics local;
            f.ias_correction.validate(local);
            if (f.ias_correction.dimensions() != 1) local.error("aircraft.calibration", "IAS correction must be 1-D", w);
            // Invertibility: CAS = IAS + delta(IAS) must increase with IAS.
            const auto& ax = f.ias_correction.axes().front().values;
            const auto& v = f.ias_correction.values();
            for (std::size_t k = 1; k < ax.size() && k < v.size(); ++k) {
                if ((ax[k] + v[k]) <= (ax[k - 1] + v[k - 1])) {
                    local.error("aircraft.calibration", "CAS must increase with IAS (non-invertible calibration)", w);
                    break;
                }
            }
            d.append(local);
        }
    }
    require(ac.cd_gear >= 0 && ac.cd_speedbrake >= 0, d, "aircraft.aero", "drag increments must be non-negative", id);
    require(ac.cl_speedbrake <= 0, d, "aircraft.aero", "speedbrake lift increment must be <= 0 (signed)", id);
    require(ac.speedbrake_max_flap_detent >= 0 && ac.speedbrake_max_flap_detent < ac.detent_count(), d,
            "aircraft.aero", "speedbrake_max_flap_detent must name a detent", id);
    require(ac.mcrit_0 > 0 && ac.mcrit_0 < 1.2 && ac.wave_drag_factor >= 0, d, "aircraft.aero",
            "wave drag parameters out of range", id);
    {
        Diagnostics local;
        ac.buffet_onset_cl.validate(local);
        if (!local.has_errors()) ac.buffet_onset_cl.require_positive(local);
        d.append(local);
    }
    require(ac.maneuver_reserve_g >= 1.0, d, "aircraft.limits", "maneuver reserve must be >= 1 g", id);

    // Engines
    const EngineModel& e = ac.engines;
    require(e.count >= 1, d, "aircraft.engines", "engine count must be >= 1", id);
    require(e.spool_tau_up > 0 && e.spool_tau_down > 0, d, "aircraft.engines", "spool time constants must be positive",
            id);
    require(e.thrust_lapse_per_K >= 0, d, "aircraft.engines", "thrust lapse must be non-negative", id);
    {
        Diagnostics local;
        e.max_climb_thrust.validate(local);
        e.idle_thrust.validate(local);
        e.fuel_flow.validate(local);
        if (!local.has_errors()) {
            if (e.max_climb_thrust.dimensions() != 2 || e.idle_thrust.dimensions() != 2) {
                local.error("aircraft.engines", "thrust tables must be (pressure altitude, Mach)", id);
            }
            if (e.fuel_flow.dimensions() != 3) {
                local.error("aircraft.engines", "fuel flow must be (pressure altitude, Mach, thrust per engine)", id);
            }
        }
        if (!local.has_errors()) {
            e.max_climb_thrust.require_positive(local);
            e.idle_thrust.require_nonnegative(local);
            e.fuel_flow.require_nonnegative(local);
            e.fuel_flow.require_monotone_increasing(2, local);
            // Rating consistency: idle below max climb everywhere on the climb grid.
            const auto& hp = e.max_climb_thrust.axes()[0].values;
            const auto& mach = e.max_climb_thrust.axes()[1].values;
            bool reported = false;
            for (std::size_t i = 0; i < hp.size() && !reported; ++i) {
                for (std::size_t j = 0; j < mach.size() && !reported; ++j) {
                    if (e.idle_thrust(hp[i], mach[j]) >= e.max_climb_thrust(hp[i], mach[j])) {
                        std::ostringstream os;
                        os << "idle thrust >= max climb thrust at Hp=" << hp[i] << " m, M=" << mach[j];
                        local.error("aircraft.engines", os.str(), id);
                        reported = true;
                    }
                }
            }
        }
        d.append(local);
    }

    // Placards and envelope
    require(ac.vmo.active() && ac.vmo.value > 0, d, "aircraft.placard", "VMO is required", id);
    require(ac.mmo.active() && ac.mmo.basis == airdata::SpeedBasis::Mach && ac.mmo.value > 0 && ac.mmo.value < 1.2, d,
            "aircraft.placard", "MMO must be a Mach number", id);
    require(ac.vle.active() && ac.vlo_extend.active() && ac.vlo_retract.active(), d, "aircraft.placard",
            "VLE, VLO extend and VLO retract are required", id);
    require(ac.max_operating_pressure_altitude > 0, d, "aircraft.envelope", "max operating altitude required", id);
    require(ac.bank_max_cmd > 0 && ac.bank_max_cmd <= ac.bank_max_phys && ac.bank_max_phys < 80 * units::deg, d,
            "aircraft.limits", "require 0 < commanded bank limit <= physical bank limit < 80 deg", id);
    require(ac.roll_rate_max > 0, d, "aircraft.limits", "roll rate limit must be positive", id);
    require(ac.tau_bank > 0 && ac.tau_gamma > 0, d, "aircraft.limits", "response time constants must be positive", id);
    require(ac.n_cmd_min < 1.0 && ac.n_cmd_max > 1.0, d, "aircraft.limits", "commanded load limits must bracket 1 g", id);
    require(ac.n_struct_min < ac.n_cmd_min, d, "aircraft.limits", "structural minimum must be below commanded minimum",
            id);
    require(ac.gear_extend_time > 0 && ac.gear_retract_time > 0, d, "aircraft.actuator",
            "gear transit times must be positive", id);
    require(ac.speedbrake_extend_rate > 0 && ac.speedbrake_retract_rate > 0, d, "aircraft.actuator",
            "speedbrake rates must be positive", id);
    for (std::size_t s = 0; s < ac.approach_sequences.size(); ++s) {
        int last_flap = 0;
        for (const std::string& step : ac.approach_sequences[s]) {
            if (step == "GEAR" || step == "SB+" || step == "SB-") continue;
            const int k = ac.detent_index(step);
            if (k < 0) {
                d.error("aircraft.sequence", "unknown step '" + step + "' in approach sequence " + std::to_string(s), id);
            } else if (k <= last_flap) {
                d.error("aircraft.sequence", "flap steps must extend monotonically in approach sequence " +
                                                 std::to_string(s), id);
            } else {
                last_flap = k;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Synthetic twinjet

namespace {

Table ias_offset_table(const std::string& name, double delta_kt) {
    TableAxis ax{"ias", "m/s", {50 * units::kt, 400 * units::kt}};
    return Table(name, "m/s", {ax}, {delta_kt * units::kt, delta_kt * units::kt});
}

SpeedPlacard ias_placard(double kt) { return {kt * units::kt, airdata::SpeedBasis::IAS}; }

}  // namespace

AircraftModel make_synthetic_twinjet() {
    AircraftModel ac;
    ac.id = "SYN-TWIN-1";
    ac.name = "Synthetic A320-class twinjet";
    ac.airframe = "synthetic";
    ac.engine_variant = "synthetic 2x high-bypass turbofan";
    ac.version = "0.1.0";
    ac.provenance =
        "Synthetic engineering placeholder generated by make_synthetic_twinjet(). "
        "Not type data; do not use for accuracy claims.";
    ac.synthetic = true;

    ac.wing_area = 122.6;
    ac.wing_span = 34.1;
    ac.oew = 42600;
    ac.mzfw = 62500;
    ac.mtow = 78000;
    ac.mlw = 66000;
    ac.max_fuel = 18700;

    //            name    cd_min  cl@cdmin k      clmax ratio  vfe  ext ret nmax corr
    struct Row { const char* n; double cd, cl0, k, clmax, ratio, vfe, ext, ret, nmax, corr; };
    const Row rows[] = {
        {"0", 0.0240, 0.10, 0.0375, 1.45, 1.30, 0, 0, 0, 2.5, 0.0},
        {"1", 0.0330, 0.30, 0.0400, 2.00, 1.25, 230, 8, 6, 2.0, 2.0},
        {"2", 0.0480, 0.55, 0.0420, 2.30, 1.23, 200, 7, 6, 2.0, 3.0},
        {"3", 0.0620, 0.70, 0.0440, 2.50, 1.23, 185, 6, 5, 2.0, 3.5},
        {"FULL", 0.0850, 0.85, 0.0460, 2.80, 1.23, 177, 8, 7, 2.0, 4.0},
    };
    for (const Row& r : rows) {
        FlapDetent f;
        f.name = r.n;
        f.cd_min = r.cd;
        f.cl_at_cd_min = r.cl0;
        f.k_induced = r.k;
        f.cl_max = r.clmax;
        f.min_speed_ratio = r.ratio;
        if (r.vfe > 0) f.vfe = ias_placard(r.vfe);
        f.extend_time = r.ext;
        f.retract_time = r.ret;
        f.n_struct_max = r.nmax;
        if (r.corr != 0.0) f.ias_correction = ias_offset_table(std::string("ias_correction.") + r.n, r.corr);
        ac.flaps.push_back(std::move(f));
    }
    ac.cd_gear = 0.020;
    ac.cd_speedbrake = 0.030;
    ac.cl_speedbrake = -0.10;
    ac.speedbrake_max_flap_detent = 3;
    ac.mcrit_0 = 0.80;
    ac.mcrit_cl_slope = 0.10;
    ac.wave_drag_factor = 20.0;
    ac.buffet_onset_cl = Table("buffet_onset_cl", "1", {TableAxis{"mach", "1", {0.2, 0.5, 0.6, 0.7, 0.75, 0.8, 0.85, 0.9}}},
                               {1.25, 1.10, 1.00, 0.88, 0.80, 0.70, 0.56, 0.40});
    ac.maneuver_reserve_g = 1.3;

    // Engine tables from simple parametric shapes (per engine, ISA).
    std::vector<double> hp;
    for (int h = -1000; h <= 13000; h += 1000) hp.push_back(h);
    std::vector<double> mach;
    for (int i = 0; i <= 9; ++i) mach.push_back(0.1 * i);
    const std::vector<double> thrust = {0, 2000, 5000, 10000, 20000, 30000, 40000, 60000, 80000, 100000, 120000};
    std::vector<double> mcl, idle, ff;
    for (double h : hp) {
        const auto pt = atmosphere::isa(h);
        const double delta = pt.p / phys::p0;
        const double theta = pt.T / phys::T0;
        for (double m : mach) {
            mcl.push_back(100e3 * std::pow(delta, 0.85) * (1.0 - 0.3 * m + 0.1 * m * m));
            idle.push_back(100e3 * delta * (0.035 + 0.02 * m));
            for (double t : thrust) {
                ff.push_back(std::sqrt(theta) * (1.05e-5 + 0.75e-5 * m) * t + 0.05 * delta / std::sqrt(theta));
            }
        }
    }
    const TableAxis hp_ax{"pressure_altitude", "m", hp};
    const TableAxis mach_ax{"mach", "1", mach};
    const TableAxis thrust_ax{"thrust_per_engine", "N", thrust};
    ac.engines.count = 2;
    ac.engines.max_climb_thrust = Table("engines.max_climb_thrust", "N", {hp_ax, mach_ax}, mcl);
    ac.engines.idle_thrust = Table("engines.idle_thrust", "N", {hp_ax, mach_ax}, idle);
    ac.engines.fuel_flow = Table("engines.fuel_flow", "kg/s", {hp_ax, mach_ax, thrust_ax}, ff);
    ac.engines.flat_rating_isa_dev = 15.0;
    ac.engines.thrust_lapse_per_K = 0.01;
    ac.engines.spool_tau_up = 4.0;
    ac.engines.spool_tau_down = 3.0;

    ac.vmo = ias_placard(350);
    ac.mmo = {0.82, airdata::SpeedBasis::Mach};
    ac.vle = ias_placard(280);
    ac.vlo_extend = ias_placard(250);
    ac.vlo_retract = ias_placard(220);
    ac.max_operating_pressure_altitude = 39800 * units::ft;

    ac.bank_max_cmd = 25 * units::deg;
    ac.bank_max_phys = 33 * units::deg;
    ac.roll_rate_max = 7 * units::deg;
    ac.tau_bank = 1.5;
    ac.tau_gamma = 3.0;
    ac.n_cmd_min = 0.8;
    ac.n_cmd_max = 1.2;
    ac.n_struct_min = -1.0;

    ac.gear_extend_time = 10.0;
    ac.gear_retract_time = 8.0;
    ac.speedbrake_extend_rate = 0.3;
    ac.speedbrake_retract_rate = 0.2;
    return ac;
}

AircraftModel make_b737_800_prior() {
    AircraftModel ac;
    ac.id = "B738-PRIOR";
    ac.name = "Boeing 737-800 public-data prior";
    ac.airframe = "B737-800 (winglets not modelled separately)";
    ac.engine_variant = "2x CFM56-7B26 (116.99 kN)";
    ac.version = "0.1.0";
    ac.provenance =
        "Geometry, masses, clean polar (CD0 0.019, k 0.042) and gear increment from OpenAP b738.yml/dragpolar "
        "(LGPL-3.0). CFM56-7B26 rated thrust and LTO fuel flows (idle 0.113, app 0.338, climb-out 0.999, "
        "take-off 1.221 kg/s) from the ICAO engine emissions databank via OpenAP engines.csv; quadratic fit in "
        "corrected thrust with a Mach factor (1 + 1.35 M) set to give a cruise TSFC of about 1.75e-5 kg/(N s). "
        "VMO 340 kt, MMO 0.82, VLE 320 kt, VLO 270/235 kt, flap placards per detent from public 737NG "
        "limitations. Flap increments, C_Lmax, buffet onset and transient constants are engineering estimates. "
        "Uncalibrated prior: not validated against measured performance.";
    ac.synthetic = false;

    ac.wing_area = 124.6;
    ac.wing_span = 34.32;
    ac.oew = 41400;
    ac.mzfw = 62700;
    ac.mtow = 79000;
    ac.mlw = 66300;
    ac.max_fuel = 20800;  // 26,000 L at 0.80 kg/L

    //            name  cd_min  cl0   k      clmax ratio vfe  ext ret nmax
    struct Row { const char* n; double cd, cl0, k, clmax, ratio, vfe, ext, ret, nmax; };
    const Row rows[] = {
        {"0", 0.0190, 0.00, 0.0420, 1.30, 1.30, 0, 0, 0, 2.5},
        {"1", 0.0230, 0.10, 0.0440, 1.60, 1.30, 250, 7, 6, 2.0},
        {"2", 0.0260, 0.15, 0.0450, 1.70, 1.28, 250, 4, 4, 2.0},
        {"5", 0.0310, 0.25, 0.0460, 1.85, 1.28, 250, 6, 5, 2.0},
        {"10", 0.0380, 0.35, 0.0470, 2.00, 1.25, 210, 4, 4, 2.0},
        {"15", 0.0450, 0.45, 0.0480, 2.10, 1.25, 200, 4, 4, 2.0},
        {"25", 0.0580, 0.60, 0.0500, 2.30, 1.23, 190, 6, 5, 2.0},
        {"30", 0.0700, 0.70, 0.0520, 2.40, 1.23, 175, 4, 4, 2.0},
        {"40", 0.0900, 0.80, 0.0540, 2.50, 1.23, 162, 7, 6, 2.0},
    };
    for (const Row& r : rows) {
        FlapDetent f;
        f.name = r.n;
        f.cd_min = r.cd;
        f.cl_at_cd_min = r.cl0;
        f.k_induced = r.k;
        f.cl_max = r.clmax;
        f.min_speed_ratio = r.ratio;
        if (r.vfe > 0) f.vfe = ias_placard(r.vfe);
        f.extend_time = r.ext;
        f.retract_time = r.ret;
        f.n_struct_max = r.nmax;
        ac.flaps.push_back(std::move(f));
    }
    ac.cd_gear = 0.017;
    ac.cd_speedbrake = 0.025;
    ac.cl_speedbrake = -0.15;
    ac.speedbrake_max_flap_detent = ac.detent_index("10");
    ac.mcrit_0 = 0.81;
    ac.mcrit_cl_slope = 0.10;
    ac.wave_drag_factor = 20.0;
    ac.buffet_onset_cl = Table("buffet_onset_cl", "1",
                               {TableAxis{"mach", "1", {0.3, 0.5, 0.6, 0.7, 0.75, 0.78, 0.8, 0.82, 0.85}}},
                               {1.20, 1.05, 0.95, 0.82, 0.75, 0.70, 0.65, 0.58, 0.45});
    ac.maneuver_reserve_g = 1.3;

    std::vector<double> hp;
    for (int h = -1000; h <= 13000; h += 1000) hp.push_back(h);
    std::vector<double> mach;
    for (int i = 0; i <= 9; ++i) mach.push_back(0.1 * i);
    const std::vector<double> thrust = {0, 2000, 5000, 10000, 20000, 30000, 40000, 60000, 80000, 100000, 120000};
    // ICAO LTO fit (sea-level static, per engine): FF[kg/s] = a + b T + c T^2, T in kN.
    const double a = 0.050918, b = 0.0073981, c = 2.2244e-5;
    std::vector<double> mcl, idle, ff;
    for (double h : hp) {
        const auto pt = atmosphere::isa(h);
        const double delta = pt.p / phys::p0;
        const double theta = pt.T / phys::T0;
        for (double m : mach) {
            mcl.push_back(105e3 * std::pow(delta, 0.85) * (1.0 - 0.3 * m + 0.1 * m * m));
            idle.push_back(116.99e3 * delta * (0.045 + 0.02 * m));
            for (double t : thrust) {
                const double corrected_kn = t / delta / 1000.0;
                const double ff_corr = a + b * corrected_kn + c * corrected_kn * corrected_kn;
                ff.push_back(delta * std::sqrt(theta) * ff_corr * (1.0 + 1.35 * m));
            }
        }
    }
    const TableAxis hp_ax{"pressure_altitude", "m", hp};
    const TableAxis mach_ax{"mach", "1", mach};
    const TableAxis thrust_ax{"thrust_per_engine", "N", thrust};
    ac.engines.count = 2;
    ac.engines.max_climb_thrust = Table("engines.max_climb_thrust", "N", {hp_ax, mach_ax}, mcl);
    ac.engines.idle_thrust = Table("engines.idle_thrust", "N", {hp_ax, mach_ax}, idle);
    ac.engines.fuel_flow = Table("engines.fuel_flow", "kg/s", {hp_ax, mach_ax, thrust_ax}, ff);
    ac.engines.flat_rating_isa_dev = 15.0;
    ac.engines.thrust_lapse_per_K = 0.01;
    ac.engines.spool_tau_up = 3.5;
    ac.engines.spool_tau_down = 2.5;

    ac.vmo = ias_placard(340);
    ac.mmo = {0.82, airdata::SpeedBasis::Mach};
    ac.vle = ias_placard(320);
    ac.vlo_extend = ias_placard(270);
    ac.vlo_retract = ias_placard(235);
    ac.max_operating_pressure_altitude = 41000 * units::ft;

    ac.bank_max_cmd = 25 * units::deg;
    ac.bank_max_phys = 35 * units::deg;
    ac.roll_rate_max = 7 * units::deg;
    ac.tau_bank = 1.5;
    ac.tau_gamma = 3.0;
    ac.n_cmd_min = 0.8;
    ac.n_cmd_max = 1.2;
    ac.n_struct_min = -1.0;

    ac.gear_extend_time = 8.0;
    ac.gear_retract_time = 7.0;
    ac.speedbrake_extend_rate = 0.5;
    ac.speedbrake_retract_rate = 0.33;
    ac.approach_sequences = {
        {"1", "5", "GEAR", "15"},
        {"1", "5", "15", "GEAR"},
        {"1", "5", "10", "15", "GEAR"},
        {"SB+", "1", "5", "GEAR", "15"},
    };
    return ac;
}

}  // namespace strangetide
