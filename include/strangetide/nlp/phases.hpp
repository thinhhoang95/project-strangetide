#pragma once

// Phase sequence of the sparse multiphase NLP (plan section 3: "choose one
// fixed legal sequence, normalize each phase to tau in [0, 1], optimize a
// positive duration T_k"). The sequence is derived from the compiled route and
// a native (rollout or optimizer) trajectory:
//   cruise (level at the cruise pressure altitude) -> holds (level) -> TOD ->
//   descent (clean) -> 10,000 ft speed-limit capture -> configuration steps,
//   each a fixed-duration transit phase (flap or gear moving at its physical
//   rate) followed by a steady configured phase -> gate.
// Restricted fixes (altitude, speed, RTA) and hold entry/exit are phase
// boundaries with a station event equality, so every crossing time is a
// phase-end time and every window is checked at the actual crossing.
//
// CasADi-free.

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "strangetide/nlp/arrival_model.hpp"
#include "strangetide/optimizer.hpp"

namespace strangetide::nlp {

enum class PhaseKind { Cruise, Hold, Descent, Transit, Config };
std::string_view to_string(PhaseKind kind);

// A window at a phase-end event, in a basis the NLP evaluates directly.
struct WindowSpec {
    enum class Kind { Time, Altitude, Speed };
    Kind kind = Kind::Time;
    std::string id;         // the simulator's margin id ("rta.<leg>", "alt.<leg>", "gate.speed", ...)
    double lower = -kInf, upper = kInf;  // s; m in `datum`; m/s CAS or Mach
    AltitudeDatum datum = AltitudeDatum::Qnh;
    double setting = phys::p0;
    bool mach = false;      // speed: bound on Mach (else CAS; IAS converted with the phase-end calibration)
    std::string published;
};

// An upper (or lower, for the cruise Mach range) speed bound in force at every
// node of a phase, with a back-off for between-node excursions.
struct SpeedCapSpec {
    std::string id;  // "vmo", "mmo", "vfe", "vle", "vlo_extend", "speed_limit", "cap.<leg>", "hold_speed", "cruise_mach"
    bool mach = false;
    bool lower = false;
    double value = 0;    // m/s CAS or Mach, as enforced by the NLP (back-off included)
    double backoff = 0;  // the published limit is value + backoff (replay checks that)
};

struct PhaseSpec {
    std::string id;     // identity for warm starts: "<kind>[<from>><to>]"
    PhaseKind kind = PhaseKind::Descent;
    std::string from, to;
    PhaseConfig config;
    std::string config_name;  // "clean", "F1", "F2+GEAR", ...
    bool speedbrake = false;
    double gamma_min = -7 * units::deg, gamma_max = 0.0;
    std::vector<double> tau;  // normalized mesh nodes, 0 .. 1 (N + 1)
    double duration_lb = 0.5, duration_ub = 3600.0, duration_guess = 60.0;
    double t_begin_guess = 0, s_begin_guess = 0, s_end_guess = 0;

    enum class End { Free, Station, BaroAltitude };
    End end = End::Free;
    double end_station = 0;                      // End::Station
    double end_altitude = 0, end_setting = phys::p0;  // End::BaroAltitude (QNH datum)
    bool gate = false;                           // the last phase: ends at the gate
    int end_leg = -1;                            // plan leg whose crossing ends the phase (station events)
    std::vector<WindowSpec> end_windows;
    double station_jump = 0;  // added to s at the phase start (an early hold exit skips the remaining laps)

    // Path constraints at the nodes.
    std::vector<SpeedCapSpec> caps;
    bool level = false;         // Hp equal at every node (cruise: the cruise level; hold: its entry level)
    double level_hp = kNaN;     // cruise: the fixed level; NaN = the phase's first node
    bool buffet = false;        // clean: n_buffet >= n
    bool buffet_reserve = false;
    bool ceiling = false;
    double min_speed_backoff = 1.0 * units::kt;  // EAS above the minimum operating speed

    // Anchor: the next boundary with a fixed station (fix or gate) at or after the end.
    std::string anchor_label;
    double anchor_station = 0;
    int leg_index = -1;  // route leg being flown at the phase end (reports)

    [[nodiscard]] int intervals() const { return static_cast<int>(tau.size()) - 1; }
};

struct ArrivalSpec {
    std::vector<PhaseSpec> phases;
    double t0 = 0;        // initial time (elapsed s)
    NlpX x0{};            // initial state (fixed)
    double flap0 = 0, gear0 = 0;
    std::string start_label = "START";
    double gate_station = 0;
    int gate_leg = -1;
    double mass_min_end = 0;   // reserve: zero-fuel mass + final reserve + gate-to-landing burn
    double mass_max_end = kInf;  // landing: MLW + gate-to-landing burn
    double time_cost = 0;      // kg/s
    double zero_fuel_mass = 0;
    std::string note;

    [[nodiscard]] int find(const std::string& id) const;
    [[nodiscard]] int total_intervals() const;
};

struct SpecOptions {
    double start_time = 0;      // NLP start (elapsed s along the native trajectory); NaN: the first cruise capture
    double cruise_dt = 100.0;   // target interval length per phase kind, s
    double hold_dt = 20.0;
    double descent_dt = 40.0;
    double config_dt = 12.0;
    int transit_intervals = 2;
    int min_cruise = 3, min_hold = 6, min_descent = 4, min_config = 2;
    double cruise_mach_lo = 0.74, cruise_mach_hi = 0.80;  // admissible cruise Mach (the native search bounds)
    double placard_backoff = 1.0 * units::kt;  // CAS back-off below every placard / cap
    double mach_backoff = 0.002;
    // Back-offs inside every window at a fix or the gate, sized to the replay
    // agreement (1 s): about 1 s of a 0.7 kt/s deceleration or a 1500 ft/min descent.
    double window_speed_inset = 2.0 * units::kt;
    double window_mach_inset = 0.003;
    double window_altitude_inset = 30.0 * units::ft;
    double window_time_inset = 1.0;  // s
    double min_steady = 0.5;    // s, shortest steady configured phase
    double min_final = 10.0;    // s, shortest stabilized (final configuration) phase before the gate
};

// Derive the phase sequence and its guesses from a native trajectory (rolled out
// with dense samples: sample_interval <= 2 s).
std::optional<ArrivalSpec> derive_arrival_spec(const Problem& problem, const ProfileParams& profile,
                                               const Trajectory& native, const SpecOptions& options,
                                               Diagnostics& diags);

// The surrogates of an arrival: stations from 5 NM before the start to 5 NM past
// the gate, times from 15 min before the start to 1.5 x the guessed duration
// plus 30 min (trial iterates may fly slower).
Surrogates surrogates_for(const Problem& problem, const ArrivalSpec& spec, const SurrogateOptions& options,
                          Diagnostics& diags);

// Replace the mesh of one phase (normalized nodes, 0 .. 1).
void set_mesh(PhaseSpec& phase, std::vector<double> tau);
std::vector<double> uniform_mesh(int intervals);

}  // namespace strangetide::nlp
