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

#include "strangetide/guidance.hpp"
#include "strangetide/nlp/arrival_model.hpp"
#include "strangetide/optimizer.hpp"

namespace strangetide::nlp {

enum class PhaseKind { Climb, Cruise, Hold, Descent, Transit, Config };
std::string_view to_string(PhaseKind kind);

// A window at a phase-end event, in a basis the NLP evaluates directly. The
// lower and upper bounds of one restriction in one basis are one window (an AT
// or narrow window whose insets would cross collapses to its midpoint); a
// restriction with bounds in two bases (CAS below, Mach above) gives one
// window per basis.
struct WindowSpec {
    enum class Kind { Time, Altitude, Speed };
    Kind kind = Kind::Time;
    std::string id;         // the simulator's margin id ("rta.<leg>", "alt.<leg>", "gate.speed", ...)
    double lower = -kInf, upper = kInf;  // as enforced (insets applied): s; m in `datum`; m/s CAS or Mach
    // Un-insetted met bounds (published +- tolerance), used to compute the NLP's
    // predicted shortfall identically to MarginRecord::slack() when `soft` is set.
    double met_lower = -kInf, met_upper = kInf;
    bool soft = false;      // Problem::soft enables slack + quadratic/linear penalty on this window
    AltitudeDatum datum = AltitudeDatum::Qnh;
    double setting = phys::p0;
    bool mach = false;      // speed: bound on Mach (else CAS; IAS converted with the phase-end calibration)
    std::string published;
};

// An upper (or lower, for the cruise Mach range) speed bound in force at every
// node of a phase, with a back-off for between-node excursions.
struct SpeedCapSpec {
    // "vmo", "mmo", "vfe", "vle", "vlo_extend", "speed_limit", "hold_speed",
    // "cruise_mach", "procedure.speed_persistence.<leg>[#n][ [Mach]]"
    std::string id;
    bool mach = false;
    bool lower = false;
    double value = 0;    // m/s CAS or Mach, as enforced by the NLP (back-off included)
    double backoff = 0;  // the published limit is value + backoff (replay checks that)
    // The speed limit below its altitude: the cap is max(value + backoff,
    // Vmin clean + 10 kt) - backoff at every node (Vmin clean from the node's
    // mass and air data), as effective_speed_limit_cas() applies it.
    bool speed_limit_floor = false;
    bool soft = false;      // Problem::soft.speed on procedure.speed_persistence.*
    std::string soft_id;    // native margin id ("procedure.speed_persistence.<leg>") when soft
    double tolerance = 0;   // native margin tolerance (m/s CAS or Mach) for slack measurement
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

    enum class End { Free, Station, BaroAltitude, PressureAltitude };
    End end = End::Free;
    double end_station = 0;                           // End::Station
    double end_altitude = 0, end_setting = phys::p0;  // End::BaroAltitude (QNH) or End::PressureAltitude (Hp)
    bool gate = false;                           // the last phase: ends at the gate
    int end_leg = -1;                            // plan leg whose crossing ends the phase (station events)
    std::vector<WindowSpec> end_windows;
    // Longest interval for the phase kind (s): mesh refinement splits longer ones.
    double max_interval = kInf;

    // Path constraints at the nodes.
    std::vector<SpeedCapSpec> caps;
    bool level = false;         // Hp equal at every node (cruise: the cruise level; hold: its entry level)
    double level_hp = kNaN;     // cruise: the fixed level; NaN = the phase's first node
    bool buffet = false;        // clean: n_buffet >= n
    bool buffet_reserve = false;
    bool ceiling = false;
    double max_bank = kInf;     // rad, finite when the phase can reach an arc: the coordinated turn's bank limit
    double min_speed_backoff = 1.0 * units::kt;  // EAS above the minimum operating speed

    // Anchor: the next boundary with a fixed station (fix or gate) at or after the end.
    std::string anchor_label;
    double anchor_station = 0;
    int leg_index = -1;  // route leg being flown at the phase end (reports)

    [[nodiscard]] int intervals() const { return static_cast<int>(tau.size()) - 1; }
};

struct ArrivalSpec {
    std::vector<PhaseSpec> phases;
    // Soft windows on a route crossing coincident with the NLP start (t0, x0),
    // evaluated by replay at t0 so the NLP's predicted shortfalls match it.
    std::vector<WindowSpec> start_windows;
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
    double climb_dt = 40.0;     // target interval length per phase kind, s
    double cruise_dt = 100.0;
    double hold_dt = 20.0;
    double descent_dt = 40.0;
    double config_dt = 12.0;
    int transit_intervals = 2;
    int min_climb = 4, min_cruise = 3, min_hold = 6, min_descent = 4, min_config = 2;
    // Admissible cruise Mach (0: unbounded). Pass the native search bounds
    // (OptimizerSettings::bounds.mach_min / mach_max) to keep the NLP inside them;
    // a fixed default would be wrong for a low cruise level or another type.
    double cruise_mach_lo = 0.0, cruise_mach_hi = 0.0;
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
    double max_interval_factor = 2.0;  // PhaseSpec::max_interval = factor x the kind's target interval
    double bank_backoff = 0.5 * units::deg;  // below AircraftModel::bank_max_cmd in turns
    int arc_intervals = 3;  // mesh intervals across every arc inside a phase (0: uniform mesh only)
    double arc_dt = 10.0;   // s: longest interval across an arc
    double kink_node_offset = 10.0;  // s: mesh nodes at a weather kink crossing and this far either side (0: none)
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

// Persisting speed limits with the simulator's semantics: at a crossing of
// `leg`, a fix that clears them empties `caps`; then the leg's maximum speeds
// are added when they persist (procedure legs with
// ProfileParams::persist_procedure_speed_limits, every leg with
// persist_all_speed_limits, or the leg's own flag), in their published basis
// (a CAS/Mach pair stays a pair; within a basis the tighter cap wins).
bool is_procedure_leg(const PlanLeg& leg);
void persist_speed_limits(std::vector<GuidanceState::SpeedCap>& caps, const PlanLeg& leg, int leg_index,
                          const ProfileParams& profile);

// Replace the mesh of one phase (normalized nodes, 0 .. 1).
void set_mesh(PhaseSpec& phase, std::vector<double> tau);
std::vector<double> uniform_mesh(int intervals);

}  // namespace strangetide::nlp
