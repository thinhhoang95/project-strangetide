#pragma once

// Solver-side warm start for the sparse NLP (plan section 3, decision table
// row "Scaling and initialization"): the previous accepted trajectory and its
// multipliers, stored per phase in physical units, so a re-solve can reuse them
// directly (same structure) or splice them by phase (structure change).
//
// Per phase: identity, normalized mesh, primal states / controls / duration,
// and the Ipopt multipliers of the variable bounds (lam_x) and of every
// constraint block (lam_g): defects, the phase linkage, path constraints by
// name at the nodes, and event constraints by name.
//
// Multiplier conventions used when the mesh or the structure changes:
//  - defect and linkage multipliers approximate the costate at the interval
//    end: interpolated in normalized time, not scaled;
//  - an interior node multiplier (path constraint or state bound) is a density
//    times the node's trapezoidal weight: interpolated, then scaled by
//    w_new / w_old; at the phase's end nodes it can carry an O(1) impulse (a
//    level-off, a fixed state) and is copied unscaled;
//  - control-bound and midpoint multipliers scale with the interval length;
//  - event and duration multipliers are copied by name.
// A span change by a factor r (splicing) scales the interval lengths, so every
// length-proportional multiplier by r as well; a linkage multiplier is kept only
// when the previous phase is the same predecessor, matched too.
//
// CasADi-free: this runs (and is tested) in every toolchain.

#include <map>
#include <string>
#include <vector>

#include "strangetide/nlp/phases.hpp"

namespace strangetide::nlp {

struct PhaseRecord {
    std::string id;
    PhaseKind kind = PhaseKind::Descent;
    std::vector<double> tau;  // N + 1
    double t0 = 0, duration = 0;
    double s_begin = 0, s_end = 0;
    std::string anchor_label;
    double anchor_station = 0;
    std::vector<NlpX> x;   // N + 1 node states
    std::vector<NlpX> xm;  // N interval midpoints (collocation), may be empty
    std::vector<NlpU> u;   // N controls (piecewise constant)

    bool has_duals = false;
    double lam_duration = 0;
    double lam_t0 = 0;
    double lam_tlink = 0;
    std::vector<NlpX> lam_x;           // N + 1
    std::vector<NlpX> lam_xm;          // N
    std::vector<NlpU> lam_u;           // N
    std::vector<NlpX> lam_defect;      // N: end-of-interval defects (continuity)
    std::vector<NlpX> lam_defect_mid;  // N: midpoint defects (collocation)
    NlpX lam_link{};                   // linkage to the previous phase
    std::map<std::string, std::vector<double>> lam_path;      // N + 1 per path-constraint name (nodes)
    std::map<std::string, std::vector<double>> lam_path_mid;  // N per name (interval midpoints, collocation)
    std::map<std::string, double> lam_event;              // per event-constraint name

    [[nodiscard]] int intervals() const { return static_cast<int>(tau.size()) - 1; }
};

struct SoftSlack {
    double slack = 0;  // shortfall beyond tolerance, in `unit` (s, ft, kt or Mach)
    std::string unit;  // "s", "ft", "kt", "Mach"
};

struct WarmStart {
    std::string transcription;  // e.g. "dms-rk4x2", "hermite-simpson"
    std::string source;         // "rollout", "nlp", "splice"
    bool has_duals = false;
    // The multipliers come from an optimal solve (Ipopt Solve_Succeeded). Those of
    // an "acceptable" stop or a failure are not used for a dual warm start.
    bool duals_optimal = false;
    // Spliced across a structure change: some phases filled or remapped (zero
    // multipliers, a rollout primal), spans rescaled or phases dropped. A dual
    // warm start from it uses moderate Ipopt options (NlpSettings::partial_warm_*).
    bool partial = false;
    double gate_station = 0;
    double t0 = 0, t_end = 0;
    double objective = kNaN;
    std::vector<PhaseRecord> phases;
    // Soft-constraint shortfalls predicted by the NLP (keyed by native margin id,
    // against the un-insetted met bounds) and the NLP slack variables / bound
    // multipliers (in penalty units: s, ft or kt-equivalent) for warm starts.
    std::map<std::string, SoftSlack> soft_slacks;
    std::map<std::string, double> soft_slack_vars;
    std::map<std::string, double> lam_soft_slack;

    [[nodiscard]] const PhaseRecord* find(const std::string& id) const;
    [[nodiscard]] std::size_t size() const { return phases.size(); }
};

// The record re-interpolated onto a new normalized mesh (same phase).
PhaseRecord remesh(const PhaseRecord& r, const std::vector<double>& tau);

// Every phase of `spec` present with its mesh (ids and node counts match).
bool compatible(const WarmStart& w, const ArrivalSpec& spec, std::string* why = nullptr);

struct SpliceOptions {
    // A phase without a counterpart in the previous solution takes its primal
    // from the guess (a rollout segment), or from the previous trajectory by
    // distance to the gate. Its duals start at zero in both cases.
    enum class Unmatched { FromGuess, DistanceToGate };
    Unmatched unmatched = Unmatched::FromGuess;
    bool keep_duals = true;
};

struct SpliceReport {
    std::vector<std::string> matched;   // same identity: normalized time, stations mapped onto the new span
    std::vector<std::string> remapped;  // new identity: primal by distance to the gate
    std::vector<std::string> filled;    // new identity: primal from the guess, zero duals
    std::vector<std::string> dropped;   // previous phases without a counterpart
    [[nodiscard]] std::string summary() const;
};

// Initial point for `spec` from a previous solution `prev` (possibly another
// phase structure and route). `guess` is a primal initial point on `spec`
// itself (from a rollout); it supplies the phases that cannot be spliced and
// the guesses of floating boundaries.
//  - Same identity: re-meshed by normalized time with every multiplier; the
//    stations are mapped affinely from the old phase span onto the new one,
//    whose fixed ends are the new event stations and whose floating ends keep
//    their distance to the phase's anchor fix (distance to the gate for the
//    descent), never past that anchor. The duration scales with the span.
//  - New identity: see SpliceOptions::Unmatched; a filled phase is mapped onto
//    the span left by its predecessor (no station jump at the linkage).
// Distances to the gate exclude the holding laps on both sides (a hold
// inserted or removed does not shift the descent).
WarmStart splice_warm_start(const WarmStart& prev, const ArrivalSpec& spec, const WarmStart& guess,
                            const SpliceOptions& options = {}, SpliceReport* report = nullptr);

// Duals removed (a cold start from the same primal point).
WarmStart primal_only(const WarmStart& w);

}  // namespace strangetide::nlp
