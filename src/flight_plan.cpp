#include "strangetide/flight_plan.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace strangetide {

namespace {
constexpr std::array<std::pair<LegType, std::string_view>, 23> kLegNames = {{
    {LegType::IF, "IF"}, {LegType::TF, "TF"}, {LegType::RF, "RF"}, {LegType::CF, "CF"}, {LegType::DF, "DF"},
    {LegType::FA, "FA"}, {LegType::FC, "FC"}, {LegType::FD, "FD"}, {LegType::FM, "FM"}, {LegType::CA, "CA"},
    {LegType::CD, "CD"}, {LegType::CI, "CI"}, {LegType::CR, "CR"}, {LegType::VA, "VA"}, {LegType::VD, "VD"},
    {LegType::VI, "VI"}, {LegType::VM, "VM"}, {LegType::VR, "VR"}, {LegType::AF, "AF"}, {LegType::HA, "HA"},
    {LegType::HF, "HF"}, {LegType::HM, "HM"}, {LegType::PI, "PI"},
}};
}  // namespace

std::string_view to_string(LegType type) {
    for (const auto& [t, name] : kLegNames) {
        if (t == type) return name;
    }
    return "??";
}

LegType parse_leg_type(std::string_view text) {
    for (const auto& [t, name] : kLegNames) {
        if (name == text) return t;
    }
    return LegType::Unknown;
}

std::string_view to_string(AltitudeDatum datum) {
    switch (datum) {
        case AltitudeDatum::PressureAltitude: return "FL";
        case AltitudeDatum::Qnh: return "QNH";
        case AltitudeDatum::Msl: return "MSL";
        case AltitudeDatum::Ellipsoidal: return "ELL";
    }
    return "?";
}

std::string_view to_string(ConstraintForm form) {
    switch (form) {
        case ConstraintForm::At: return "AT";
        case ConstraintForm::AtOrAbove: return "AT OR ABOVE";
        case ConstraintForm::AtOrBelow: return "AT OR BELOW";
        case ConstraintForm::Between: return "BETWEEN";
    }
    return "?";
}

double crossover_pressure(double cas, double mach) {
    if (!(mach > 0) || !(cas > 0)) return 0.0;  // no crossover: the CAS bound applies everywhere
    // Impact pressure of the CAS (sea-level reference), and the static pressure
    // at which that impact pressure corresponds to the Mach number (subsonic).
    const double qc = phys::p0 * (std::pow(1.0 + 0.2 * (cas / phys::a0) * (cas / phys::a0), 3.5) - 1.0);
    return qc / (std::pow(1.0 + 0.2 * mach * mach, 3.5) - 1.0);
}

std::optional<SpeedBound> SpeedWindow::lower_at(double p) const {
    if (has_lower() && has_mach_lower() && basis != airdata::SpeedBasis::Mach &&
        p <= crossover_pressure(lower, mach_lower)) {
        return SpeedBound{mach_lower, airdata::SpeedBasis::Mach};
    }
    if (has_lower()) return SpeedBound{lower, basis};
    if (has_mach_lower()) return SpeedBound{mach_lower, airdata::SpeedBasis::Mach};
    return std::nullopt;
}

std::optional<SpeedBound> SpeedWindow::upper_at(double p) const {
    if (has_upper() && has_mach_upper() && basis != airdata::SpeedBasis::Mach &&
        p <= crossover_pressure(upper, mach_upper)) {
        return SpeedBound{mach_upper, airdata::SpeedBasis::Mach};
    }
    if (has_upper()) return SpeedBound{upper, basis};
    if (has_mach_upper()) return SpeedBound{mach_upper, airdata::SpeedBasis::Mach};
    return std::nullopt;
}

}  // namespace strangetide

namespace strangetide {

std::vector<const AltitudeWindow*> altitude_windows(const PlanLeg& leg) {
    std::vector<const AltitudeWindow*> out;
    if (leg.altitude) out.push_back(&*leg.altitude);
    for (const auto& w : leg.extra_altitudes) out.push_back(&w);
    return out;
}

std::vector<const SpeedWindow*> speed_windows(const PlanLeg& leg) {
    std::vector<const SpeedWindow*> out;
    if (leg.speed) out.push_back(&*leg.speed);
    for (const auto& w : leg.extra_speeds) out.push_back(&w);
    return out;
}

bool is_heading_leg(LegType t) {
    return t == LegType::VA || t == LegType::VD || t == LegType::VI || t == LegType::VM || t == LegType::VR;
}

bool has_altitude_termination(LegType t) { return t == LegType::CA || t == LegType::FA || t == LegType::VA; }

bool has_manual_termination(LegType t) { return t == LegType::FM || t == LegType::VM; }

bool starts_at_fix(LegType t) {
    return t == LegType::FA || t == LegType::FC || t == LegType::FD || t == LegType::FM;
}

bool ends_at_fix(LegType t) {
    return t == LegType::IF || t == LegType::TF || t == LegType::RF || t == LegType::CF || t == LegType::DF ||
           t == LegType::AF || t == LegType::HA || t == LegType::HF || t == LegType::HM;
}

const AltitudeWindow* termination_window(const PlanLeg& leg) {
    for (const AltitudeWindow* w : altitude_windows(leg)) {
        if (w->has_lower()) return w;
    }
    return nullptr;
}

namespace {

// Windows intersect into one box only with the same reference and no
// tolerance. Windows with a tolerance (AT forms) stay separate checks, each with
// its own tolerance; together they are met exactly on the intersection of their
// effective intervals, which must not be empty.
bool same_datum(const AltitudeWindow& a, const AltitudeWindow& b) {
    if (a.datum != b.datum) return false;
    return a.datum != AltitudeDatum::Qnh || std::abs(a.altimeter_setting - b.altimeter_setting) < 0.5;
}

bool same_basis(const SpeedWindow& a, const SpeedWindow& b) {
    return a.basis == b.basis && !a.has_mach_lower() && !a.has_mach_upper() && !b.has_mach_lower() &&
           !b.has_mach_upper();
}

template <typename W>
bool overlap(const W& a, const W& b) {
    return std::max(a.lower - a.tolerance, b.lower - b.tolerance) <= std::min(a.upper + a.tolerance, b.upper + b.tolerance);
}

template <typename W>
bool contradiction(const W& a, const W& b, Diagnostics& diags, const std::string& where, const char* what) {
    diags.error("plan.contradictory_restrictions",
                std::string("contradictory ") + what + " restrictions '" + a.published + "' and '" + b.published + "'",
                where);
    return false;
}

template <typename W>
bool intersect_into(W& into, const W& w, Diagnostics& diags, const std::string& where, const char* what) {
    W merged = into;
    merged.lower = std::max(into.lower, w.lower);
    merged.upper = std::min(into.upper, w.upper);
    if (merged.lower > merged.upper) return contradiction(into, w, diags, where, what);
    if (!w.published.empty() && w.published != into.published) {
        merged.published = into.published.empty() ? w.published : into.published + "; " + w.published;
    }
    into = merged;
    return true;
}

template <typename W, typename Same>
bool add_window(std::optional<W>& primary, std::vector<W>& extras, const W& w, Same same, Diagnostics& diags,
                const std::string& where, const char* what) {
    if (!primary) {
        primary = w;
        return true;
    }
    std::vector<W*> all = {&*primary};
    for (auto& e : extras) all.push_back(&e);
    for (W* e : all) {
        if (!same(*e, w)) continue;
        if (e->tolerance == 0 && w.tolerance == 0) return intersect_into(*e, w, diags, where, what);
        if (!overlap(*e, w)) return contradiction(*e, w, diags, where, what);
    }
    extras.push_back(w);
    return true;
}

}  // namespace

bool add_altitude_window(PlanLeg& leg, const AltitudeWindow& w, Diagnostics& diags) {
    return add_window(leg.altitude, leg.extra_altitudes, w, same_datum, diags, leg.id, "altitude");
}

bool add_speed_window(PlanLeg& leg, const SpeedWindow& w, Diagnostics& diags) {
    return add_window(leg.speed, leg.extra_speeds, w, same_basis, diags, leg.id, "speed");
}

bool add_time_window(PlanLeg& leg, const TimeWindow& w, Diagnostics& diags) {
    if (!leg.rta) {
        leg.rta = w;
        return true;
    }
    // Both must hold: intersect the effective intervals (tolerances included).
    TimeWindow merged;
    merged.earliest = std::max(leg.rta->earliest_met(), w.earliest_met());
    merged.latest = std::min(leg.rta->latest_met(), w.latest_met());
    merged.published = leg.rta->published + "; " + w.published;
    if (merged.has_earliest() && merged.has_latest() && merged.earliest > merged.latest) {
        diags.error("plan.contradictory_restrictions",
                    "contradictory RTA windows '" + leg.rta->published + "' and '" + w.published + "'", leg.id);
        return false;
    }
    leg.rta = merged;
    return true;
}

bool merge_restrictions(PlanLeg& into, const PlanLeg& from, Diagnostics& diags) {
    bool ok = true;
    for (const AltitudeWindow* w : altitude_windows(from)) ok = add_altitude_window(into, *w, diags) && ok;
    for (const SpeedWindow* w : speed_windows(from)) ok = add_speed_window(into, *w, diags) && ok;
    if (from.rta) ok = add_time_window(into, *from.rta, diags) && ok;
    if (!into.design_ground_speed) into.design_ground_speed = from.design_ground_speed;
    // Containment and clearance actions at a join: the tighter corridor, and any
    // speed-limit clearance or persistence of either leg.
    into.corridor_half_width = std::min(into.corridor_half_width, from.corridor_half_width);
    into.clears_speed_limits = into.clears_speed_limits || from.clears_speed_limits;
    into.speed_persists = into.speed_persists || from.speed_persists;
    if (!into.vertical_angle) into.vertical_angle = from.vertical_angle;
    return ok;
}

}  // namespace strangetide
