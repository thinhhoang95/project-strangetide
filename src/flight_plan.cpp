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

namespace {

bool same_reference(const AltitudeWindow& a, const AltitudeWindow& b) {
    if (a.datum != b.datum) return false;
    return a.datum != AltitudeDatum::Qnh || std::abs(a.altimeter_setting - b.altimeter_setting) < 0.5;
}

template <typename W>
bool intersect_into(W& into, const W& w, Diagnostics& diags, const std::string& where, const char* what) {
    W merged = into;
    merged.lower = std::max(into.lower, w.lower);
    merged.upper = std::min(into.upper, w.upper);
    if (merged.lower > merged.upper) {
        diags.error("plan.contradictory_restrictions",
                    std::string("contradictory ") + what + " restrictions '" + into.published + "' and '" + w.published +
                        "'",
                    where);
        return false;
    }
    if (!w.published.empty() && w.published != into.published) {
        merged.published = into.published.empty() ? w.published : into.published + "; " + w.published;
    }
    into = merged;
    return true;
}

}  // namespace

bool add_altitude_window(PlanLeg& leg, const AltitudeWindow& w, Diagnostics& diags) {
    if (!leg.altitude) {
        leg.altitude = w;
        return true;
    }
    if (same_reference(*leg.altitude, w)) return intersect_into(*leg.altitude, w, diags, leg.id, "altitude");
    for (auto& e : leg.extra_altitudes) {
        if (same_reference(e, w)) return intersect_into(e, w, diags, leg.id, "altitude");
    }
    leg.extra_altitudes.push_back(w);
    return true;
}

bool add_speed_window(PlanLeg& leg, const SpeedWindow& w, Diagnostics& diags) {
    if (!leg.speed) {
        leg.speed = w;
        return true;
    }
    if (leg.speed->basis == w.basis) return intersect_into(*leg.speed, w, diags, leg.id, "speed");
    for (auto& e : leg.extra_speeds) {
        if (e.basis == w.basis) return intersect_into(e, w, diags, leg.id, "speed");
    }
    leg.extra_speeds.push_back(w);
    return true;
}

bool merge_restrictions(PlanLeg& into, const PlanLeg& from, Diagnostics& diags) {
    bool ok = true;
    for (const AltitudeWindow* w : altitude_windows(from)) ok = add_altitude_window(into, *w, diags) && ok;
    for (const SpeedWindow* w : speed_windows(from)) ok = add_speed_window(into, *w, diags) && ok;
    if (from.rta) {
        if (!into.rta) {
            into.rta = from.rta;
        } else {
            into.rta->earliest = std::max(into.rta->earliest, from.rta->earliest);
            into.rta->latest = std::min(into.rta->latest, from.rta->latest);
            if (into.rta->earliest > into.rta->latest) {
                diags.error("plan.contradictory_restrictions", "contradictory RTA windows", into.id);
                ok = false;
            }
        }
    }
    if (!into.design_ground_speed) into.design_ground_speed = from.design_ground_speed;
    return ok;
}

}  // namespace strangetide
