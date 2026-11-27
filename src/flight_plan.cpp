#include "strangetide/flight_plan.hpp"

#include <array>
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
