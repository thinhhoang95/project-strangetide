#pragma once

// Scenario assembly: the plan's "first build target" and a unit-explicit JSON
// scenario format ("strangetide.scenario/1") whose route is either inline legs
// or an AIRAC route request (airway expansion, STAR, approach).

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "strangetide/airac.hpp"
#include "strangetide/optimizer.hpp"

namespace strangetide {

// Admissible configuration sequences for a five-detent aircraft
// (0, 1, 2, 3, FULL): gear at different points, and a speedbrake variant.
std::vector<ConfigSequence> default_config_sequences(const AircraftModel& ac);

// Horizontally uniform weather: hydrostatic column (MSL pressure, ISA
// deviation), declared geoid undulation, and a wind from `from_deg` whose
// speed varies linearly from `speed_low` at MSL to `speed_high` at 10 km.
std::shared_ptr<ColumnWeather> make_column_weather(double msl_pressure, double isa_deviation, double geoid,
                                                   double from_deg, double speed_low, double speed_high);

struct Scenario {
    std::string name;
    Problem problem;
    ProfileParams baseline;
    OptimizerSettings optimizer;
    Diagnostics diagnostics;
};

// First build target: synthetic twinjet at FL350 -> TF -> fly-by metering fix
// with an RTA -> TF -> stabilized gate (3000 ft QNH, 130-155 kt IAS, FULL, gear
// down). `headwind_kt` is the westerly wind at altitude; it is the only input
// varied between the two demo runs. The baseline schedule is a heuristic
// (3:1 descent rule, fixed deceleration distance), not an optimum.
Scenario make_first_build_scenario(double headwind_kt);

// The cleanest flap detent the initial state can fly: its minimum operating
// speed at least 5 kt below the initial speed and VFE respected; otherwise the
// cleanest detent with a feasible initial state; -1 if none is feasible.
int auto_flap_detent(const Problem& problem);

// Fuel for a run whose fuel was not given: the baseline's burn to the end
// (two rollouts, so the burn reflects the planned mass) plus 5 % contingency,
// the final reserve and the declared gate-to-landing burn; capped by tank
// capacity and MTOW.
double plan_fuel(const Problem& problem, const ProfileParams& baseline, const SimSettings& rollout,
                 Diagnostics* diags = nullptr);

std::optional<Scenario> load_scenario_file(const std::string& path, Diagnostics& diags);
// JSON scenario "strangetide.scenario/1". Quantities are {"value", "unit"} or
// compact strings ("20 NM", "1015 hPa"); altitudes, speeds, vertical speeds,
// positions, restrictions and times also take the friendly forms of
// friendly.hpp. A partial run needs only an initial position (coordinates or a
// route fix), altitude and airspeed; mass, fuel, flaps, the cruise level, the
// top of descent and the deceleration onset are planned when absent (each with
// an info diagnostic). "end" ends the run at a route fix or at any position
// along the route; "hold" / "holds" add FMS holding patterns.
std::optional<Scenario> parse_scenario_json(const std::string& text, const std::string& base_dir, Diagnostics& diags);

}  // namespace strangetide
