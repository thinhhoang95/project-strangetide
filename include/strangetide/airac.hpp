#pragma once

// Reader for the text AIRAC navdata layout in airac/airac:
//   Cycle.txt, Waypoints.txt, Navaids.txt, Airports.txt, ATS.txt, proc/<ICAO>.txt
// and a builder that expands a route request (enroute string with airways,
// STAR, approach transition and final) into a typed FlightPlan.
//
// Field semantics of procedure legs were inferred from the files themselves
// (see docs/airac_format.md). In particular the altitude restriction code is
// 1 = at, 2 = at or above, 3 = at or below, 4 = between (alt1 upper, alt2
// lower); speed code 1 = at or below (IAS); turn 1 = left, 2 = right.
// Altitudes are feet; a restriction at or above the transition altitude is a
// flight level (pressure altitude), below it a QNH altitude.

#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "strangetide/diagnostics.hpp"
#include "strangetide/flight_plan.hpp"
#include "strangetide/geodesy.hpp"

namespace strangetide::airac {

enum class FixKind { Waypoint, Navaid, Airport, Terminal };

struct Fix {
    std::string ident;
    geo::LatLon position;
    std::string region;
    FixKind kind = FixKind::Waypoint;
    // Navaids: station declination (Navaids.txt field 12, east positive, the
    // variation the station's radials are referenced to) and whether it is a VOR.
    double declination_deg = 0.0;
    bool vor = false;
};

struct Runway {
    std::string ident;
    double heading_deg = 0;
    double length_ft = 0;
    double width_ft = 0;
    geo::LatLon threshold;
    double threshold_elevation_ft = 0;
    double glidepath_deg = 0;
};

struct Airport {
    std::string icao;
    std::string name;
    geo::LatLon reference;
    double elevation_ft = 0;
    std::vector<Runway> runways;
};

struct AirwaySegment {
    std::string from;
    geo::LatLon from_position;
    std::string to;
    geo::LatLon to_position;
    double distance_nm = 0;
};

struct Airway {
    std::string ident;
    std::vector<AirwaySegment> segments;  // in the published direction of this block
    int declared_count = 0;
    std::vector<std::string> problems;    // count mismatch, disconnected rows: the block is unusable
};

struct ProcLeg {
    LegType type = LegType::Unknown;
    std::string ident;
    std::optional<geo::LatLon> position;
    TurnDirection turn = TurnDirection::None;
    std::string navaid;  // recommended navaid, or arc centre for RF
    int altitude_code = 0;
    double altitude1_ft = 0;
    double altitude2_ft = 0;
    int speed_code = 0;
    double speed_kt = 0;
    bool fly_over = false;
    double course_deg = 0;      // course or heading (magnetic in the source); hold inbound course; PI outbound course
    double distance_nm = 0;     // hold leg distance; FC distance; FD/CD/VD DME distance; PI outbound distance
    double arc_radius_nm = 0;   // RF published radius
    double rnp_nm = 0;          // trailing RNP value, 0 if absent
    double theta_deg = 0;       // magnetic: AF end radial, CR/VR radial, PI 45-degree course
    double rho_nm = 0;          // AF arc radius; PI "remain within" limit
    double boundary_deg = 0;    // AF: magnetic radial where the arc starts
    int fix_role = 0;           // TF/CF field 16: 1 = IF/IAF, 2 = FAF, 3 = MAPt
    int line = 0;               // 1-based source line
    std::vector<std::string> problems;  // malformed fields: the leg must not be used
};

enum class ProcKind { Sid, Star, ApproachTransition, Final };

struct Procedure {
    ProcKind kind = ProcKind::Star;
    std::string name;
    std::string qualifier;   // runway, "ALL", or transition name
    std::string transition;  // APPTR transition fix
    std::vector<ProcLeg> legs;
    std::vector<std::string> problems;  // malformed or unknown records inside the block
    double vertical_angle_deg = 0;      // FINAL: published vertical path angle (header field 10), 0 if absent
};

struct AirportProcedures {
    std::string icao;
    std::vector<Procedure> procedures;
    std::unordered_map<std::string, geo::LatLon> terminal_points;  // P records
};

class Database {
public:
    // Loads Cycle, Waypoints, Navaids, Airports and ATS. Procedures are loaded per airport on demand.
    static std::optional<Database> load(const std::string& directory, Diagnostics& diags);

    [[nodiscard]] const std::string& cycle() const { return cycle_; }
    [[nodiscard]] const std::string& directory() const { return dir_; }
    [[nodiscard]] std::size_t fix_count() const { return fixes_.size(); }
    [[nodiscard]] std::size_t airway_count() const { return airways_.size(); }
    [[nodiscard]] const std::vector<Airport>& airports() const { return airports_; }

    [[nodiscard]] std::vector<const Fix*> fixes(std::string_view ident) const;
    [[nodiscard]] const Fix* nearest_fix(std::string_view ident, geo::LatLon near) const;
    // The nearest navaid (Navaids.txt) with this identifier, and the nearest VOR to a position.
    [[nodiscard]] const Fix* navaid(std::string_view ident, geo::LatLon near) const;
    [[nodiscard]] const Fix* nearest_vor(geo::LatLon near) const;
    [[nodiscard]] const Airport* airport(std::string_view icao) const;
    [[nodiscard]] std::vector<const Airway*> airways(std::string_view ident) const;

    [[nodiscard]] std::optional<AirportProcedures> load_procedures(std::string_view icao, Diagnostics& diags) const;

private:
    std::string dir_;
    std::string cycle_;
    std::vector<Fix> fixes_;
    std::unordered_multimap<std::string, std::size_t> fix_index_;
    std::vector<Airport> airports_;
    std::unordered_map<std::string, std::size_t> airport_index_;
    std::vector<Airway> airways_;
    std::unordered_multimap<std::string, std::size_t> airway_index_;
};

// Parse a single procedure file's text (exposed for tests).
AirportProcedures parse_procedures(std::string_view icao, std::string_view text, Diagnostics& diags);

struct RouteRequest {
    // Departure (optional): the route starts airborne at the departure end of
    // the runway on the runway's true course, then flies the SID's runway part,
    // common part and enroute transition. The takeoff roll is out of scope.
    std::string departure_airport;  // ICAO
    std::string departure_runway;   // e.g. "07R"
    std::string sid;                // optional
    std::string sid_transition;     // optional enroute transition name
    std::string route;              // "START AWY FIX DCT FIX ..."; first token is the initial fix
    std::string arrival_airport;    // ICAO
    std::string star;               // optional
    std::string star_transition;    // optional enroute transition name
    std::string runway;             // e.g. "07L"
    std::string approach;           // optional, e.g. "D07L"
    std::string approach_transition;
    std::string gate_fix;           // terminate the plan at this fix (inclusive)
    double transition_altitude_ft = 11000;
    double qnh = 101325.0;          // Pa, altimeter setting for QNH restrictions
    double rnp_enroute_nm = 2.0;
    double rnp_terminal_nm = 1.0;
    double rnp_approach_nm = 0.3;
    // Procedure turns are sized like an FMS does: from the speed that will be
    // flown there (the most restrictive persisting speed limit, else 250 kt below
    // 10,000 ft / 300 kt above), converted to TAS at the restriction altitude,
    // plus this wind allowance.
    double terminal_wind_margin_kt = 30.0;
    // ATS blocks are published per direction; reversal is only allowed on request.
    bool allow_airway_reversal = false;
    int hold_laps = 1;  // circuits flown in a manually terminated (HM) hold
    // The FINAL ends at its missed-approach point (fix role 3) unless the
    // missed approach is requested.
    bool missed_approach = false;
    // Magnetic variation (east positive) for every procedure course, heading and
    // radial. Default: the recommended navaid's declination when it is a VOR,
    // else the declination of the VOR nearest the procedure's airport.
    std::optional<double> magnetic_variation_deg;
};

// Windows for a restriction code. Usually one; a "between" whose bounds sit on
// either side of the transition altitude becomes two windows, each in its own
// datum (QNH lower bound, flight-level upper bound). Unknown codes are errors.
std::vector<AltitudeWindow> altitude_windows_from_code(int code, double alt1_ft, double alt2_ft,
                                                       double transition_altitude_ft, double qnh, Diagnostics& diags,
                                                       const std::string& where);

std::optional<FlightPlan> build_flight_plan(const Database& db, const RouteRequest& request, Diagnostics& diags);

}  // namespace strangetide::airac
