#pragma once

// GRIB edition 2 decoder for forecast grids on regular latitude/longitude
// grids (grid template 3.0), as published by NOAA GFS and ECMWF open data.
//
// Supported:
//  * products 4.0 (analysis/forecast at a horizontal level) and 4.1
//    (ensemble member);
//  * packing 5.0 (simple), 5.2 (complex), 5.3 (complex with spatial
//    differencing: GFS) and 5.42 (CCSDS adaptive entropy coding via libaec:
//    ECMWF);
//  * bit-maps (section 6, including "previously defined"); missing points
//    decode to NaN.
// Everything else is reported per message (`grib2.unsupported`) and skipped.
//
// Values are returned in one canonical order whatever the scanning mode:
// rows from south to north, each row from west to east (index j * ni + i).
// A global grid whose last column repeats the first (Lo1 = Lo2, e.g. 0..360
// in 1441 columns) loses the repeated column and becomes periodic.
// Latitudes and longitudes are taken as WGS-84 geodetic coordinates; on a
// regular lat/lon grid the u/v components are east/north whatever the
// resolution-and-component flag says: flag table 3.3 bit 5 resolves them along
// the grid's +i/+j (+x/+y) axes, which flag table 3.4 fixes as east and north
// whatever the scanning direction.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "strangetide/diagnostics.hpp"

namespace strangetide::grib2 {

// Regular lat/lon grid in canonical order.
struct LatLonGrid {
    int ni = 0;              // points along a parallel (longitude)
    int nj = 0;              // points along a meridian (latitude)
    double lat_south = 0;    // deg, row 0
    double lon_west = 0;     // deg in [0, 360), column 0; lon_i = lon_west + i * di
    double di = 0;           // deg, > 0
    double dj = 0;           // deg, > 0
    int earth_shape = 6;     // code table 3.2 (informational)
    bool winds_grid_relative = false;  // flag table 3.3 bit 5 (informational on lat/lon grids)

    [[nodiscard]] std::size_t size() const { return static_cast<std::size_t>(ni) * static_cast<std::size_t>(nj); }
    [[nodiscard]] double lat_north() const { return lat_south + (nj - 1) * dj; }
    [[nodiscard]] double lon_east() const { return lon_west + (ni - 1) * di; }
    // The rows close around the globe (ni * di = 360 deg).
    [[nodiscard]] bool periodic() const;
    [[nodiscard]] bool same_as(const LatLonGrid& o) const;
};

// A lat/lon box (deg). lon_east may exceed 180 to cross the antimeridian
// (e.g. 170 .. 190); lon_east < lon_west is read the same way (+360).
struct Box {
    double lat_south = -90, lat_north = 90;
    double lon_west = 0, lon_east = 360;
};

struct Field {
    int discipline = 0, category = 0, number = 0;  // code table 4.2
    std::string name;            // short name ("t", "u", "v", "w", "gh", "z", "msl", ...) or "d.c.n"
    int centre = 0;              // code table C-11 (7 = NCEP, 98 = ECMWF)
    std::int64_t reference_time = 0;    // unix s (section 1)
    std::int64_t forecast_seconds = 0;  // lead time (section 4)
    [[nodiscard]] std::int64_t valid_time() const { return reference_time + forecast_seconds; }
    int level_type = 0;          // code table 4.5 (100 = isobaric surface)
    double level = 0;            // value in the level type's unit (Pa for isobaric); NaN if missing
    int level_type2 = 255;       // second fixed surface: 255 = none, else the field is a layer
    double level2 = std::numeric_limits<double>::quiet_NaN();  // its value (NaN if none)
    int product_template = 0;
    int packing_template = 0;
    int ensemble_member = -1;    // template 4.1
    LatLonGrid grid;
    std::vector<float> values;   // canonical order; NaN = missing
    std::size_t message_offset = 0;
    std::string source;          // file name

    [[nodiscard]] float at(int i, int j) const { return values[static_cast<std::size_t>(j) * static_cast<std::size_t>(grid.ni) + static_cast<std::size_t>(i)]; }
};

struct ReadOptions {
    std::vector<std::string> names;  // keep only these short names (empty = all)
    std::vector<int> level_types;    // keep only these level types (empty = all)
    std::optional<Box> region;       // crop every field to this box (plus one grid cell)
};

// Short name for a parameter (discipline, category, number).
std::string parameter_name(int discipline, int category, int number);

// Decode every supported message in a buffer. Messages that fail are reported
// in `diags` (error for corrupt data, warning for unsupported templates) and
// skipped; the others are returned.
std::vector<Field> decode(const std::uint8_t* data, std::size_t size, const ReadOptions& options, Diagnostics& diags,
                          const std::string& source = "");
// Read and decode a file. nullopt if it cannot be read or holds no GRIB2 message.
std::optional<std::vector<Field>> read_file(const std::string& path, const ReadOptions& options, Diagnostics& diags);

// Header-only inventory (no data unpacked): one line per message.
struct MessageInfo {
    std::size_t offset = 0;
    std::size_t length = 0;
    std::string name;
    int level_type = 0;
    double level = 0;
    int level_type2 = 255;
    std::int64_t reference_time = 0;
    std::int64_t forecast_seconds = 0;
    int grid_template = -1;
    int product_template = -1;
    int packing_template = -1;
    int ni = 0, nj = 0;
};
std::vector<MessageInfo> inventory(const std::uint8_t* data, std::size_t size, Diagnostics& diags);

// Crop a field to a box (one extra cell around it), wrapping periodic grids
// across the 0/360 seam. Fields outside the box keep at least 2 x 2 points.
Field crop(const Field& field, const Box& box);

}  // namespace strangetide::grib2
