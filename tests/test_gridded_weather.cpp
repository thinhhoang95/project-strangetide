// Gridded forecast weather: node reproduction, hydrostatic consistency, time
// interpolation, the wind gradient against finite differences, extrapolation
// below and above the levels, omega -> w and wz, the antimeridian, edge and
// steady-field clamping, bad columns, layers, the certified ground-speed bound
// (full-depth and upper-air grids), and scenarios flown through GFS winds.

#include <algorithm>
#include <functional>
#include <limits>
#include <string_view>

#include "strangetide/aircraft.hpp"
#include "strangetide/airdata.hpp"
#include "strangetide/gridded_weather.hpp"
#include "strangetide/optimizer.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

const std::string kData = std::string(STRANGETIDE_SOURCE_DIR) + "/data/weather/";

std::shared_ptr<GriddedWeather> gfs(const GriddedWeatherOptions& o = {}) {
    Diagnostics d;
    auto w = GriddedWeather::load({kData + "gfs_20261127_12z_f000.grib2", kData + "gfs_20261127_12z_f003.grib2",
                                   kData + "gfs_20261127_12z_f006.grib2"},
                                  o, d);
    INFO(d.to_string());
    REQUIRE(w);
    return w;
}

const grib2::Field& find(const std::vector<grib2::Field>& fs, std::string_view name, double level) {
    for (const auto& f : fs) {
        if (f.name == name && f.level == level) return f;
    }
    FAIL("missing " << name);
    return fs.front();
}

std::vector<grib2::Field> read(const std::string& file) {
    Diagnostics d;
    auto f = grib2::read_file(file, {}, d);
    REQUIRE(f);
    return std::move(*f);
}

double h_ell_at_gpm(double gpm, double geoid = 0.0) {
    return atmosphere::geometric_from_geopotential(gpm) + geoid;
}

// A synthetic field on a grid (values from fn(lon_deg, lat_deg)).
grib2::Field synthetic_field(const std::string& name, double level, const grib2::LatLonGrid& g, std::int64_t valid,
                             const std::function<double(double, double)>& fn) {
    grib2::Field f;
    f.name = name;
    f.level_type = 100;
    f.level = level;
    f.reference_time = valid;
    f.grid = g;
    f.values.resize(g.size());
    for (int j = 0; j < g.nj; ++j) {
        for (int i = 0; i < g.ni; ++i) {
            f.values[static_cast<std::size_t>(j * g.ni + i)] =
                static_cast<float>(fn(g.lon_west + i * g.di, g.lat_south + j * g.dj));
        }
    }
    return f;
}

}  // namespace

TEST_CASE("Gridded weather reproduces the GFS nodes at their levels", "[weather][gridded]") {
    const auto w = gfs();
    const auto& cov = w->coverage();
    CHECK(cov.times == 3);
    CHECK(cov.levels == 17);
    CHECK(cov.p_bottom == 100000.0);
    CHECK(cov.p_top == 10000.0);
    CHECK(cov.t_first == parse_utc("2026-11-27T12:00:00Z"));
    CHECK(cov.t_last == parse_utc("2026-11-27T18:00:00Z"));
    CHECK(w->version().find("NCEP") != std::string::npos);

    const auto f0 = read(kData + "gfs_20261127_12z_f000.grib2");
    const double lat = 10.0, lon = 106.0;
    const auto& gh = find(f0, "gh", 25000.0);
    const auto& t = find(f0, "t", 25000.0);
    const auto& u = find(f0, "u", 25000.0);
    const auto& v = find(f0, "v", 25000.0);
    const int i = static_cast<int>(std::lround((lon - gh.grid.lon_west) / gh.grid.di));
    const int j = static_cast<int>(std::lround((lat - gh.grid.lat_south) / gh.grid.dj));
    WeatherSample s;
    w->sample(cov.t_first, lat * units::deg, lon * units::deg, h_ell_at_gpm(gh.at(i, j)), s);
    CHECK_THAT(s.ambient.p, WithinRel(25000.0, 1e-5));
    CHECK_THAT(s.ambient.T, WithinAbs(t.at(i, j), 1e-3));
    CHECK_THAT(s.wind[0], WithinAbs(u.at(i, j), 1e-3));
    CHECK_THAT(s.wind[1], WithinAbs(v.at(i, j), 1e-3));
    CHECK(s.wind[2] == 0.0);  // vertical wind off by default
    CHECK(w->clamped_samples() == 0);

    // Hydrostatic consistency inside a layer: dp/dz = -rho g(z), g falling with
    // height as the gpm convention has it, within 0.1 % (GFS heights are
    // hydrostatic in virtual temperature, a few 1e-5 at 250 hPa).
    WeatherSample a, b;
    const double h = h_ell_at_gpm(gh.at(i, j)) + 300.0;
    w->sample(cov.t_first, lat * units::deg, lon * units::deg, h - 5.0, a);
    w->sample(cov.t_first, lat * units::deg, lon * units::deg, h + 5.0, b);
    const double dpdz = (b.ambient.p - a.ambient.p) / 10.0;
    const double r0 = 6356766.0, g = 9.80665 * (r0 / (r0 + h)) * (r0 / (r0 + h));
    CHECK_THAT(dpdz, WithinRel(-0.5 * (a.ambient.rho + b.ambient.rho) * g, 1e-3));
}

TEST_CASE("Gridded weather interpolates linearly in time and reports the time derivative", "[weather][gridded]") {
    const auto w = gfs();
    const double t0 = w->coverage().t_first;
    const double lat = 16.0 * units::deg, lon = 108.0 * units::deg, h = 10000.0;
    WeatherSample s0, s1, sm;
    w->sample(t0, lat, lon, h, s0);
    w->sample(t0 + 3 * 3600.0, lat, lon, h, s1);
    w->sample(t0 + 1.5 * 3600.0, lat, lon, h, sm);
    for (std::size_t k = 0; k < 2; ++k) {
        CHECK_THAT(sm.wind[k], WithinAbs(0.5 * (s0.wind[k] + s1.wind[k]), 1e-9));
        CHECK_THAT(sm.dwind_dt[k], WithinAbs((s1.wind[k] - s0.wind[k]) / (3 * 3600.0), 1e-12));
    }
    CHECK_THAT(sm.ambient.T, WithinAbs(0.5 * (s0.ambient.T + s1.ambient.T), 1e-9));
    // Beyond the last time: held, counted, no time derivative.
    WeatherSample late;
    w->sample(t0 + 9 * 3600.0, lat, lon, h, late);
    CHECK(late.dwind_dt[0] == 0.0);
    CHECK(w->clamped_samples() == 1);
}

TEST_CASE("Gridded weather wind gradient matches finite differences of the interpolant", "[weather][gridded]") {
    const auto w = gfs();
    const double t = w->coverage().t_first + 1000.0;
    // Inside one cell and one layer: the interpolant is smooth there.
    const double lat = (15.0 + 0.1) * units::deg, lon = (107.0 + 0.13) * units::deg, h = 9500.0;
    WeatherSample s;
    w->sample(t, lat, lon, h, s);
    const double de = 20.0, dn = 20.0, dz = 1.0, dt = 1.0;
    const double m_east = (geo::normal_radius(lat) + h) * std::cos(lat);
    const double m_north = geo::meridian_radius(lat) + h;
    WeatherSample e0, e1, n0, n1, z0, z1, t0, t1;
    w->sample(t, lat, lon - de / m_east, h, e0);
    w->sample(t, lat, lon + de / m_east, h, e1);
    w->sample(t, lat - dn / m_north, lon, h, n0);
    w->sample(t, lat + dn / m_north, lon, h, n1);
    w->sample(t, lat, lon, h - dz, z0);
    w->sample(t, lat, lon, h + dz, z1);
    w->sample(t - dt, lat, lon, h, t0);
    w->sample(t + dt, lat, lon, h, t1);
    for (std::size_t k = 0; k < 2; ++k) {
        INFO("component " << k);
        CHECK_THAT(s.dwind_dx[k][0], WithinAbs((e1.wind[k] - e0.wind[k]) / (2 * de), 1e-8));
        CHECK_THAT(s.dwind_dx[k][1], WithinAbs((n1.wind[k] - n0.wind[k]) / (2 * dn), 1e-8));
        CHECK_THAT(s.dwind_dx[k][2], WithinAbs((z1.wind[k] - z0.wind[k]) / (2 * dz), 1e-7));
        CHECK_THAT(s.dwind_dt[k], WithinAbs((t1.wind[k] - t0.wind[k]) / (2 * dt), 1e-10));
    }
    // The gradient is not trivially zero over Vietnam at FL310.
    CHECK(std::abs(s.dwind_dx[0][2]) + std::abs(s.dwind_dx[1][2]) > 1e-5);
}

TEST_CASE("Gridded weather converts omega to an upward vertical wind", "[weather][gridded]") {
    GriddedWeatherOptions on;
    on.vertical_wind = true;
    const auto w = gfs(on);
    CHECK(w->coverage().vertical_wind);
    const auto f0 = read(kData + "gfs_20261127_12z_f000.grib2");
    const auto& gh = find(f0, "gh", 50000.0);
    const auto& t = find(f0, "t", 50000.0);
    const auto& om = find(f0, "w", 50000.0);
    const int i = 24, j = 40;
    const double lat = gh.grid.lat_south + j * gh.grid.dj, lon = gh.grid.lon_west + i * gh.grid.di;
    WeatherSample s;
    w->sample(w->coverage().t_first, lat * units::deg, lon * units::deg, h_ell_at_gpm(gh.at(i, j)), s);
    const double rho = 50000.0 / (287.05287 * t.at(i, j));
    CHECK_THAT(s.wind[2], WithinAbs(-om.at(i, j) / (rho * 9.80665), 1e-4));
}

TEST_CASE("Gridded weather wraps a global grid across the antimeridian", "[weather][gridded]") {
    grib2::LatLonGrid g;
    g.ni = 360;
    g.nj = 21;
    g.lat_south = -10;
    g.lon_west = 0;
    g.di = 1;
    g.dj = 1;
    REQUIRE(g.periodic());
    const std::int64_t t = 1'800'000'000;
    std::vector<grib2::Field> fs;
    for (double p : {70000.0, 50000.0, 30000.0}) {
        const double z = atmosphere::pressure_altitude(p);
        fs.push_back(synthetic_field("gh", p, g, t, [&](double, double) { return z; }));
        fs.push_back(synthetic_field("t", p, g, t, [&](double, double) { return atmosphere::isa_temperature(z); }));
        // u = 10 sin(lon): continuous across 0/360 and 180.
        fs.push_back(synthetic_field("u", p, g, t, [](double lon, double) { return 10 * std::sin(lon * units::deg); }));
        fs.push_back(synthetic_field("v", p, g, t, [](double, double) { return 0.0; }));
    }
    Diagnostics d;
    auto w = GriddedWeather::build(fs, {}, d);
    INFO(d.to_string());
    REQUIRE(w);
    WeatherSample east, west, seam;
    w->sample(static_cast<double>(t), 0.0, 179.9 * units::deg, 6000.0, east);
    w->sample(static_cast<double>(t), 0.0, -179.9 * units::deg, 6000.0, west);
    w->sample(static_cast<double>(t), 0.0, 359.95 * units::deg - 2 * units::pi, 6000.0, seam);
    CHECK_THAT(east.wind[0], WithinAbs(10 * std::sin(179.9 * units::deg), 0.01));
    CHECK_THAT(west.wind[0], WithinAbs(10 * std::sin(-179.9 * units::deg), 0.01));
    CHECK_THAT(seam.wind[0], WithinAbs(10 * std::sin(-0.05 * units::deg), 0.01));
    // d u / d east is -10 cos(180 deg)/R per radian on both sides.
    CHECK(east.dwind_dx[0][0] < 0.0);
    CHECK_THAT(east.dwind_dx[0][0], WithinRel(west.dwind_dx[0][0], 1e-6));
    CHECK(w->clamped_samples() == 0);
    // The ISA column comes back as ISA.
    CHECK_THAT(east.ambient.p, WithinRel(atmosphere::isa_pressure(atmosphere::geopotential_from_geometric(6000.0)), 1e-3));
}

TEST_CASE("Gridded weather clamps outside its grid and bounds the ground speed", "[weather][gridded]") {
    const auto w = gfs();
    WeatherSample edge, out;
    const double t = w->coverage().t_first;
    w->sample(t, 24.0 * units::deg, 106.0 * units::deg, 8000.0, edge);
    w->sample(t, 30.0 * units::deg, 106.0 * units::deg, 8000.0, out);
    CHECK(out.wind[0] == edge.wind[0]);
    CHECK(out.dwind_dx[0][1] == 0.0);
    CHECK(w->clamped_samples() == 1);
    CHECK_FALSE(w->covers(30.0, 106.0));
    CHECK(w->covers(10.0, 106.0));
    CHECK_FALSE(w->covers(10.0, 99.0));
    CHECK(w->max_wind_speed() > 10.0);
    CHECK(w->max_wind_speed() < 120.0);
}

TEST_CASE("A scenario flies through GFS winds from GRIB2 files", "[weather][gridded][scenario]") {
    const std::string json = R"({
      "schema": "strangetide.scenario/1",
      "name": "gfs-synthetic-route",
      "epoch": "2026-11-27T12:30:00Z",
      "aircraft": "synthetic",
      "qnh": "1013 hPa",
      "transition_altitude": "11000 ft",
      "weather": {"grib": ["gfs_20261127_12z_f000.grib2", "gfs_20261127_12z_f003.grib2"]},
      "route": {"legs": [
         {"fix": "SYNA", "position": "N13 24.0 E109 24.0"},
         {"fix": "SYNB", "position": "11.4N 107.4E"},
         {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
      ]},
      "initial": {"altitude": "FL350", "speed": "M0.78"},
      "gate": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL", "gear_down": true}
    })";
    Diagnostics d;
    auto sc = parse_scenario_json(json, kData, d);
    INFO(d.to_string());
    REQUIRE(sc);
    const auto* gw = dynamic_cast<const GriddedWeather*>(sc->problem.weather.get());
    REQUIRE(gw);
    CHECK(gw->coverage().grid.ni < 57);  // cropped to the route plus 3 deg
    SimSettings s = sc->optimizer.rollout;
    s.record_samples = true;
    s.sample_interval = 1.0;
    const Trajectory tr = simulate(sc->problem, sc->baseline, s);
    INFO(tr.status_detail);
    CHECK(tr.reached_gate());
    CHECK(tr.weather_version.find("gridded-weather/1 NCEP") == 0);
    CHECK(gw->clamped_samples() == 0);

    // The certified bound exceeds the fastest ground speed of the whole flight.
    std::string why;
    const auto bound = ground_speed_bound(sc->problem, &why);
    INFO(why);
    REQUIRE(bound);
    double gs_seen = 0;
    for (const auto& smp : tr.samples) gs_seen = std::max(gs_seen, smp.ground_speed);
    CHECK(*bound > gs_seen);
    CHECK(*bound < gs_seen + 100.0);

    // A route that leaves the grid is refused unless clamping is requested.
    std::string far = json;
    far.replace(far.find("N13 24.0 E109 24.0"), 18, "N27 00.0 E109 24.0");
    Diagnostics d2;
    CHECK_FALSE(parse_scenario_json(far, kData, d2));
    INFO(d2.to_string());
    CHECK(d2.contains("weather.coverage"));
}

namespace {

// Gravity at geometric height z with the geopotential-altitude convention
// (dH/dz = (r0 / (r0 + z))^2).
double gravity_at(double z) {
    const double r0 = 6356766.0;
    return 9.80665 * (r0 / (r0 + z)) * (r0 / (r0 + z));
}

// A small grid (3 x 3 at 1 deg from 10N 100E) of ISA-height columns at
// `levels` (Pa) with T = ISA + dT, u = u0 + k (k = level index), v = v0.
grib2::LatLonGrid small_grid() {
    grib2::LatLonGrid g;
    g.ni = 3;
    g.nj = 3;
    g.lat_south = 10;
    g.lon_west = 100;
    g.di = 1;
    g.dj = 1;
    return g;
}
std::vector<grib2::Field> columns(const std::vector<double>& levels, std::int64_t t, double dT = 0.0, double u0 = 10.0,
                                  double v0 = 0.0, const grib2::LatLonGrid& g = small_grid()) {
    std::vector<grib2::Field> fs;
    for (std::size_t k = 0; k < levels.size(); ++k) {
        const double p = levels[k];
        const double z = atmosphere::pressure_altitude(p);
        const double u = u0 + static_cast<double>(k);
        fs.push_back(synthetic_field("gh", p, g, t, [&](double, double) { return z; }));
        fs.push_back(synthetic_field("t", p, g, t, [&](double, double) { return atmosphere::isa_temperature(z) + dT; }));
        fs.push_back(synthetic_field("u", p, g, t, [&](double, double) { return u; }));
        fs.push_back(synthetic_field("v", p, g, t, [&](double, double) { return v0; }));
    }
    return fs;
}

}  // namespace

TEST_CASE("Gridded weather extrapolates below and above its levels continuously and hydrostatically",
          "[weather][gridded]") {
    const std::int64_t t = 1'800'000'000;
    Diagnostics d;
    const auto w = GriddedWeather::build(columns({70000.0, 50000.0, 30000.0}, t), {}, d);
    INFO(d.to_string());
    REQUIRE(w);
    const double lat = 11.3 * units::deg, lon = 100.6 * units::deg, tt = static_cast<double>(t);
    const double Z0 = atmosphere::pressure_altitude(70000.0), Ztop = atmosphere::pressure_altitude(30000.0);
    auto at = [&](double H) {
        WeatherSample s;
        w->sample(tt, lat, lon, atmosphere::geometric_from_geopotential(H), s);
        return s;
    };
    // Continuity at the extreme levels (values; the vertical derivatives of the
    // winds jump there by construction: held outside).
    for (const double Z : {Z0, Ztop}) {
        const WeatherSample a = at(Z - 1e-3), b = at(Z + 1e-3);
        CHECK_THAT(a.ambient.p, WithinRel(b.ambient.p, 1e-6));
        CHECK_THAT(a.ambient.T, WithinAbs(b.ambient.T, 1e-4));
        CHECK_THAT(a.wind[0], WithinAbs(b.wind[0], 1e-4));
    }
    // Below the lowest level: the standard lapse rate continues the ISA column
    // exactly, the wind is held with no vertical derivative, dp/dz = -rho g.
    for (const double h : {-500.0, 0.0, 1500.0}) {
        WeatherSample s, s2;
        w->sample(tt, lat, lon, h, s);
        w->sample(tt, lat, lon, h + 1.0, s2);
        const double H = atmosphere::geopotential_from_geometric(h);
        CHECK_THAT(s.ambient.T, WithinAbs(atmosphere::isa_temperature(H), 1e-4));
        CHECK_THAT(s.ambient.p, WithinRel(atmosphere::isa_pressure(H), 1e-6));
        CHECK(s.wind[0] == 10.0);
        CHECK(s.dwind_dx[0][2] == 0.0);
        CHECK_THAT((s2.ambient.p - s.ambient.p) / 1.0, WithinRel(-s.ambient.rho * gravity_at(h + 0.5), 2e-4));
    }
    // Above the top level: isothermal, hydrostatic, the top wind held.
    for (const double H : {Ztop + 100.0, Ztop + 3000.0}) {
        WeatherSample s, s2;
        const double h = atmosphere::geometric_from_geopotential(H);
        w->sample(tt, lat, lon, h, s);
        w->sample(tt, lat, lon, h + 1.0, s2);
        CHECK_THAT(s.ambient.T, WithinAbs(atmosphere::isa_temperature(Ztop), 1e-4));
        CHECK(s.wind[0] == 12.0);
        CHECK(s.dwind_dx[0][2] == 0.0);
        CHECK_THAT(s2.ambient.p - s.ambient.p, WithinRel(-s.ambient.rho * gravity_at(h + 0.5), 2e-4));
    }
    CHECK(w->clamped_samples() == 0);
}

TEST_CASE("Gridded weather takes geometric vertical velocity as is, per time and level", "[weather][gridded]") {
    const std::int64_t t0 = 1'800'000'000, t1 = t0 + 3 * 3600;
    const std::vector<double> levels{70000.0, 50000.0, 30000.0};
    auto with_vertical = [&](std::int64_t t, const std::string& name, double value, std::size_t skip_level = 99) {
        auto fs = columns(levels, t);
        for (std::size_t k = 0; k < levels.size(); ++k) {
            if (k == skip_level) continue;
            fs.push_back(synthetic_field(name, levels[k], small_grid(), t, [&](double, double) { return value; }));
        }
        return fs;
    };
    GriddedWeatherOptions on;
    on.vertical_wind = true;
    const double lat = 11.0 * units::deg, lon = 101.0 * units::deg, h = 4000.0;
    {  // wz at the first time, omega at the second: both are used
        auto fs = with_vertical(t0, "wz", 0.25);
        for (auto& f : with_vertical(t1, "w", -0.5)) fs.push_back(f);
        Diagnostics d;
        const auto w = GriddedWeather::build(fs, on, d);
        INFO(d.to_string());
        REQUIRE(w);
        CHECK(w->coverage().vertical_wind);
        CHECK_FALSE(d.contains("weather.no_vertical_velocity"));
        WeatherSample s0, s1;
        w->sample(static_cast<double>(t0), lat, lon, h, s0);
        w->sample(static_cast<double>(t1), lat, lon, h, s1);
        CHECK_THAT(s0.wind[2], WithinAbs(0.25, 1e-6));
        CHECK(s1.wind[2] > 0.05);  // omega -0.5 Pa/s rises
        CHECK(s1.wind[2] < 0.1);
    }
    {  // vertical velocity missing at the top level: left out entirely, not zero there only
        Diagnostics d;
        const auto w = GriddedWeather::build(with_vertical(t0, "w", -0.5, 2), on, d);
        REQUIRE(w);
        CHECK_FALSE(w->coverage().vertical_wind);
        CHECK(d.contains("weather.no_vertical_velocity"));
        WeatherSample s;
        w->sample(static_cast<double>(t0), lat, lon, h, s);
        CHECK(s.wind[2] == 0.0);
        CHECK(s.dwind_dx[2][2] == 0.0);
    }
}

TEST_CASE("Gridded weather rejects bad columns and ignores layers and missing levels", "[weather][gridded]") {
    const std::int64_t t0 = 1'800'000'000, t1 = t0 + 3 * 3600;
    const std::vector<double> levels{70000.0, 50000.0, 30000.0};
    auto field = [](std::vector<grib2::Field>& fs, const std::string& name, double level) -> grib2::Field& {
        for (auto& f : fs) {
            if (f.name == name && f.level == level) return f;
        }
        FAIL("no " << name);
        return fs.front();
    };
    {  // a non-positive temperature
        auto fs = columns(levels, t0);
        field(fs, "t", 50000.0).values[4] = 0.0f;
        Diagnostics d;
        CHECK_FALSE(GriddedWeather::build(fs, {}, d));
        CHECK(d.contains("weather.bad_data"));
    }
    {  // heights that do not rise, in the last row of the second time: every column is checked
        auto fs = columns(levels, t0);
        for (auto& f : columns(levels, t1)) fs.push_back(f);
        for (auto& f : fs) {
            if (f.name == "gh" && f.level == 30000.0 && f.valid_time() == t1) f.values[8] = 1000.0f;
        }
        Diagnostics d;
        CHECK_FALSE(GriddedWeather::build(fs, {}, d));
        CHECK(d.contains("weather.column"));
    }
    {  // a 500-1000 hPa layer listed before the 500 hPa level, and a field with a missing level
        auto fs = columns(levels, t0);
        grib2::Field layer = field(fs, "gh", 50000.0);
        layer.level_type2 = 100;
        layer.level2 = 100000.0;
        for (float& v : layer.values) v = 5500.0f;  // a thickness, not a height
        grib2::Field unknown = field(fs, "t", 50000.0);
        unknown.level = std::numeric_limits<double>::quiet_NaN();
        fs.insert(fs.begin(), unknown);
        fs.insert(fs.begin(), layer);
        Diagnostics d;
        const auto w = GriddedWeather::build(fs, {}, d);
        INFO(d.to_string());
        REQUIRE(w);
        CHECK(d.contains("weather.layer"));
        CHECK(d.contains("weather.level"));
        CHECK(w->coverage().levels == 3);
        const double Z = atmosphere::pressure_altitude(50000.0);
        WeatherSample s;
        w->sample(static_cast<double>(t0), 11.0 * units::deg, 101.0 * units::deg,
                  atmosphere::geometric_from_geopotential(Z), s);
        CHECK_THAT(s.ambient.p, WithinRel(50000.0, 1e-6));
    }
}

TEST_CASE("Gridded weather: a single valid time is a steady field, never clamped in time", "[weather][gridded]") {
    const std::int64_t t = 1'800'000'000;
    Diagnostics d;
    const auto w = GriddedWeather::build(columns({70000.0, 50000.0, 30000.0}, t), {}, d);
    REQUIRE(w);
    WeatherSample s;
    for (double dt : {-3600.0, 0.0, 7200.0}) w->sample(static_cast<double>(t) + dt, 11.0 * units::deg, 101.0 * units::deg, 5000.0, s);
    CHECK(w->clamped_samples() == 0);
    w->sample(static_cast<double>(t), 30.0 * units::deg, 101.0 * units::deg, 5000.0, s);  // outside the grid
    CHECK(w->clamped_samples() == 1);
}

TEST_CASE("Gridded ground-speed bound holds below an upper-air grid", "[weather][gridded][optimizer]") {
    // 500-100 hPa only, ISA + 20 K: below 5.6 km the standard lapse warms the
    // samples by up to 43 K at -1000 m, beyond any node temperature + 15 K.
    const std::int64_t t = 1'800'000'000;
    Diagnostics d;
    const auto w = GriddedWeather::build(columns({50000.0, 40000.0, 30000.0, 20000.0, 10000.0}, t, 20.0, 30.0, -10.0), {}, d);
    INFO(d.to_string());
    REQUIRE(w);
    Problem P;
    P.aircraft = make_synthetic_twinjet();
    P.aircraft.mmo.value = 0.5;  // Mach-limited down to sea level, where the extrapolation is warmest
    P.weather = w;
    std::string why;
    const auto bound = ground_speed_bound(P, &why);
    INFO(why);
    REQUIRE(bound);
    const AircraftModel& ac = P.aircraft;
    double vmo_cas = ac.cas_from_ias(ac.vmo.value, 0.0);
    for (int k = 1; k < ac.detent_count(); ++k) vmo_cas = std::max(vmo_cas, ac.cas_from_ias(ac.vmo.value, k));
    double fastest = 0, warmest = 0;
    const double top = atmosphere::geometric_from_geopotential(ac.max_operating_pressure_altitude + 500 * units::ft);
    for (double h = -1000.0; h <= top; h += 100.0) {
        for (const double lat : {10.0, 10.5, 12.0}) {
            WeatherSample s;
            w->sample(static_cast<double>(t), lat * units::deg, 101.3 * units::deg, h, s);
            const double tas = std::min(airdata::tas_from_cas(vmo_cas, s.ambient.p, s.ambient.T), ac.mmo.value * s.ambient.a);
            fastest = std::max(fastest, tas + std::hypot(s.wind[0], s.wind[1]));
            warmest = std::max(warmest, s.ambient.T);
        }
    }
    INFO("bound " << *bound << " m/s, fastest sample " << fastest << " m/s; warmest " << warmest << " K, node max "
                  << w->max_temperature() << " K");
    CHECK(warmest > w->max_temperature() + 15.0);  // the case the old +15 K allowance missed
    CHECK(warmest <= w->max_temperature_above(-1000.0));
    CHECK(*bound >= fastest);
    CHECK(*bound < fastest + 10.0);  // and not a vacuous one
}

TEST_CASE("A scenario whose predicted flight outlasts the forecast is refused unless clamping is asked",
          "[weather][gridded][scenario]") {
    // f000 + f003 (12Z .. 15Z); a departure at 14:40Z arrives after 15Z.
    const std::string json = R"({
      "schema": "strangetide.scenario/1",
      "name": "gfs-late",
      "epoch": "2026-11-27T14:40:00Z",
      "aircraft": "synthetic",
      "qnh": "1013 hPa",
      "transition_altitude": "11000 ft",
      "weather": {"grib": ["gfs_20261127_12z_f000.grib2", "gfs_20261127_12z_f003.grib2"]},
      "route": {"legs": [
         {"fix": "SYNA", "position": "N13 24.0 E109 24.0"},
         {"fix": "SYNB", "position": "11.4N 107.4E"},
         {"fix": "SYNG", "position": "11.4, 104.6", "corridor": "1 NM"}
      ]},
      "initial": {"altitude": "FL350", "speed": "M0.78"},
      "gate": {"fix": "SYNG", "altitude": "between 2700 ft and 3300 ft", "speed": "130-155 kt", "flap": "FULL", "gear_down": true}
    })";
    Diagnostics d;
    CHECK_FALSE(parse_scenario_json(json, kData, d));
    INFO(d.to_string());
    CHECK(d.contains("weather.coverage"));
    std::string clamp = json;
    clamp.replace(clamp.find("\"weather\": {"), 12, "\"weather\": {\"outside\": \"clamp\", ");
    Diagnostics d2;
    const auto sc = parse_scenario_json(clamp, kData, d2);
    INFO(d2.to_string());
    REQUIRE(sc);
    CHECK(d2.contains("weather.coverage"));
    CHECK_FALSE(d2.has_errors());
}
