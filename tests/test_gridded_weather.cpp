// Gridded forecast weather: node reproduction, time interpolation, the wind
// gradient against finite differences, omega -> w, the antimeridian, edge
// clamping, the certified ground-speed bound, and a scenario flown through
// GFS winds.

#include <algorithm>
#include <functional>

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

const grib2::Field& find(const std::vector<grib2::Field>& fs, const std::string& name, double level) {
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

    // Hydrostatic consistency inside a layer: dp/dz = -rho g within 2 %.
    WeatherSample a, b;
    const double h = h_ell_at_gpm(gh.at(i, j)) + 300.0;
    w->sample(cov.t_first, lat * units::deg, lon * units::deg, h, a);
    w->sample(cov.t_first, lat * units::deg, lon * units::deg, h + 10.0, b);
    const double dpdz = (b.ambient.p - a.ambient.p) / 10.0;
    CHECK_THAT(dpdz, WithinRel(-a.ambient.rho * 9.80665, 0.02));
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
    const Trajectory tr = simulate(sc->problem, sc->baseline, s);
    INFO(tr.status_detail);
    CHECK(tr.reached_gate());
    CHECK(tr.weather_version.find("gridded-weather/1 NCEP") == 0);
    CHECK(gw->clamped_samples() == 0);

    std::string why;
    const auto bound = ground_speed_bound(sc->problem, &why);
    INFO(why);
    REQUIRE(bound);
    CHECK(*bound > gw->max_wind_speed());

    // A route that leaves the grid is refused unless clamping is requested.
    std::string far = json;
    far.replace(far.find("N13 24.0 E109 24.0"), 18, "N27 00.0 E109 24.0");
    Diagnostics d2;
    CHECK_FALSE(parse_scenario_json(far, kData, d2));
    INFO(d2.to_string());
    CHECK(d2.contains("weather.coverage"));
}
