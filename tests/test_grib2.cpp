// GRIB2 decoding against real forecast messages:
//  * data/weather/gfs_20261127_12z_f00{0,3,6}.grib2: NOAA GFS 0.25 deg over
//    Vietnam, re-encoded by the NOMADS grib filter with simple packing (5.0);
//  * tests/data/weather/gfs_..._tmp250_global.grib2: one original global GFS
//    message, complex packing with spatial differencing (5.3);
//  * tests/data/weather/ecmwf_..._t250_u250.grib2: two original ECMWF open-data
//    messages, CCSDS packing (5.42).
// The same GFS temperature arrives with two packings, so they must agree to
// the packing precision; ECMWF is an independent analysis and must agree with
// GFS to meteorological accuracy. Synthetic messages cover bit-maps, scanning
// modes and malformed input.

#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "strangetide/grib2.hpp"
#include "test_helpers.hpp"

using namespace strangetide;

namespace {

const std::string kData = std::string(STRANGETIDE_SOURCE_DIR) + "/data/weather/";
const std::string kTestData = std::string(STRANGETIDE_TEST_DATA_DIR) + "/weather/";

std::vector<grib2::Field> read(const std::string& path, const grib2::ReadOptions& o = {}) {
    Diagnostics d;
    auto f = grib2::read_file(path, o, d);
    INFO(d.to_string());
    REQUIRE(f);
    return std::move(*f);
}

const grib2::Field& find(const std::vector<grib2::Field>& fs, const std::string& name, double level) {
    for (const auto& f : fs) {
        if (f.name == name && f.level == level) return f;
    }
    FAIL("field " << name << " at " << level << " Pa not found");
    return fs.front();
}

// Value of a field at a grid longitude/latitude (deg) that is a node.
float node_value(const grib2::Field& f, double lat, double lon) {
    const double x = std::fmod(lon - f.grid.lon_west + 720.0, 360.0) / f.grid.di;
    const double y = (lat - f.grid.lat_south) / f.grid.dj;
    const int i = static_cast<int>(std::lround(x));
    const int j = static_cast<int>(std::lround(y));
    REQUIRE(std::abs(x - i) < 1e-6);
    REQUIRE(std::abs(y - j) < 1e-6);
    return f.at(i, j);
}

// --- a minimal GRIB2 writer for synthetic messages (simple packing) ---
void put(std::vector<std::uint8_t>& b, std::uint64_t v, int n) {
    for (int i = n - 1; i >= 0; --i) b.push_back(static_cast<std::uint8_t>((v >> (8 * i)) & 0xFF));
}
void put_signed(std::vector<std::uint8_t>& b, std::int64_t v, int n) {
    std::uint64_t m = static_cast<std::uint64_t>(v < 0 ? -v : v);
    if (v < 0) m |= std::uint64_t{1} << (8 * n - 1);
    put(b, m, n);
}
void section(std::vector<std::uint8_t>& msg, int number, const std::vector<std::uint8_t>& body) {
    put(msg, body.size() + 5, 4);
    msg.push_back(static_cast<std::uint8_t>(number));
    msg.insert(msg.end(), body.begin(), body.end());
}

// Temperature at 500 hPa, 2026-11-27 12Z + 3 h, ni x nj grid from (la1, lo1)
// in scanning order `scan`, integer values (16 bits), optional bit-map.
std::vector<std::uint8_t> synthetic(int ni, int nj, double la1, double lo1, double la2, double lo2, std::uint8_t scan,
                                    const std::vector<int>& values, const std::vector<bool>& present = {}) {
    std::vector<std::uint8_t> s1, s3, s4, s5, s6, s7;
    put(s1, 98, 2);  // ECMWF
    put(s1, 0, 2);
    s1.push_back(2);
    s1.push_back(0);
    s1.push_back(1);  // start of forecast
    put(s1, 2026, 2);
    s1.push_back(11);
    s1.push_back(27);
    s1.push_back(12);
    s1.push_back(0);
    s1.push_back(0);
    s1.push_back(0);
    s1.push_back(1);

    s3.push_back(0);
    put(s3, static_cast<std::uint64_t>(ni * nj), 4);
    s3.push_back(0);
    s3.push_back(0);
    put(s3, 0, 2);  // template 3.0
    s3.push_back(6);
    for (int k = 0; k < 15; ++k) s3.push_back(0);  // radius / axes
    put(s3, static_cast<std::uint64_t>(ni), 4);
    put(s3, static_cast<std::uint64_t>(nj), 4);
    put(s3, 0, 4);
    put(s3, 0xFFFFFFFFu, 4);
    put_signed(s3, std::llround(la1 * 1e6), 4);
    put_signed(s3, std::llround(lo1 * 1e6), 4);
    s3.push_back(0x30);  // increments given
    put_signed(s3, std::llround(la2 * 1e6), 4);
    put_signed(s3, std::llround(lo2 * 1e6), 4);
    put(s3, static_cast<std::uint64_t>(std::llround(std::abs(lo2 - lo1) / (ni - 1) * 1e6)), 4);
    put(s3, static_cast<std::uint64_t>(std::llround(std::abs(la2 - la1) / (nj - 1) * 1e6)), 4);
    s3.push_back(scan);

    put(s4, 0, 2);
    put(s4, 0, 2);  // template 4.0
    s4.push_back(0);  // temperature
    s4.push_back(0);
    s4.push_back(2);
    s4.push_back(0);
    s4.push_back(0);
    put(s4, 0, 2);
    s4.push_back(0);
    s4.push_back(1);  // hours
    put(s4, 3, 4);
    s4.push_back(100);  // isobaric
    s4.push_back(0);
    put(s4, 50000, 4);
    s4.push_back(255);
    s4.push_back(0);
    put(s4, 0, 4);

    std::size_t count = values.size();
    put(s5, count, 4);
    put(s5, 0, 2);  // template 5.0
    put(s5, 0, 4);  // R = 0.0f
    put_signed(s5, 0, 2);
    put_signed(s5, 0, 2);
    s5.push_back(16);
    s5.push_back(0);

    if (present.empty()) {
        s6.push_back(255);
    } else {
        s6.push_back(0);
        std::vector<std::uint8_t> bits((present.size() + 7) / 8, 0);
        for (std::size_t n = 0; n < present.size(); ++n) {
            if (present[n]) bits[n / 8] |= static_cast<std::uint8_t>(0x80 >> (n % 8));
        }
        s6.insert(s6.end(), bits.begin(), bits.end());
    }
    for (int v : values) put(s7, static_cast<std::uint64_t>(v), 2);

    std::vector<std::uint8_t> body;
    section(body, 1, s1);
    section(body, 3, s3);
    section(body, 4, s4);
    section(body, 5, s5);
    section(body, 6, s6);
    section(body, 7, s7);
    std::vector<std::uint8_t> msg{'G', 'R', 'I', 'B', 0, 0, 0, 2};
    put(msg, 16 + body.size() + 4, 8);
    msg.insert(msg.end(), body.begin(), body.end());
    for (char c : std::string("7777")) msg.push_back(static_cast<std::uint8_t>(c));
    return msg;
}

}  // namespace

TEST_CASE("GRIB2 simple packing: the GFS subset decodes with its grid, times and levels", "[grib2]") {
    const auto fields = read(kData + "gfs_20261127_12z_f000.grib2");
    CHECK(fields.size() == 86);  // 5 variables x 17 levels + PRMSL
    const auto& t250 = find(fields, "t", 25000.0);
    CHECK(t250.packing_template == 0);
    CHECK(t250.centre == 7);
    CHECK(t250.reference_time == static_cast<std::int64_t>(parse_utc("2026-11-27T12:00:00Z")));
    CHECK(t250.forecast_seconds == 0);
    CHECK(t250.grid.ni == 57);
    CHECK(t250.grid.nj == 73);
    CHECK_THAT(t250.grid.lat_south, WithinAbs(6.0, 1e-9));
    CHECK_THAT(t250.grid.lat_north(), WithinAbs(24.0, 1e-9));
    CHECK_THAT(t250.grid.lon_west, WithinAbs(100.0, 1e-9));
    CHECK_THAT(t250.grid.lon_east(), WithinAbs(114.0, 1e-9));
    CHECK_FALSE(t250.grid.periodic());
    for (float v : t250.values) {
        REQUIRE(v > 210.0f);
        REQUIRE(v < 245.0f);
    }
    const auto& gh250 = find(fields, "gh", 25000.0);
    CHECK(node_value(gh250, 10.0, 106.0) > 10500.0f);
    CHECK(node_value(gh250, 10.0, 106.0) < 11300.0f);
    const auto& w500 = find(fields, "w", 50000.0);  // omega, Pa/s
    CHECK(std::abs(node_value(w500, 10.0, 106.0)) < 5.0f);

    const auto later = read(kData + "gfs_20261127_12z_f003.grib2");
    CHECK(find(later, "t", 25000.0).forecast_seconds == 3 * 3600);
    CHECK(find(later, "t", 25000.0).valid_time() == t250.valid_time() + 3 * 3600);
}

TEST_CASE("GRIB2 complex packing with spatial differencing reproduces the GFS values", "[grib2]") {
    const auto global = read(kTestData + "gfs_20261127_12z_f000_tmp250_global.grib2");
    REQUIRE(global.size() == 1);
    const grib2::Field& g = global.front();
    CHECK(g.packing_template == 3);
    CHECK(g.grid.ni == 1440);
    CHECK(g.grid.nj == 721);
    CHECK(g.grid.periodic());
    CHECK_THAT(g.grid.lat_south, WithinAbs(-90.0, 1e-9));

    // The same analysis, simple-packed by the NOMADS filter over Vietnam.
    const auto subset = read(kData + "gfs_20261127_12z_f000.grib2");
    const grib2::Field& s = find(subset, "t", 25000.0);
    double worst = 0;
    for (int j = 0; j < s.grid.nj; ++j) {
        for (int i = 0; i < s.grid.ni; ++i) {
            const double lat = s.grid.lat_south + j * s.grid.dj;
            const double lon = s.grid.lon_west + i * s.grid.di;
            worst = std::max(worst, std::abs(static_cast<double>(node_value(g, lat, lon) - s.at(i, j))));
        }
    }
    INFO("largest difference " << worst << " K");
    CHECK(worst < 0.02);

    // Physically plausible everywhere: no unpacking garbage.
    float lo = 1e9f, hi = -1e9f;
    for (float v : g.values) {
        lo = std::min(lo, v);
        hi = std::max(hi, v);
    }
    CHECK(lo > 190.0f);
    CHECK(hi < 250.0f);
}

TEST_CASE("GRIB2 CCSDS packing (ECMWF) agrees with an independent GFS analysis", "[grib2]") {
    const auto ec = read(kTestData + "ecmwf_20261127_12z_0h_t250_u250.grib2");
    REQUIRE(ec.size() == 2);
    const auto& t = find(ec, "t", 25000.0);
    const auto& u = find(ec, "u", 25000.0);
    CHECK(t.packing_template == 42);
    CHECK(t.centre == 98);
    CHECK(t.grid.periodic());
    CHECK(t.reference_time == static_cast<std::int64_t>(parse_utc("2026-11-27T12:00:00Z")));

    const auto gfs = read(kData + "gfs_20261127_12z_f000.grib2");
    const auto& gt = find(gfs, "t", 25000.0);
    const auto& gu = find(gfs, "u", 25000.0);
    double st = 0, st2 = 0, su2 = 0;
    int n = 0;
    for (int j = 0; j < gt.grid.nj; ++j) {
        for (int i = 0; i < gt.grid.ni; ++i) {
            const double lat = gt.grid.lat_south + j * gt.grid.dj;
            const double lon = gt.grid.lon_west + i * gt.grid.di;
            const double dt = node_value(t, lat, lon) - gt.at(i, j);
            const double du = node_value(u, lat, lon) - gu.at(i, j);
            st += dt;
            st2 += dt * dt;
            su2 += du * du;
            ++n;
        }
    }
    const double bias = st / n, rms_t = std::sqrt(st2 / n), rms_u = std::sqrt(su2 / n);
    INFO("T bias " << bias << " K, T rms " << rms_t << " K, u rms " << rms_u << " m/s");
    CHECK(std::abs(bias) < 1.0);
    CHECK(rms_t < 1.5);
    CHECK(rms_u < 4.0);
}

TEST_CASE("GRIB2 crop wraps a periodic grid across the antimeridian", "[grib2]") {
    const auto global = read(kTestData + "gfs_20261127_12z_f000_tmp250_global.grib2");
    const grib2::Field& g = global.front();
    const grib2::Field c = grib2::crop(g, grib2::Box{-5, 5, 175, 185});
    CHECK(c.grid.ni == 43);  // 10 deg + 3 cells
    CHECK_THAT(c.grid.lon_west, WithinAbs(174.75, 1e-9));
    CHECK_THAT(c.grid.lat_south, WithinAbs(-5.25, 1e-9));
    CHECK_FALSE(c.grid.periodic());
    for (double lon : {175.0, 180.0, 184.0}) {
        CHECK(node_value(c, 0.0, lon) == node_value(g, 0.0, lon));
    }
    // A west edge given as negative longitude is the same box.
    const grib2::Field c2 = grib2::crop(g, grib2::Box{-5, 5, -185, -175});
    CHECK(c2.grid.same_as(c.grid));

    // Reading with a region crops while decoding.
    grib2::ReadOptions ro;
    ro.region = grib2::Box{8, 12, 104, 108};
    const auto small = read(kTestData + "gfs_20261127_12z_f000_tmp250_global.grib2", ro);
    CHECK(small.front().grid.ni == 19);
    CHECK(small.front().grid.nj == 19);
    CHECK(node_value(small.front(), 10.0, 106.0) == node_value(g, 10.0, 106.0));
}

TEST_CASE("GRIB2 scanning modes and bit-maps map to the canonical order", "[grib2]") {
    // 3 x 2 grid, values 1..6 in scanning order.
    const std::vector<int> v{1, 2, 3, 4, 5, 6};
    Diagnostics d;
    // Mode 0: north to south, west to east (the usual one).
    auto m0 = synthetic(3, 2, 11.0, 100.0, 10.0, 102.0, 0x00, v);
    auto f0 = grib2::decode(m0.data(), m0.size(), {}, d);
    REQUIRE(f0.size() == 1);
    CHECK(f0[0].at(0, 1) == 1.0f);  // north-west
    CHECK(f0[0].at(2, 0) == 6.0f);  // south-east
    CHECK(f0[0].forecast_seconds == 3 * 3600);
    CHECK(f0[0].level == 50000.0);
    // Mode 0x40: south to north.
    auto m1 = synthetic(3, 2, 10.0, 100.0, 11.0, 102.0, 0x40, v);
    auto f1 = grib2::decode(m1.data(), m1.size(), {}, d);
    REQUIRE(f1.size() == 1);
    CHECK(f1[0].at(0, 0) == 1.0f);
    CHECK(f1[0].at(2, 1) == 6.0f);
    // Mode 0xC0: south to north, east to west.
    auto m2 = synthetic(3, 2, 10.0, 102.0, 11.0, 100.0, 0xC0, v);
    auto f2 = grib2::decode(m2.data(), m2.size(), {}, d);
    REQUIRE(f2.size() == 1);
    CHECK(f2[0].at(2, 0) == 1.0f);
    CHECK(f2[0].at(0, 1) == 6.0f);
    CHECK_THAT(f2[0].grid.lon_west, WithinAbs(100.0, 1e-9));
    // Bit-map: points 2 and 5 missing; four values present.
    auto m3 = synthetic(3, 2, 11.0, 100.0, 10.0, 102.0, 0x00, {10, 20, 30, 40}, {true, false, true, true, false, true});
    auto f3 = grib2::decode(m3.data(), m3.size(), {}, d);
    INFO(d.to_string());
    REQUIRE(f3.size() == 1);
    CHECK(f3[0].at(0, 1) == 10.0f);
    CHECK(std::isnan(f3[0].at(1, 1)));
    CHECK(f3[0].at(2, 1) == 20.0f);
    CHECK(f3[0].at(0, 0) == 30.0f);
    CHECK(std::isnan(f3[0].at(1, 0)));
    CHECK(f3[0].at(2, 0) == 40.0f);
    CHECK_FALSE(d.has_errors());
}

TEST_CASE("GRIB2 malformed input is reported, never decoded", "[grib2]") {
    const std::vector<int> v{1, 2, 3, 4, 5, 6};
    auto msg = synthetic(3, 2, 11.0, 100.0, 10.0, 102.0, 0x00, v);
    {
        Diagnostics d;
        auto cut = msg;
        cut.resize(cut.size() - 10);  // truncated
        CHECK(grib2::decode(cut.data(), cut.size(), {}, d).empty());
        CHECK(d.contains("grib2.truncated"));
    }
    {
        Diagnostics d;
        auto bad = msg;
        bad[bad.size() - 1] = 'X';  // no end section
        CHECK(grib2::decode(bad.data(), bad.size(), {}, d).empty());
        CHECK(d.contains("grib2.corrupt"));
    }
    {
        Diagnostics d;
        std::vector<std::uint8_t> junk(100, 0x55);
        CHECK(grib2::decode(junk.data(), junk.size(), {}, d).empty());
    }
    {
        Diagnostics d;
        CHECK_FALSE(grib2::read_file(kTestData + "does_not_exist.grib2", {}, d));
        CHECK(d.contains("grib2.io"));
    }
    {  // header-only inventory
        Diagnostics d;
        std::ifstream in(kData + "gfs_20261127_12z_f000.grib2", std::ios::binary);
        std::vector<std::uint8_t> buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        const auto inv = grib2::inventory(buf.data(), buf.size(), d);
        CHECK(inv.size() == 86);
        CHECK(inv.front().grid_template == 0);
        CHECK(inv.front().ni == 57);
    }
}
