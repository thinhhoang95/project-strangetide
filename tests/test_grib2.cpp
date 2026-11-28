// GRIB2 decoding against real forecast messages:
//  * data/weather/gfs_20261127_12z_f00{0,3,6}.grib2: NOAA GFS 0.25 deg over
//    Vietnam, re-encoded by the NOMADS grib filter with simple packing (5.0);
//  * tests/data/weather/gfs_..._tmp250_global.grib2: one original global GFS
//    message, complex packing with spatial differencing (5.3);
//  * tests/data/weather/ecmwf_..._t250_u250.grib2: two original ECMWF open-data
//    messages, CCSDS packing (5.42).
// The same GFS temperature arrives with two packings, so they must agree to
// the packing precision; ECMWF is an independent analysis and must agree with
// GFS to meteorological accuracy. Synthetic messages cover bit-maps (explicit,
// previously defined, predefined, truncated), scanning modes, complex packing
// (5.2, 5.3 orders 1 and 2, missing-value management, no groups, zero-width
// references), exact CCSDS round trips through libaec's encoder (signed
// samples too), layers and missing levels, a global grid closing on itself
// (Lo1 = Lo2) and malformed input.

#include <libaec.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "strangetide/grib2.hpp"
#include "strangetide/gridded_weather.hpp"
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

const grib2::Field& find(const std::vector<grib2::Field>& fs, std::string_view name, double level) {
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

// --- a minimal GRIB2 writer for synthetic messages ---
using Bytes = std::vector<std::uint8_t>;
void put(Bytes& b, std::uint64_t v, int n) {
    for (int i = n - 1; i >= 0; --i) b.push_back(static_cast<std::uint8_t>((v >> (8 * i)) & 0xFF));
}
void put_signed(Bytes& b, std::int64_t v, int n) {
    std::uint64_t m = static_cast<std::uint64_t>(v < 0 ? -v : v);
    if (v < 0) m |= std::uint64_t{1} << (8 * n - 1);
    put(b, m, n);
}
void section(Bytes& msg, int number, const Bytes& body) {
    put(msg, body.size() + 5, 4);
    msg.push_back(static_cast<std::uint8_t>(number));
    msg.insert(msg.end(), body.begin(), body.end());
}
// A message from (section number, body) pairs: indicator, sections, "7777".
Bytes message(const std::vector<std::pair<int, Bytes>>& sections) {
    Bytes body;
    for (const auto& [num, b] : sections) section(body, num, b);
    Bytes msg{'G', 'R', 'I', 'B', 0, 0, 0, 2};
    put(msg, 16 + body.size() + 4, 8);
    msg.insert(msg.end(), body.begin(), body.end());
    for (char c : std::string("7777")) msg.push_back(static_cast<std::uint8_t>(c));
    return msg;
}

// MSB-first bit stream (the complex-packing encoder below).
struct BitWriter {
    Bytes bytes;
    int used = 8;  // bits used in the last byte
    void write(std::uint64_t v, int n) {
        for (int k = n - 1; k >= 0; --k) {
            if (used == 8) {
                bytes.push_back(0);
                used = 0;
            }
            if ((v >> k) & 1) bytes.back() = static_cast<std::uint8_t>(bytes.back() | (0x80 >> used));
            ++used;
        }
    }
    void align() { used = 8; }
};
int bits_for(std::uint64_t v) {  // bits to hold 0..v
    int n = 0;
    while (v >> n) ++n;
    return n;
}

struct GridSpec {
    int ni = 3, nj = 2;
    double la1 = 11.0, lo1 = 100.0, la2 = 10.0, lo2 = 102.0;
    std::uint8_t scan = 0x00;
    std::uint8_t resolution = 0x30;  // flag table 3.3: increments given
};
Bytes section1() {  // ECMWF, run 2026-11-27 12Z
    Bytes s1;
    put(s1, 98, 2);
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
    return s1;
}
Bytes section3(const GridSpec& g) {
    Bytes s3;
    s3.push_back(0);
    put(s3, static_cast<std::uint64_t>(g.ni * g.nj), 4);
    s3.push_back(0);
    s3.push_back(0);
    put(s3, 0, 2);  // template 3.0
    s3.push_back(6);
    for (int k = 0; k < 15; ++k) s3.push_back(0);  // radius / axes
    put(s3, static_cast<std::uint64_t>(g.ni), 4);
    put(s3, static_cast<std::uint64_t>(g.nj), 4);
    put(s3, 0, 4);
    put(s3, 0xFFFFFFFFu, 4);
    put_signed(s3, std::llround(g.la1 * 1e6), 4);
    put_signed(s3, std::llround(g.lo1 * 1e6), 4);
    s3.push_back(g.resolution);
    put_signed(s3, std::llround(g.la2 * 1e6), 4);
    put_signed(s3, std::llround(g.lo2 * 1e6), 4);
    put(s3, static_cast<std::uint64_t>(std::llround(std::abs(g.lo2 - g.lo1) / (g.ni - 1) * 1e6)), 4);
    put(s3, static_cast<std::uint64_t>(std::llround(std::abs(g.la2 - g.la1) / (g.nj - 1) * 1e6)), 4);
    s3.push_back(g.scan);
    return s3;
}
// Product 4.0, + 3 h. Surfaces: type, scale byte and scaled value (raw octets).
struct Surfaces {
    int type1 = 100;
    std::uint8_t scale1 = 0;
    std::uint32_t value1 = 50000;
    int type2 = 255;
    std::uint8_t scale2 = 0;
    std::uint32_t value2 = 0;
};
Bytes section4(const Surfaces& sf = {}, int category = 0, int number = 0) {  // default: temperature at 500 hPa
    Bytes s4;
    put(s4, 0, 2);
    put(s4, 0, 2);  // template 4.0
    s4.push_back(static_cast<std::uint8_t>(category));
    s4.push_back(static_cast<std::uint8_t>(number));
    s4.push_back(2);
    s4.push_back(0);
    s4.push_back(0);
    put(s4, 0, 2);
    s4.push_back(0);
    s4.push_back(1);  // hours
    put(s4, 3, 4);
    s4.push_back(static_cast<std::uint8_t>(sf.type1));
    s4.push_back(sf.scale1);
    put(s4, sf.value1, 4);
    s4.push_back(static_cast<std::uint8_t>(sf.type2));
    s4.push_back(sf.scale2);
    put(s4, sf.value2, 4);
    return s4;
}
Bytes section6(const std::vector<bool>& present) {  // explicit bit-map, or none if empty
    Bytes s6;
    if (present.empty()) {
        s6.push_back(255);
        return s6;
    }
    s6.push_back(0);
    Bytes bits((present.size() + 7) / 8, 0);
    for (std::size_t n = 0; n < present.size(); ++n) {
        if (present[n]) bits[n / 8] = static_cast<std::uint8_t>(bits[n / 8] | (0x80 >> (n % 8)));
    }
    s6.insert(s6.end(), bits.begin(), bits.end());
    return s6;
}
Bytes section6_indicator(int ind) { return Bytes{static_cast<std::uint8_t>(ind)}; }

struct Packed {
    Bytes s5, s7;  // section bodies
};
Bytes ieee(float f) {
    std::uint32_t u = 0;
    std::memcpy(&u, &f, sizeof u);
    Bytes b;
    put(b, u, 4);
    return b;
}
Packed simple16(const std::vector<int>& values) {  // template 5.0, R = 0, 16 bits
    Packed pk;
    put(pk.s5, values.size(), 4);
    put(pk.s5, 0, 2);
    put(pk.s5, 0, 4);  // R = 0.0f
    put_signed(pk.s5, 0, 2);
    put_signed(pk.s5, 0, 2);
    pk.s5.push_back(16);
    pk.s5.push_back(0);
    for (int v : values) put(pk.s7, static_cast<std::uint64_t>(v), 2);
    return pk;
}

// Complex packing (5.2, order 0) or with spatial differencing (5.3, order 1/2)
// of scaled values x >= 0 (decoded value R + x), groups of `group_length`
// points. miss[k]: 0 present, 1 primary missing, 2 secondary missing (mvm).
struct Complex {
    int order = 0;
    int ext_bytes = 2;
    int group_length = 4;
    int mvm = 0;
    float R = 0.0f;
};
Packed complex_pack(const std::vector<std::int64_t>& x, const Complex& c, std::vector<int> miss = {}) {
    const std::size_t n = x.size();
    if (miss.empty()) miss.assign(n, 0);
    std::vector<std::int64_t> d(n, 0);  // what is packed per point (present points)
    std::int64_t ival1 = 0, ival2 = 0, minsd = 0;
    if (c.order > 0) {
        std::vector<std::size_t> idx;
        for (std::size_t k = 0; k < n; ++k) {
            if (!miss[k]) idx.push_back(k);
        }
        const auto ord = static_cast<std::size_t>(c.order);
        std::vector<std::int64_t> g(idx.size(), 0);
        for (std::size_t q = ord; q < idx.size(); ++q) {
            g[q] = c.order == 1 ? x[idx[q]] - x[idx[q - 1]] : x[idx[q]] - 2 * x[idx[q - 1]] + x[idx[q - 2]];
        }
        if (!idx.empty()) ival1 = x[idx[0]];
        if (idx.size() > 1) ival2 = x[idx[1]];
        if (idx.size() > ord) minsd = *std::min_element(g.begin() + static_cast<std::ptrdiff_t>(ord), g.end());
        for (std::size_t q = ord; q < idx.size(); ++q) g[q] -= minsd;  // the first `order` stay 0 (dummies)
        for (std::size_t q = 0; q < idx.size(); ++q) d[idx[q]] = g[q];
    } else {
        for (std::size_t k = 0; k < n; ++k) d[k] = miss[k] ? 0 : x[k];
    }
    struct Group {
        std::size_t start = 0, len = 0;
        std::int64_t ref = 0;  // -1 / -2: all primary / all secondary missing
        int width = 0;
    };
    std::vector<Group> groups;
    const auto L = static_cast<std::size_t>(c.group_length);
    std::int64_t max_ref = 0;
    for (std::size_t s = 0; s < n; s += L) {
        Group gr{s, std::min(L, n - s), 0, 0};
        std::int64_t mn = INT64_MAX, mx = INT64_MIN;
        bool has1 = false, has2 = false;
        for (std::size_t k = s; k < s + gr.len; ++k) {
            if (miss[k] == 1) has1 = true;
            else if (miss[k] == 2) has2 = true;
            else {
                mn = std::min(mn, d[k]);
                mx = std::max(mx, d[k]);
            }
        }
        if (mn > mx && !(has1 && has2)) {  // all of one kind of missing
            gr.ref = has1 ? -1 : -2;
        } else if (mn > mx) {  // both kinds, no value: codes 2^w - 1 / 2^w - 2
            gr.ref = 0;
            gr.width = 2;
        } else {
            gr.ref = mn;
            // Room above the values for the missing codes in every group (the
            // decoder tests every value against them when mvm >= 1).
            gr.width = bits_for(static_cast<std::uint64_t>(mx - mn + c.mvm));
            max_ref = std::max(max_ref, mn);
        }
        groups.push_back(gr);
    }
    const int nbits = bits_for(static_cast<std::uint64_t>(max_ref + c.mvm));
    int wmin = 64, wmax = 0;
    for (const Group& gr : groups) {
        wmin = std::min(wmin, gr.width);
        wmax = std::max(wmax, gr.width);
    }
    const int gw_bits = bits_for(static_cast<std::uint64_t>(wmax - wmin));

    BitWriter bw;
    if (c.order > 0) {
        bw.write(static_cast<std::uint64_t>(ival1), 8 * c.ext_bytes);  // unsigned
        if (c.order == 2) bw.write(static_cast<std::uint64_t>(ival2), 8 * c.ext_bytes);
        bw.write(minsd < 0 ? 1u : 0u, 1);  // sign and magnitude
        bw.write(static_cast<std::uint64_t>(minsd < 0 ? -minsd : minsd), 8 * c.ext_bytes - 1);
    }
    for (const Group& gr : groups) {
        const std::int64_t all_ones = (std::int64_t{1} << nbits) - 1;
        bw.write(static_cast<std::uint64_t>(gr.ref == -1 ? all_ones : gr.ref == -2 ? all_ones - 1 : gr.ref), nbits);
    }
    bw.align();
    for (const Group& gr : groups) bw.write(static_cast<std::uint64_t>(gr.width - wmin), gw_bits);
    bw.align();
    bw.align();  // lengths: all L (0 bits), the last one given apart
    for (const Group& gr : groups) {
        for (std::size_t k = gr.start; k < gr.start + gr.len && gr.width > 0; ++k) {
            const std::uint64_t ones = (std::uint64_t{1} << gr.width) - 1;
            const std::uint64_t raw = miss[k] == 1 ? ones : miss[k] == 2 ? ones - 1 : static_cast<std::uint64_t>(d[k] - gr.ref);
            bw.write(raw, gr.width);
        }
    }
    Packed pk;
    pk.s7 = bw.bytes;
    put(pk.s5, n, 4);
    put(pk.s5, c.order > 0 ? 3 : 2, 2);
    const Bytes r = ieee(c.R);
    pk.s5.insert(pk.s5.end(), r.begin(), r.end());
    put_signed(pk.s5, 0, 2);  // E
    put_signed(pk.s5, 0, 2);  // D
    pk.s5.push_back(static_cast<std::uint8_t>(nbits));
    pk.s5.push_back(0);  // floating point
    pk.s5.push_back(1);  // general group splitting
    pk.s5.push_back(static_cast<std::uint8_t>(c.mvm));
    put(pk.s5, 0, 4);
    put(pk.s5, 0, 4);
    put(pk.s5, groups.size(), 4);
    pk.s5.push_back(static_cast<std::uint8_t>(wmin));
    pk.s5.push_back(static_cast<std::uint8_t>(gw_bits));
    put(pk.s5, L, 4);  // reference group length
    pk.s5.push_back(1);
    put(pk.s5, groups.back().len, 4);
    pk.s5.push_back(0);  // bits for the scaled lengths
    if (c.order > 0) {
        pk.s5.push_back(static_cast<std::uint8_t>(c.order));
        pk.s5.push_back(static_cast<std::uint8_t>(c.ext_bytes));
    }
    return pk;
}

// CCSDS (5.42) through libaec's encoder: `x` as samples of `nbits` bits.
Packed ccsds_pack(const std::vector<std::int64_t>& x, int nbits, unsigned flags, float R = 0.0f) {
    std::size_t nbytes = static_cast<std::size_t>((nbits + 7) / 8);
    if (nbytes == 3 && !(flags & AEC_DATA_3BYTE)) nbytes = 4;
    Bytes in(x.size() * nbytes);
    const std::uint64_t mask = (std::uint64_t{1} << nbits) - 1;
    for (std::size_t k = 0; k < x.size(); ++k) {
        // Signed: two's complement in `nbits` bits, as libaec's encoder reads it
        // (its decoder writes them sign-extended to the sample bytes instead).
        const auto u = static_cast<std::uint64_t>(x[k]) & mask;
        for (std::size_t q = 0; q < nbytes; ++q) {
            const auto byte = static_cast<std::uint8_t>((u >> (8 * q)) & 0xFF);  // q-th least significant
            in[k * nbytes + ((flags & AEC_DATA_MSB) ? nbytes - 1 - q : q)] = byte;
        }
    }
    Bytes out(in.size() * 2 + 256);
    aec_stream strm{};
    strm.bits_per_sample = static_cast<unsigned>(nbits);
    strm.block_size = 16;
    strm.rsi = 8;
    strm.flags = flags;
    strm.next_in = in.data();
    strm.avail_in = in.size();
    strm.next_out = out.data();
    strm.avail_out = out.size();
    REQUIRE(aec_buffer_encode(&strm) == AEC_OK);
    out.resize(strm.total_out);
    Packed pk;
    pk.s7 = out;
    put(pk.s5, x.size(), 4);
    put(pk.s5, 42, 2);
    const Bytes r = ieee(R);
    pk.s5.insert(pk.s5.end(), r.begin(), r.end());
    put_signed(pk.s5, 0, 2);
    put_signed(pk.s5, 0, 2);
    pk.s5.push_back(static_cast<std::uint8_t>(nbits));
    pk.s5.push_back(0);
    pk.s5.push_back(static_cast<std::uint8_t>(flags));
    pk.s5.push_back(16);
    put(pk.s5, 8, 2);
    return pk;
}

// One field: grid, product, packing and bit-map section.
Bytes one_field(const GridSpec& g, const Packed& pk, const Bytes& s6 = Bytes{255}, const Surfaces& sf = {}) {
    return message({{1, section1()}, {3, section3(g)}, {4, section4(sf)}, {5, pk.s5}, {6, s6}, {7, pk.s7}});
}

std::vector<grib2::Field> decode_bytes(const Bytes& msg, Diagnostics& d) {
    return grib2::decode(msg.data(), msg.size(), {}, d);
}

// Temperature at 500 hPa, 2026-11-27 12Z + 3 h, ni x nj grid from (la1, lo1)
// in scanning order `scan`, integer values (16 bits), optional bit-map.
std::vector<std::uint8_t> synthetic(int ni, int nj, double la1, double lo1, double la2, double lo2, std::uint8_t scan,
                                    const std::vector<int>& values, const std::vector<bool>& present = {}) {
    return one_field(GridSpec{ni, nj, la1, lo1, la2, lo2, scan}, simple16(values), section6(present));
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
    CHECK(worst < 5e-5);  // float rounding (3.05e-5 K): the two decodes agree exactly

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

namespace {

// 4 x 3 grid (12 points, 1 deg), scanned north to south.
const GridSpec kGrid43{4, 3, 12.0, 100.0, 10.0, 103.0};

// The single field's values back in scanning order (mode 0: north row first).
std::vector<float> scan_values(const std::vector<grib2::Field>& f) {
    std::vector<float> out;
    if (f.size() != 1) return out;
    for (int j = f[0].grid.nj - 1; j >= 0; --j) {
        for (int i = 0; i < f[0].grid.ni; ++i) out.push_back(f[0].at(i, j));
    }
    return out;
}

}  // namespace

TEST_CASE("GRIB2 complex packing (5.2, 5.3 orders 1 and 2) round-trips exactly", "[grib2]") {
    // Smooth large values: in 2-octet descriptors the first values have their
    // top bit set (they are unsigned; only the minimum difference has a sign).
    std::vector<std::int64_t> x;
    for (int k = 0; k < 12; ++k) x.push_back(40000 + 37 * k + (k * k) % 7);
    for (int order : {0, 1, 2}) {
        // 12: one group, so with differencing every group reference is 0 and
        // the reference width (octet 20) is 0 although the values vary.
        for (int glen : {3, 5, 12}) {
            Complex c;
            c.order = order;
            c.group_length = glen;
            c.R = 100.0f;
            const Packed pk = complex_pack(x, c);
            if (order > 0 && glen == 12) REQUIRE(pk.s5[14] == 0);
            Diagnostics d;
            const auto v = scan_values(decode_bytes(one_field(kGrid43, pk), d));
            INFO("order " << order << ", group length " << glen << ": " << d.to_string());
            REQUIRE(v.size() == x.size());
            for (std::size_t k = 0; k < x.size(); ++k) CHECK(v[k] == static_cast<float>(100.0 + static_cast<double>(x[k])));
        }
    }
    {  // 5.2 with zero-width references (the minimum is 0, one group)
        const std::vector<std::int64_t> y{0, 5, 3, 9, 2, 0, 7, 1, 4, 8, 6, 3};
        Complex c;
        c.group_length = 12;
        const Packed pk = complex_pack(y, c);
        REQUIRE(pk.s5[14] == 0);
        Diagnostics d;
        const auto v = scan_values(decode_bytes(one_field(kGrid43, pk), d));
        INFO(d.to_string());
        REQUIRE(v.size() == y.size());
        for (std::size_t k = 0; k < y.size(); ++k) CHECK(v[k] == static_cast<float>(y[k]));
    }
    {  // a constant field has no groups (NG = 0): every value is R
        Complex c;
        c.order = 1;
        c.R = 250.5f;
        Packed pk = complex_pack(x, c);
        pk.s5[14] = 0;                                                         // reference width
        for (std::size_t q = 26; q < 30; ++q) pk.s5[q] = 0;                    // NG
        pk.s7.clear();
        Diagnostics d;
        const auto v = scan_values(decode_bytes(one_field(kGrid43, pk), d));
        INFO(d.to_string());
        REQUIRE(v.size() == 12);
        for (float f : v) CHECK(f == 250.5f);
    }
    {  // every point bit-mapped out: no values at all
        Diagnostics d;
        const auto f = decode_bytes(one_field(kGrid43, simple16({}), section6(std::vector<bool>(12, false))), d);
        INFO(d.to_string());
        REQUIRE(f.size() == 1);
        for (float v : f[0].values) CHECK(std::isnan(v));
    }
}

TEST_CASE("GRIB2 complex packing: missing-value management 1 and 2", "[grib2]") {
    const std::vector<std::int64_t> x{5, 7, 0, 9, 0, 0, 0, 0, 12, 0, 15, 11};
    // Groups of 4: mixed, all primary, mixed with a secondary; then all
    // secondary and a group with both kinds.
    const std::vector<std::vector<int>> patterns{{0, 0, 1, 0, 1, 1, 1, 1, 0, 2, 0, 0},
                                                 {0, 0, 0, 0, 2, 2, 2, 2, 1, 2, 0, 0}};
    for (int mvm : {1, 2}) {
        for (const auto& pattern : patterns) {
            std::vector<int> miss = pattern;
            if (mvm == 1) std::replace(miss.begin(), miss.end(), 2, 1);
            for (int order : {0, 1, 2}) {
                Complex c;
                c.order = order;
                c.mvm = mvm;
                Diagnostics d;
                const auto v = scan_values(decode_bytes(one_field(kGrid43, complex_pack(x, c, miss)), d));
                INFO("mvm " << mvm << ", order " << order << ": " << d.to_string());
                REQUIRE(v.size() == x.size());
                for (std::size_t k = 0; k < x.size(); ++k) {
                    if (miss[k]) CHECK(std::isnan(v[k]));
                    else CHECK(v[k] == static_cast<float>(x[k]));
                }
            }
        }
    }
}

TEST_CASE("GRIB2 complex packing rejects descriptor widths it cannot read", "[grib2]") {
    std::vector<std::int64_t> x;
    for (int k = 0; k < 12; ++k) x.push_back(100 + 3 * k);
    {  // 5-octet spatial-differencing descriptors: more than the 32-bit reader holds
        Complex c;
        c.order = 2;
        c.ext_bytes = 5;
        Diagnostics d;
        CHECK(decode_bytes(one_field(kGrid43, complex_pack(x, c)), d).empty());
        CHECK(d.contains("grib2.unsupported"));
        CHECK_FALSE(d.has_errors());
    }
    {  // a 40-bit group-width field
        Complex c;
        c.order = 1;
        Packed pk = complex_pack(x, c);
        pk.s5[31] = 40;
        Diagnostics d;
        CHECK(decode_bytes(one_field(kGrid43, pk), d).empty());
        CHECK(d.contains("grib2.corrupt"));
    }
}

TEST_CASE("GRIB2 CCSDS packing round-trips through libaec, signed samples included", "[grib2]") {
    const GridSpec g{20, 15, 25.0, 100.0, 11.0, 119.0};  // 300 points: not a whole number of blocks
    auto field = [](int nbits, bool is_signed) {
        std::vector<std::int64_t> x(300);
        const std::int64_t hi = is_signed ? (std::int64_t{1} << (nbits - 1)) - 1 : (std::int64_t{1} << nbits) - 1;
        const std::int64_t lo = is_signed ? -hi - 1 : 0;
        for (std::size_t k = 0; k < x.size(); ++k) {
            const double kk = static_cast<double>(k);
            const double s = 0.5 + 0.45 * std::sin(0.05 * kk) + 0.04 * std::cos(1.7 * kk);
            x[k] = lo + static_cast<std::int64_t>(s * static_cast<double>(hi - lo));
        }
        x[7] = lo;
        x[11] = hi;
        return x;
    };
    for (const bool is_signed : {false, true}) {
        for (int nbits : {7, 12, 16, 20, 24, 32}) {
            for (const unsigned msb : {0u, unsigned{AEC_DATA_MSB}}) {
                for (const unsigned three : {0u, unsigned{AEC_DATA_3BYTE}}) {
                    const unsigned flags =
                        unsigned{AEC_DATA_PREPROCESS} | msb | three | (is_signed ? unsigned{AEC_DATA_SIGNED} : 0u);
                    const auto x = field(nbits, is_signed);
                    Diagnostics d;
                    const auto v = scan_values(decode_bytes(one_field(g, ccsds_pack(x, nbits, flags, 1000.0f)), d));
                    INFO((is_signed ? "signed " : "unsigned ") << nbits << " bits, flags " << flags << ": "
                                                               << d.to_string());
                    REQUIRE(v.size() == x.size());
                    for (std::size_t k = 0; k < x.size(); ++k) {
                        INFO("sample " << k << " = " << x[k]);
                        REQUIRE(v[k] == static_cast<float>(1000.0 + static_cast<double>(x[k])));
                    }
                }
            }
        }
    }
}

TEST_CASE("GRIB2 bit-maps: previously defined, predefined, truncated and stale", "[grib2]") {
    const GridSpec g{3, 2, 11.0, 100.0, 10.0, 102.0};
    const std::vector<bool> mask{true, false, true, true, false, true};
    auto product = [](std::uint32_t level) {
        Surfaces sf;
        sf.value1 = level;
        return section4(sf);
    };
    const Packed four = simple16({10, 20, 30, 40}), six = simple16({1, 2, 3, 4, 5, 6});
    {  // 0 (defined), 255 (none), 254 (the one defined before): the third is masked as the first
        const Bytes msg = message({{1, section1()}, {3, section3(g)},
                                   {4, product(50000)}, {5, four.s5}, {6, section6(mask)}, {7, four.s7},
                                   {4, product(40000)}, {5, six.s5}, {6, section6_indicator(255)}, {7, six.s7},
                                   {4, product(30000)}, {5, four.s5}, {6, section6_indicator(254)}, {7, four.s7}});
        Diagnostics d;
        const auto f = decode_bytes(msg, d);
        INFO(d.to_string());
        REQUIRE(f.size() == 3);
        CHECK_FALSE(d.has_errors());
        CHECK(f[1].level == 40000.0);
        CHECK(f[1].at(1, 1) == 2.0f);
        CHECK(f[2].level == 30000.0);
        CHECK(f[2].at(0, 1) == 10.0f);
        CHECK(std::isnan(f[2].at(1, 1)));
        CHECK(f[2].at(2, 0) == 40.0f);
        for (std::size_t k = 0; k < 6; ++k) CHECK(std::isnan(f[2].values[k]) == std::isnan(f[0].values[k]));
    }
    {  // 254 with none defined before: corrupt, not decoded unmasked
        Diagnostics d;
        CHECK(decode_bytes(one_field(g, six, section6_indicator(254)), d).empty());
        CHECK(d.contains("grib2.corrupt"));
    }
    {  // predefined by the centre (1..253): skipped with a warning, not decoded unmasked
        Diagnostics d;
        CHECK(decode_bytes(one_field(g, six, section6_indicator(7)), d).empty());
        CHECK(d.contains("grib2.unsupported"));
        CHECK_FALSE(d.has_errors());
    }
    {  // 8 bits for 12 points (as many ones as values): corrupt, not a silently missing tail
        Diagnostics d;
        CHECK(decode_bytes(one_field(kGrid43, simple16({1, 2, 3, 4, 5}), Bytes{0, 0xF8}), d).empty());
        CHECK(d.contains("grib2.corrupt"));
    }
    {  // a new grid of another size: the earlier bit-map no longer applies
        const Bytes msg = message({{1, section1()}, {3, section3(g)},
                                   {4, product(50000)}, {5, four.s5}, {6, section6(mask)}, {7, four.s7},
                                   {3, section3(kGrid43)},
                                   {4, product(40000)}, {5, four.s5}, {6, section6_indicator(254)}, {7, four.s7}});
        Diagnostics d;
        const auto f = decode_bytes(msg, d);
        CHECK(f.size() == 1);
        CHECK(d.contains("grib2.corrupt"));
    }
}

TEST_CASE("GRIB2 boustrophedon and column-major scans; a row order that contradicts La1/La2", "[grib2]") {
    const std::vector<int> v{1, 2, 3, 4, 5, 6};
    {  // 0x10: adjacent rows in opposite directions (north row west to east, then back)
        Diagnostics d;
        const auto f = decode_bytes(synthetic(3, 2, 11.0, 100.0, 10.0, 102.0, 0x10, v), d);
        REQUIRE(f.size() == 1);
        CHECK(f[0].at(0, 1) == 1.0f);
        CHECK(f[0].at(2, 1) == 3.0f);
        CHECK(f[0].at(2, 0) == 4.0f);
        CHECK(f[0].at(0, 0) == 6.0f);
    }
    {  // 0x20: consecutive points along a column (north to south), columns west to east
        Diagnostics d;
        const auto f = decode_bytes(synthetic(3, 2, 11.0, 100.0, 10.0, 102.0, 0x20, v), d);
        REQUIRE(f.size() == 1);
        CHECK(f[0].at(0, 1) == 1.0f);
        CHECK(f[0].at(0, 0) == 2.0f);
        CHECK(f[0].at(1, 1) == 3.0f);
        CHECK(f[0].at(2, 0) == 6.0f);
    }
    {  // scanning north to south (bit 2 clear) but La1 south of La2: rejected, not flipped
        Diagnostics d;
        CHECK(decode_bytes(synthetic(3, 2, 10.0, 100.0, 11.0, 102.0, 0x00, v), d).empty());
        CHECK(d.contains("grib2.unsupported"));
    }
}

TEST_CASE("GRIB2 levels: layers keep their second surface, a missing scale is a missing level", "[grib2]") {
    const Packed six = simple16({1, 2, 3, 4, 5, 6});
    const GridSpec g{3, 2, 11.0, 100.0, 10.0, 102.0};
    auto field_with = [&](const Surfaces& sf) {
        Diagnostics d;
        const auto f = decode_bytes(one_field(g, six, Bytes{255}, sf), d);
        REQUIRE(f.size() == 1);
        return f[0];
    };
    const grib2::Field single = field_with({});
    CHECK(single.level == 50000.0);
    CHECK(single.level_type2 == 255);
    CHECK(std::isnan(single.level2));
    Surfaces layer;
    layer.type2 = 100;
    layer.value2 = 100000;
    const grib2::Field l = field_with(layer);
    CHECK(l.level == 50000.0);
    CHECK(l.level_type2 == 100);
    CHECK(l.level2 == 100000.0);
    Surfaces scaled;
    scaled.scale1 = 2;
    scaled.value1 = 5000000;
    CHECK_THAT(field_with(scaled).level, WithinRel(50000.0, 1e-12));
    Surfaces negative;
    negative.scale1 = 0x81;  // -1
    negative.value1 = 5000;
    CHECK_THAT(field_with(negative).level, WithinRel(50000.0, 1e-12));
    Surfaces missing;
    missing.scale1 = 0xFF;
    CHECK(std::isnan(field_with(missing).level));
}

namespace {

// 0..360 deg in 9 columns of 45 deg (the last repeats the first), 10N..10S in
// 3 rows, scanned north to south; value(column, row from north).
Bytes closing_grid(std::uint8_t resolution, const std::function<int(int, int)>& value, int category = 0,
                   int number = 0, std::uint32_t level = 50000) {
    std::vector<int> v;
    for (int jj = 0; jj < 3; ++jj) {
        for (int ii = 0; ii < 9; ++ii) v.push_back(value(ii % 8, jj));
    }
    Surfaces sf;
    sf.value1 = level;
    const Packed pk = simple16(v);
    return message({{1, section1()},
                    {3, section3(GridSpec{9, 3, 10.0, 0.0, -10.0, 360.0, 0x00, resolution})},
                    {4, section4(sf, category, number)},
                    {5, pk.s5},
                    {6, Bytes{255}},
                    {7, pk.s7}});
}

}  // namespace

TEST_CASE("GRIB2 global grid whose last column repeats the first (Lo1 = Lo2)", "[grib2]") {
    for (const std::uint8_t resolution : {std::uint8_t{0x30}, std::uint8_t{0x10}}) {  // Di given / derived
        INFO("resolution flags " << int{resolution});
        Diagnostics d;
        const auto f = decode_bytes(closing_grid(resolution, [](int i, int jj) { return 10 * i + jj; }), d);
        INFO(d.to_string());
        REQUIRE(f.size() == 1);
        const grib2::Field& g = f[0];
        CHECK(g.grid.ni == 8);  // the repeated column is dropped
        CHECK_THAT(g.grid.di, WithinAbs(45.0, 1e-9));
        CHECK(g.grid.periodic());
        CHECK(g.values.size() == 24);
        for (int i = 0; i < 8; ++i) CHECK(g.at(i, 2) == static_cast<float>(10 * i));
        // A crop across the prime meridian keeps both sides.
        const grib2::Field c = grib2::crop(g, grib2::Box{-5, 5, -50, 50});
        CHECK(node_value(c, 0.0, -45.0) == 71.0f);
        CHECK(node_value(c, 0.0, 0.0) == 1.0f);
        CHECK(node_value(c, 0.0, 45.0) == 11.0f);
    }
}

TEST_CASE("Gridded weather from a Lo1 = Lo2 global grid cropped across the prime meridian", "[grib2][gridded]") {
    // gh, t, u, v at 700, 500 and 300 hPa; u = 20 + 3 x column.
    Bytes all;
    const std::vector<std::pair<std::uint32_t, int>> levels{{70000, 3012}, {50000, 5574}, {30000, 9164}};
    for (const auto& [p, z] : levels) {
        const int zz = z, tt = static_cast<int>(std::lround(288.15 - 0.0065 * z));
        for (const Bytes& m : {closing_grid(0x30, [zz](int, int) { return zz; }, 3, 5, p),
                               closing_grid(0x30, [tt](int, int) { return tt; }, 0, 0, p),
                               closing_grid(0x30, [](int i, int) { return 20 + 3 * i; }, 2, 2, p),
                               closing_grid(0x30, [](int, int) { return 0; }, 2, 3, p)}) {
            all.insert(all.end(), m.begin(), m.end());
        }
    }
    Diagnostics d;
    grib2::ReadOptions ro;
    ro.region = grib2::Box{-5, 5, -60, 60};
    const auto fields = grib2::decode(all.data(), all.size(), ro, d);
    REQUIRE(fields.size() == 12);
    const auto w = GriddedWeather::build(fields, {}, d);
    INFO(d.to_string());
    REQUIRE(w);
    CHECK(w->covers(0.0, -50.0));
    CHECK(w->covers(0.0, 50.0));
    const double t = parse_utc("2026-11-27T15:00:00Z");
    WeatherSample s;
    w->sample(t, 0.0, -30.0 * units::deg, 6000.0, s);  // 2/3 of column 7 (315 deg), 1/3 of column 0
    CHECK_THAT(s.wind[0], WithinAbs(2.0 / 3.0 * 41.0 + 1.0 / 3.0 * 20.0, 1e-5));
    w->sample(t, 0.0, 30.0 * units::deg, 6000.0, s);  // 1/3 of column 0, 2/3 of column 1
    CHECK_THAT(s.wind[0], WithinAbs(1.0 / 3.0 * 20.0 + 2.0 / 3.0 * 23.0, 1e-5));
    CHECK(w->clamped_samples() == 0);
}
