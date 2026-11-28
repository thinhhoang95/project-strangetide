#include "strangetide/grib2.hpp"

#include <libaec.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <sstream>

namespace strangetide::grib2 {

namespace {

constexpr float kMissing = std::numeric_limits<float>::quiet_NaN();

// Octet readers. Comments use the 1-based octet numbers of the WMO manual;
// p[k - 1] is octet k of a section.
std::uint64_t be(const std::uint8_t* p, int n) {
    std::uint64_t v = 0;
    for (int i = 0; i < n; ++i) v = (v << 8) | p[i];
    return v;
}
// GRIB2 signed integers are sign-and-magnitude (most significant bit = sign).
std::int64_t sm(const std::uint8_t* p, int n) {
    const std::uint64_t v = be(p, n);
    const std::uint64_t sign = std::uint64_t{1} << (8 * n - 1);
    const auto mag = static_cast<std::int64_t>(v & ~sign);
    return (v & sign) ? -mag : mag;
}
float ieee32(const std::uint8_t* p) {
    const auto u = static_cast<std::uint32_t>(be(p, 4));
    float f = 0;
    std::memcpy(&f, &u, sizeof f);
    return f;
}

// MSB-first bit stream over a byte range.
class BitReader {
public:
    BitReader(const std::uint8_t* data, std::size_t size) : data_(data), size_(size), total_(size * 8) {}

    std::uint32_t read(int n) {  // n <= 32 (callers validate widths; wider reads fail)
        if (n <= 0) return 0;
        if (n > 32 || pos_ + static_cast<std::size_t>(n) > total_) {
            overrun_ = true;
            pos_ = total_;
            return 0;
        }
        const std::size_t byte = pos_ >> 3;
        const int off = static_cast<int>(pos_ & 7);
        const int need = (off + n + 7) / 8;  // <= 5 bytes for n <= 32
        std::uint64_t v = 0;
        for (int k = 0; k < need; ++k) {
            const std::size_t b = byte + static_cast<std::size_t>(k);
            v = (v << 8) | (b < size_ ? data_[b] : 0u);
        }
        v >>= (need * 8 - off - n);
        pos_ += static_cast<std::size_t>(n);
        return static_cast<std::uint32_t>(v & ((std::uint64_t{1} << n) - 1));
    }
    // Sign-and-magnitude integer of n bits.
    std::int64_t read_signed(int n) {
        if (n <= 1) return read(n);
        const std::uint32_t s = read(1);
        const auto m = static_cast<std::int64_t>(read(n - 1));
        return s ? -m : m;
    }
    void align() { pos_ = (pos_ + 7) & ~std::size_t{7}; }
    [[nodiscard]] bool overrun() const { return overrun_; }

private:
    const std::uint8_t* data_;
    std::size_t size_;
    std::size_t total_;
    std::size_t pos_ = 0;
    bool overrun_ = false;
};

std::int64_t days_from_civil(int y, int m, int d) {  // proleptic Gregorian, H. Hinnant
    y -= m <= 2 ? 1 : 0;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const int yoe = y - era * 400;
    const int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return static_cast<std::int64_t>(era) * 146097 + doe - 719468;
}

double wrap360d(double x) {
    double r = std::fmod(x, 360.0);
    if (r < 0) r += 360.0;
    if (r >= 360.0) r -= 360.0;
    return r;
}

struct Span {
    const std::uint8_t* p = nullptr;
    std::size_t len = 0;
    explicit operator bool() const { return p != nullptr; }
};

struct Header {
    int discipline = 0;
    int centre = 0;
    std::int64_t reference_time = 0;
};

struct GridParse {
    LatLonGrid grid;  // as stored (a closing column included)
    bool i_negative = false, j_positive = false, consecutive_j = false, boustrophedon = false;
    bool closing_column = false;  // Lo1 = Lo2: the last column repeats the first
};

std::optional<GridParse> parse_grid(Span s3, std::string& why) {
    if (s3.len < 14) {
        why = "section 3 too short";
        return std::nullopt;
    }
    const int tmpl = static_cast<int>(be(s3.p + 12, 2));
    if (tmpl != 0) {
        why = "grid template 3." + std::to_string(tmpl) + " (only 3.0, regular lat/lon, is supported)";
        return std::nullopt;
    }
    if (s3.len < 72) {
        why = "grid template 3.0 truncated";
        return std::nullopt;
    }
    if (s3.p[10] != 0) {
        why = "grid with an optional list of points per row (quasi-regular) is not supported";
        return std::nullopt;
    }
    const std::uint8_t* p = s3.p;
    GridParse g;
    g.grid.earth_shape = p[14];
    g.grid.ni = static_cast<int>(be(p + 30, 4));
    g.grid.nj = static_cast<int>(be(p + 34, 4));
    const std::uint64_t basic = be(p + 38, 4);
    const std::uint64_t sub = be(p + 42, 4);
    const double unit =
        (basic == 0 || basic == 0xFFFFFFFFu || sub == 0 || sub == 0xFFFFFFFFu) ? 1e-6
                                                                               : static_cast<double>(basic) / static_cast<double>(sub);
    const double la1 = static_cast<double>(sm(p + 46, 4)) * unit;
    const double lo1 = static_cast<double>(sm(p + 50, 4)) * unit;
    const std::uint8_t flags = p[54];
    const double la2 = static_cast<double>(sm(p + 55, 4)) * unit;
    const double lo2 = static_cast<double>(sm(p + 59, 4)) * unit;
    const std::uint64_t di_raw = be(p + 63, 4);
    const std::uint64_t dj_raw = be(p + 67, 4);
    const std::uint8_t scan = p[71];
    g.i_negative = (scan & 0x80) != 0;
    g.j_positive = (scan & 0x40) != 0;
    g.consecutive_j = (scan & 0x20) != 0;
    g.boustrophedon = (scan & 0x10) != 0;
    g.grid.winds_grid_relative = (flags & 0x08) != 0;
    if (g.grid.ni < 2 || g.grid.nj < 2) {
        why = "grid needs at least 2 x 2 points";
        return std::nullopt;
    }
    g.grid.lat_south = std::min(la1, la2);
    const double lat_span = std::abs(la2 - la1);
    if (lat_span > 0 && (la2 > la1) != g.j_positive) {  // else the rows would be silently flipped
        why = "the scanning mode's row direction (flag table 3.4 bit 2) disagrees with La1 and La2";
        return std::nullopt;
    }
    const double lon_west = g.i_negative ? lo2 : lo1;
    double lon_span = wrap360d((g.i_negative ? lo1 - lo2 : lo2 - lo1));
    // First and last points on one meridian: a global grid closing on itself.
    g.closing_column = lon_span < 1e-6 || lon_span > 360.0 - 1e-6;
    if (g.closing_column) lon_span = 360.0;
    const bool di_given = (flags & 0x20) != 0 && di_raw != 0xFFFFFFFFu;
    const bool dj_given = (flags & 0x10) != 0 && dj_raw != 0xFFFFFFFFu;
    g.grid.dj = dj_given ? static_cast<double>(dj_raw) * unit : lat_span / (g.grid.nj - 1);
    g.grid.di = di_given ? static_cast<double>(di_raw) * unit : lon_span / (g.grid.ni - 1);
    if (!(g.grid.di > 0) || !(g.grid.dj > 0)) {
        why = "grid increments are not positive";
        return std::nullopt;
    }
    // Consistency of the corner points with the increments (to 1/10 of a cell).
    if (std::abs(lat_span - (g.grid.nj - 1) * g.grid.dj) > 0.1 * g.grid.dj) {
        why = "latitude span does not match Nj and Dj";
        return std::nullopt;
    }
    if (std::abs(lon_span - (g.grid.ni - 1) * g.grid.di) > 0.1 * g.grid.di) {
        why = "longitude span does not match Ni and Di";
        return std::nullopt;
    }
    if (g.closing_column && g.grid.ni < 3) {
        why = "grid needs at least 2 x 2 points";
        return std::nullopt;
    }
    g.grid.lon_west = wrap360d(lon_west);
    return g;
}

// Scale factor (1 octet) + scaled value (4 octets), both sign-and-magnitude
// (as NCEP g2c); either all ones means missing.
double level_value(const std::uint8_t* p) {
    if (p[0] == 0xFF || be(p + 1, 4) == 0xFFFFFFFFu) return std::numeric_limits<double>::quiet_NaN();
    const auto scale = sm(p, 1);
    return static_cast<double>(sm(p + 1, 4)) * std::pow(10.0, -static_cast<double>(scale));
}

std::int64_t time_unit_seconds(int code) {  // code table 4.4
    switch (code) {
        case 0: return 60;
        case 1: return 3600;
        case 2: return 86400;
        case 10: return 3 * 3600;
        case 11: return 6 * 3600;
        case 12: return 12 * 3600;
        case 13: return 1;
        default: return -1;
    }
}

struct Product {
    int category = 0, number = 0;
    int level_type = 0;
    double level = 0;
    int level_type2 = 255;
    double level2 = std::numeric_limits<double>::quiet_NaN();
    std::int64_t forecast_seconds = 0;
    int ensemble_member = -1;
    int tmpl = 0;
};

std::optional<Product> parse_product(Span s4, std::string& why) {
    if (s4.len < 9) {
        why = "section 4 too short";
        return std::nullopt;
    }
    Product pr;
    pr.tmpl = static_cast<int>(be(s4.p + 7, 2));
    if (pr.tmpl != 0 && pr.tmpl != 1) {
        why = "product template 4." + std::to_string(pr.tmpl) + " (only 4.0 and 4.1 are supported)";
        return std::nullopt;
    }
    if (s4.len < (pr.tmpl == 1 ? 37u : 34u)) {
        why = "product template truncated";
        return std::nullopt;
    }
    const std::uint8_t* p = s4.p;
    pr.category = p[9];
    pr.number = p[10];
    const std::int64_t unit = time_unit_seconds(p[17]);
    if (unit < 0) {
        why = "unsupported forecast time unit (code table 4.4 value " + std::to_string(p[17]) + ")";
        return std::nullopt;
    }
    pr.forecast_seconds = sm(p + 18, 4) * unit;
    pr.level_type = p[22];
    pr.level = level_value(p + 23);
    pr.level_type2 = p[28];  // second fixed surface (octets 29-34): a layer unless 255
    if (pr.level_type2 != 255) pr.level2 = level_value(p + 29);
    if (pr.tmpl == 1) pr.ensemble_member = p[35];
    return pr;
}

const char* packing_name(int t) {
    switch (t) {
        case 0: return "simple";
        case 2: return "complex";
        case 3: return "complex with spatial differencing";
        case 4: return "IEEE floating point";
        case 40: return "JPEG 2000";
        case 41: return "PNG";
        case 42: return "CCSDS";
        default: return "unknown";
    }
}

// Unpack section 7 into `n` values (NaN = missing value in complex packing).
bool unpack(Span s5, Span s7, std::size_t n, std::vector<float>& out, std::string& why) {
    const int tmpl = static_cast<int>(be(s5.p + 9, 2));
    if (tmpl != 0 && tmpl != 2 && tmpl != 3 && tmpl != 42) {
        why = std::string("packing template 5.") + std::to_string(tmpl) + " (" + packing_name(tmpl) +
              ") is not supported (5.0, 5.2, 5.3 and 5.42 are)";
        return false;
    }
    if (s5.len < 21) {
        why = "section 5 truncated";
        return false;
    }
    const double R = ieee32(s5.p + 11);
    const double bscale = std::ldexp(1.0, static_cast<int>(sm(s5.p + 15, 2)));
    const double dscale = std::pow(10.0, -static_cast<double>(sm(s5.p + 17, 2)));
    const int nbits = s5.p[19];
    const std::uint8_t* data = s7.p + 5;
    const std::size_t dlen = s7.len - 5;
    out.assign(n, 0.0f);
    auto value = [&](double x) { return static_cast<float>((R + x * bscale) * dscale); };

    if (n == 0) return true;  // every point bit-mapped out
    if (nbits > 32) {
        why = "more than 32 bits per value";
        return false;
    }
    // Constant field. In complex packing (5.2/5.3) octet 20 is the width of the
    // group references instead, and a constant field has no groups (below).
    if (nbits == 0 && (tmpl == 0 || tmpl == 42)) {
        std::fill(out.begin(), out.end(), value(0.0));
        return true;
    }

    if (tmpl == 0) {
        BitReader br(data, dlen);
        for (std::size_t k = 0; k < n; ++k) out[k] = value(br.read(nbits));
        if (br.overrun()) {
            why = "simple-packed data shorter than the declared number of values";
            return false;
        }
        return true;
    }

    if (tmpl == 42) {
        if (s5.len < 25) {
            why = "CCSDS template truncated";
            return false;
        }
        const unsigned flags = s5.p[21];
        std::size_t nbytes = static_cast<std::size_t>((nbits + 7) / 8);
        if (nbytes == 3 && !(flags & AEC_DATA_3BYTE)) nbytes = 4;
        std::vector<unsigned char> buf(n * nbytes);
        aec_stream strm{};
        strm.flags = flags;
        strm.bits_per_sample = static_cast<unsigned>(nbits);
        strm.block_size = s5.p[22];
        strm.rsi = static_cast<unsigned>(be(s5.p + 23, 2));
        strm.next_in = data;
        strm.avail_in = dlen;
        strm.next_out = buf.data();
        strm.avail_out = buf.size();
        const int status = aec_buffer_decode(&strm);
        if (status != AEC_OK) {
            why = "CCSDS decoding failed (libaec status " + std::to_string(status) + ")";
            return false;
        }
        if (strm.total_out != buf.size()) {
            why = "CCSDS stream produced " + std::to_string(strm.total_out) + " bytes, expected " +
                  std::to_string(buf.size());
            return false;
        }
        const bool msb = (flags & AEC_DATA_MSB) != 0;
        // AEC_DATA_SIGNED: libaec writes two's complement samples of `nbits`
        // bits (sign-extended to the sample bytes); undo it from `nbits`.
        const bool is_signed = (flags & AEC_DATA_SIGNED) != 0;
        const std::uint64_t mask = (std::uint64_t{1} << nbits) - 1;
        const std::int64_t sign = std::int64_t{1} << (nbits - 1);
        for (std::size_t k = 0; k < n; ++k) {
            const unsigned char* b = buf.data() + k * nbytes;
            std::uint32_t x = 0;
            if (msb) {
                for (std::size_t q = 0; q < nbytes; ++q) x = (x << 8) | b[q];
            } else {
                for (std::size_t q = nbytes; q-- > 0;) x = (x << 8) | b[q];
            }
            if (is_signed) {
                const auto s = static_cast<std::int64_t>(x & mask);
                out[k] = value(static_cast<double>((s ^ sign) - sign));
            } else {
                out[k] = value(x);
            }
        }
        return true;
    }

    // Complex packing (5.2) and complex packing with spatial differencing (5.3).
    const bool spatial = tmpl == 3;
    if (s5.len < (spatial ? 49u : 47u)) {
        why = "complex packing template truncated";
        return false;
    }
    const int mvm = s5.p[22];  // missing value management
    const auto ng = static_cast<std::size_t>(be(s5.p + 31, 4));
    const std::uint32_t ref_gw = s5.p[35];
    const int gw_bits = s5.p[36];
    const auto ref_gl = static_cast<std::uint32_t>(be(s5.p + 37, 4));
    const std::uint32_t gl_inc = s5.p[41];
    const auto last_len = static_cast<std::uint32_t>(be(s5.p + 42, 4));
    const int gl_bits = s5.p[46];
    const int order = spatial ? s5.p[47] : 0;
    const int ext_bytes = spatial ? s5.p[48] : 0;
    if (mvm > 2) {
        why = "unknown missing-value management " + std::to_string(mvm);
        return false;
    }
    if (spatial && (order < 1 || order > 2)) {
        why = "spatial differencing order " + std::to_string(order) + " is not 1 or 2";
        return false;
    }
    if (spatial && ext_bytes > 4) {
        why = "spatial differencing descriptors of " + std::to_string(ext_bytes) +
              " octets are not supported (at most 4)";
        return false;
    }
    if (gw_bits > 32 || gl_bits > 32) {
        why = "group width or length fields wider than 32 bits";
        return false;
    }
    if (ng == 0) {  // constant field (as NCEP g2c)
        std::fill(out.begin(), out.end(), value(0.0));
        return true;
    }
    if (ng > n) {
        why = "invalid number of groups";
        return false;
    }

    BitReader br(data, dlen);
    std::int64_t ival1 = 0, ival2 = 0, minsd = 0;
    if (spatial) {
        // The first original values are unsigned (NCEP g2c and ecCodes read them
        // so; g2c also writes them with a clear top bit); only the overall
        // minimum of the differences is sign-and-magnitude (template 7.3 note 4).
        ival1 = br.read(8 * ext_bytes);
        if (order == 2) ival2 = br.read(8 * ext_bytes);
        minsd = br.read_signed(8 * ext_bytes);
    }
    std::vector<std::uint32_t> gref(ng), gwidth(ng), glen(ng);
    for (auto& g : gref) g = br.read(nbits);
    br.align();
    for (auto& g : gwidth) g = ref_gw + br.read(gw_bits);
    br.align();
    for (auto& g : glen) g = ref_gl + gl_inc * br.read(gl_bits);
    br.align();
    glen.back() = last_len;
    std::size_t total = 0;
    for (std::uint32_t l : glen) total += l;
    if (total != n) {
        why = "group lengths sum to " + std::to_string(total) + ", expected " + std::to_string(n) + " values";
        return false;
    }

    std::vector<std::int64_t> ival(n, 0);
    std::vector<std::uint8_t> missing(n, 0);
    // A zero-width group is missing when its reference is all ones in `nbits`
    // bits (0 for nbits = 0), as NCEP g2c and ecCodes decide it.
    const std::uint32_t ref_missing = nbits >= 32 ? 0xFFFFFFFFu : ((1u << nbits) - 1u);
    std::size_t k = 0;
    for (std::size_t g = 0; g < ng; ++g) {
        const std::uint32_t w = gwidth[g];
        if (w > 32) {
            why = "group width above 32 bits";
            return false;
        }
        if (w == 0) {
            int m = 0;
            if (mvm >= 1 && gref[g] == ref_missing) m = 1;
            else if (mvm == 2 && gref[g] == ref_missing - 1) m = 2;
            for (std::uint32_t q = 0; q < glen[g]; ++q, ++k) {
                missing[k] = static_cast<std::uint8_t>(m);
                ival[k] = gref[g];
            }
        } else {
            const std::uint32_t msng = w >= 32 ? 0xFFFFFFFFu : ((1u << w) - 1u);
            for (std::uint32_t q = 0; q < glen[g]; ++q, ++k) {
                const std::uint32_t raw = br.read(static_cast<int>(w));
                if (mvm >= 1 && raw == msng) missing[k] = 1;
                else if (mvm == 2 && raw == msng - 1) missing[k] = 2;
                else ival[k] = static_cast<std::int64_t>(raw) + gref[g];
            }
        }
    }
    if (br.overrun()) {
        why = "complex-packed data shorter than the declared groups";
        return false;
    }

    if (spatial) {  // undo the differencing over the non-missing values, in order
        std::int64_t prev1 = 0, prev2 = 0;
        std::size_t seen = 0;
        for (std::size_t q = 0; q < n; ++q) {
            if (missing[q]) continue;
            std::int64_t v = 0;
            if (seen == 0) {
                v = ival1;
            } else if (order == 2 && seen == 1) {
                v = ival2;
            } else if (order == 1) {
                v = ival[q] + minsd + prev1;
            } else {
                v = ival[q] + minsd + 2 * prev1 - prev2;
            }
            ival[q] = v;
            prev2 = prev1;
            prev1 = v;
            ++seen;
        }
    }
    for (std::size_t q = 0; q < n; ++q) out[q] = missing[q] ? kMissing : value(static_cast<double>(ival[q]));
    return true;
}

// Removes the last canonical column of a grid whose last column repeats the
// first (Lo1 = Lo2), leaving a periodic grid.
void drop_closing_column(Field& f) {
    const auto ni = static_cast<std::size_t>(f.grid.ni), nj = static_cast<std::size_t>(f.grid.nj);
    std::vector<float> v;
    v.reserve((ni - 1) * nj);
    for (std::size_t j = 0; j < nj; ++j) {
        v.insert(v.end(), f.values.begin() + static_cast<std::ptrdiff_t>(j * ni),
                 f.values.begin() + static_cast<std::ptrdiff_t>(j * ni + ni - 1));
    }
    f.values = std::move(v);
    f.grid.ni -= 1;
}

// Values in scanning order -> canonical order (south to north, west to east).
std::vector<float> to_canonical(const std::vector<float>& in, const GridParse& g) {
    const int ni = g.grid.ni, nj = g.grid.nj;
    std::vector<float> out(in.size());
    for (std::size_t n = 0; n < in.size(); ++n) {
        int ii = 0, jj = 0;
        if (!g.consecutive_j) {
            jj = static_cast<int>(n / static_cast<std::size_t>(ni));
            ii = static_cast<int>(n % static_cast<std::size_t>(ni));
            if (g.boustrophedon && (jj & 1)) ii = ni - 1 - ii;
        } else {
            ii = static_cast<int>(n / static_cast<std::size_t>(nj));
            jj = static_cast<int>(n % static_cast<std::size_t>(nj));
            if (g.boustrophedon && (ii & 1)) jj = nj - 1 - jj;
        }
        const int i = g.i_negative ? ni - 1 - ii : ii;
        const int j = g.j_positive ? jj : nj - 1 - jj;
        out[static_cast<std::size_t>(j) * static_cast<std::size_t>(ni) + static_cast<std::size_t>(i)] = in[n];
    }
    return out;
}

template <typename F>
void walk_messages(const std::uint8_t* data, std::size_t size, Diagnostics& diags, const std::string& source, F&& fn) {
    std::size_t pos = 0;
    while (pos + 16 <= size) {
        const std::uint8_t* hit = nullptr;
        for (std::size_t q = pos; q + 4 <= size; ++q) {
            if (data[q] == 'G' && data[q + 1] == 'R' && data[q + 2] == 'I' && data[q + 3] == 'B') {
                hit = data + q;
                break;
            }
        }
        if (!hit) return;
        const std::size_t off = static_cast<std::size_t>(hit - data);
        if (off + 16 > size) return;
        const int edition = hit[7];
        if (edition != 2) {
            const std::size_t len1 = static_cast<std::size_t>(be(hit + 4, 3));
            diags.warning("grib2.edition", "GRIB edition " + std::to_string(edition) + " message skipped", source);
            pos = off + std::max<std::size_t>(len1, 4);
            continue;
        }
        const auto total = static_cast<std::size_t>(be(hit + 8, 8));
        if (total < 16 + 4 || off + total > size) {
            diags.error("grib2.truncated", "GRIB2 message at byte " + std::to_string(off) + " is truncated", source);
            return;
        }
        if (std::memcmp(hit + total - 4, "7777", 4) != 0) {
            diags.error("grib2.corrupt", "GRIB2 message at byte " + std::to_string(off) + " has no end section",
                        source);
            pos = off + 4;
            continue;
        }
        fn(off, hit, total);
        pos = off + total;
    }
}

}  // namespace

bool LatLonGrid::periodic() const { return std::abs(ni * di - 360.0) < 1e-4; }

bool LatLonGrid::same_as(const LatLonGrid& o) const {
    auto close = [](double a, double b) { return std::abs(a - b) < 1e-6; };
    double dl = wrap360d(lon_west - o.lon_west);
    if (dl > 180) dl -= 360;
    return ni == o.ni && nj == o.nj && close(lat_south, o.lat_south) && std::abs(dl) < 1e-6 && close(di, o.di) &&
           close(dj, o.dj);
}

std::string parameter_name(int discipline, int category, int number) {
    if (discipline == 0) {
        if (category == 0 && number == 0) return "t";
        if (category == 1 && number == 0) return "q";
        if (category == 1 && number == 1) return "r";
        if (category == 2) {
            switch (number) {
                case 0: return "wdir";
                case 1: return "ws";
                case 2: return "u";
                case 3: return "v";
                case 8: return "w";   // vertical velocity (pressure), Pa/s
                case 9: return "wz";  // vertical velocity (geometric), m/s
                default: break;
            }
        }
        if (category == 3) {
            switch (number) {
                case 0: return "pres";
                case 1: return "prmsl";
                case 4: return "z";   // geopotential, m2/s2
                case 5: return "gh";  // geopotential height, gpm
                default: break;
            }
        }
    }
    return std::to_string(discipline) + "." + std::to_string(category) + "." + std::to_string(number);
}

std::vector<Field> decode(const std::uint8_t* data, std::size_t size, const ReadOptions& options, Diagnostics& diags,
                          const std::string& source) {
    std::vector<Field> fields;
    std::set<std::string> reported;  // one warning per unsupported template and file
    auto unsupported = [&](const std::string& why) {
        if (reported.insert(why).second) diags.warning("grib2.unsupported", why + "; such messages are skipped", source);
    };

    walk_messages(data, size, diags, source, [&](std::size_t off, const std::uint8_t* msg, std::size_t total) {
        Header h;
        h.discipline = msg[6];
        Span s1, s3, s4, s5;
        // The last bit-map defined in this message (bit per grid point, 1 =
        // present), kept for "previously defined" (254) until a grid of another
        // size replaces it.
        std::vector<std::uint8_t> bitmap;
        bool bitmap_defined = false;
        std::size_t bitmap_points = 0;
        bool have_bitmap = false;  // the current field's bit-map applies
        bool skip_field = false;   // the current field cannot be decoded (reported)
        auto declared_points = [&] { return s3.len >= 10 ? static_cast<std::size_t>(be(s3.p + 6, 4)) : 0; };
        std::size_t p = 16;
        while (p + 4 <= total - 4) {
            const auto len = static_cast<std::size_t>(be(msg + p, 4));
            if (len < 5 || p + len > total - 4) {
                diags.error("grib2.corrupt", "bad section length in the message at byte " + std::to_string(off), source);
                return;
            }
            const std::uint8_t num = msg[p + 4];
            const Span sec{msg + p, len};
            if (num == 1) {
                s1 = sec;
                if (len >= 19) {
                    h.centre = static_cast<int>(be(sec.p + 5, 2));
                    const int y = static_cast<int>(be(sec.p + 12, 2));
                    h.reference_time = days_from_civil(y, sec.p[14], sec.p[15]) * 86400 + sec.p[16] * 3600 +
                                       sec.p[17] * 60 + sec.p[18];
                }
            } else if (num == 3) {
                s3 = sec;
                if (bitmap_defined && declared_points() != bitmap_points) bitmap_defined = false;
            } else if (num == 4) {
                s4 = sec;
                have_bitmap = false;
                skip_field = false;
            } else if (num == 5) {
                s5 = sec;
            } else if (num == 6) {
                const int ind = len >= 6 ? sec.p[5] : 255;
                if (ind == 0) {
                    bitmap.assign(sec.p + 6, sec.p + len);
                    bitmap_defined = true;
                    bitmap_points = declared_points();
                    have_bitmap = true;
                } else if (ind == 255) {
                    have_bitmap = false;
                } else if (ind == 254) {  // the previous bit-map applies
                    if (bitmap_defined) {
                        have_bitmap = true;
                    } else {
                        diags.error("grib2.corrupt", "\"previously defined\" bit-map (254) with none defined before "
                                                     "it in the message at byte " + std::to_string(off),
                                    source);
                        skip_field = true;
                    }
                } else {  // predefined by the centre: the field cannot be placed on its grid
                    unsupported("predefined bit-map " + std::to_string(ind));
                    skip_field = true;
                }
            } else if (num == 7) {
                if (!s1 || !s3 || !s4 || !s5) {
                    diags.error("grib2.corrupt", "data section before its definitions at byte " + std::to_string(off),
                                source);
                    return;
                }
                std::string why;
                std::optional<GridParse> grid;
                if (!skip_field) grid = parse_grid(s3, why);
                if (skip_field) {
                    // reported at section 6
                } else if (!grid) {
                    unsupported(why);
                } else if (const auto prod = parse_product(s4, why); !prod) {
                    unsupported(why);
                } else {
                    Field f;
                    f.discipline = h.discipline;
                    f.category = prod->category;
                    f.number = prod->number;
                    f.name = parameter_name(f.discipline, f.category, f.number);
                    f.centre = h.centre;
                    f.reference_time = h.reference_time;
                    f.forecast_seconds = prod->forecast_seconds;
                    f.level_type = prod->level_type;
                    f.level = prod->level;
                    f.level_type2 = prod->level_type2;
                    f.level2 = prod->level2;
                    f.product_template = prod->tmpl;
                    f.packing_template = s5.len >= 11 ? static_cast<int>(be(s5.p + 9, 2)) : -1;
                    f.ensemble_member = prod->ensemble_member;
                    f.grid = grid->grid;
                    f.message_offset = off;
                    f.source = source;
                    const bool want_name =
                        options.names.empty() ||
                        std::find(options.names.begin(), options.names.end(), f.name) != options.names.end();
                    const bool want_level = options.level_types.empty() ||
                                            std::find(options.level_types.begin(), options.level_types.end(),
                                                      f.level_type) != options.level_types.end();
                    if (want_name && want_level) {
                        const std::size_t npts = f.grid.size();
                        const auto declared = static_cast<std::size_t>(be(s3.p + 6, 4));
                        const auto nvalues = static_cast<std::size_t>(be(s5.p + 5, 4));
                        std::vector<float> packed;
                        if (declared != npts) {
                            diags.error("grib2.corrupt", "grid declares " + std::to_string(declared) +
                                                             " points but Ni x Nj = " + std::to_string(npts), source);
                        } else if (have_bitmap && bitmap.size() < (npts + 7) / 8) {
                            diags.error("grib2.corrupt", f.name + " at byte " + std::to_string(off) + ": the bit-map has " +
                                                             std::to_string(bitmap.size() * 8) + " bits for " +
                                                             std::to_string(npts) + " grid points",
                                        source);
                        } else if (!unpack(s5, sec, nvalues, packed, why)) {
                            if (why.find("not supported") != std::string::npos) unsupported(why);
                            else diags.error("grib2.corrupt", f.name + " at byte " + std::to_string(off) + ": " + why, source);
                        } else {
                            std::vector<float> scan(npts, kMissing);
                            bool ok = true;
                            if (have_bitmap) {
                                std::size_t q = 0;
                                for (std::size_t n = 0; n < npts; ++n) {
                                    const bool present = (bitmap[n >> 3] & (0x80 >> (n & 7))) != 0;
                                    if (present) {
                                        if (q < packed.size()) scan[n] = packed[q];
                                        ++q;
                                    }
                                }
                                ok = q == packed.size();
                            } else {
                                ok = packed.size() == npts;
                                if (ok) scan = std::move(packed);
                            }
                            if (!ok) {
                                diags.error("grib2.corrupt", f.name + " at byte " + std::to_string(off) +
                                                                 ": the number of values does not match the grid and bit-map",
                                            source);
                            } else {
                                f.values = to_canonical(scan, *grid);
                                if (grid->closing_column) drop_closing_column(f);
                                fields.push_back(options.region ? crop(f, *options.region) : std::move(f));
                            }
                        }
                    }
                }
            }
            p += len;
        }
    });
    return fields;
}

std::optional<std::vector<Field>> read_file(const std::string& path, const ReadOptions& options, Diagnostics& diags) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        diags.error("grib2.io", "cannot open " + path, path);
        return std::nullopt;
    }
    std::vector<std::uint8_t> buf((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    auto fields = decode(buf.data(), buf.size(), options, diags, path);
    if (fields.empty()) {
        diags.error("grib2.empty", "no usable GRIB2 field in " + path, path);
        return std::nullopt;
    }
    return fields;
}

std::vector<MessageInfo> inventory(const std::uint8_t* data, std::size_t size, Diagnostics& diags) {
    std::vector<MessageInfo> out;
    walk_messages(data, size, diags, "", [&](std::size_t off, const std::uint8_t* msg, std::size_t total) {
        Header h;
        h.discipline = msg[6];
        MessageInfo cur;
        cur.offset = off;
        cur.length = total;
        std::size_t p = 16;
        while (p + 4 <= total - 4) {
            const auto len = static_cast<std::size_t>(be(msg + p, 4));
            if (len < 5 || p + len > total - 4) return;
            const std::uint8_t num = msg[p + 4];
            const std::uint8_t* s = msg + p;
            if (num == 1 && len >= 19) {
                h.reference_time = days_from_civil(static_cast<int>(be(s + 12, 2)), s[14], s[15]) * 86400 +
                                   s[16] * 3600 + s[17] * 60 + s[18];
            } else if (num == 3 && len >= 38) {
                cur.grid_template = static_cast<int>(be(s + 12, 2));
                cur.ni = static_cast<int>(be(s + 30, 4));
                cur.nj = static_cast<int>(be(s + 34, 4));
            } else if (num == 4 && len >= 34) {
                cur.product_template = static_cast<int>(be(s + 7, 2));
                cur.name = parameter_name(h.discipline, s[9], s[10]);
                const std::int64_t unit = time_unit_seconds(s[17]);
                cur.forecast_seconds = unit > 0 ? sm(s + 18, 4) * unit : 0;
                cur.level_type = s[22];
                cur.level = level_value(s + 23);
                cur.level_type2 = s[28];
            } else if (num == 5 && len >= 11) {
                cur.packing_template = static_cast<int>(be(s + 9, 2));
            } else if (num == 7) {
                cur.reference_time = h.reference_time;
                out.push_back(cur);
            }
            p += len;
        }
    });
    return out;
}

Field crop(const Field& field, const Box& box) {
    const LatLonGrid& g = field.grid;
    // Rows.
    int j0 = static_cast<int>(std::floor((box.lat_south - g.lat_south) / g.dj)) - 1;
    int j1 = static_cast<int>(std::ceil((box.lat_north - g.lat_south) / g.dj)) + 1;
    j0 = std::clamp(j0, 0, g.nj - 1);
    j1 = std::clamp(j1, 0, g.nj - 1);
    if (j1 <= j0) {
        if (j0 > 0) j0 = j1 - 1;
        else j1 = std::min(g.nj - 1, j0 + 1);
    }
    // Columns: offset (cells, eastward) of the box's west edge from column 0.
    double east = box.lon_east;
    while (east < box.lon_west) east += 360.0;
    const double width = east - box.lon_west;
    double x0 = wrap360d(box.lon_west - g.lon_west) / g.di;
    int i0 = 0, count = g.ni;
    if (g.periodic()) {
        const int c = static_cast<int>(std::ceil(width / g.di)) + 3;
        if (c < g.ni) {
            i0 = (static_cast<int>(std::floor(x0)) - 1 + g.ni) % g.ni;
            count = c;
        }
    } else {
        const double cells_around = 360.0 / g.di;
        if (x0 > (g.ni - 1) + 0.5 * (cells_around - (g.ni - 1))) x0 -= cells_around;  // west of the grid
        int a = static_cast<int>(std::floor(x0)) - 1;
        int b = static_cast<int>(std::ceil(x0 + width / g.di)) + 1;
        a = std::clamp(a, 0, g.ni - 1);
        b = std::clamp(b, 0, g.ni - 1);
        if (b <= a) {
            if (a > 0) a = b - 1;
            else b = std::min(g.ni - 1, a + 1);
        }
        i0 = a;
        count = b - a + 1;
    }
    Field out = field;
    out.grid.nj = j1 - j0 + 1;
    out.grid.ni = count;
    out.grid.lat_south = g.lat_south + j0 * g.dj;
    out.grid.lon_west = wrap360d(g.lon_west + i0 * g.di);
    out.values.assign(out.grid.size(), kMissing);
    for (int j = 0; j < out.grid.nj; ++j) {
        for (int i = 0; i < count; ++i) {
            const int src_i = g.periodic() ? (i0 + i) % g.ni : i0 + i;
            out.values[static_cast<std::size_t>(j) * static_cast<std::size_t>(count) + static_cast<std::size_t>(i)] =
                field.at(src_i, j0 + j);
        }
    }
    return out;
}

}  // namespace strangetide::grib2
