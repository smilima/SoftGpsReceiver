/// @file GlonassNav.cpp
/// @brief GLONASS L1OF navigation message decoder and encoder: time marks, relative coding, Hamming check, strings.
///
/// Implements the glo namespace of GlonassNav.h. Decoding (decodeChannel()) runs in three steps:
/// 1. Time mark search: the 30-symbol mark is correlated against the 1 ms prompt at every ms, and the position
///    modulo 2 s with the largest total correlation is the time mark phase. This also gives the 10 ms symbol timing.
/// 2. Strings: after each mark come 85 bits as Manchester pairs of 10 ms symbols. The soft value of a bit is its
///    first symbol minus its second, the mark's sign resolves the polarity, and the relative coding is undone
///    (b = d xor previous d). Each string is checked with its 8 Hamming check bits.
/// 3. Timing and immediate data: tk of the first string 1 is the timing reference (seconds of the day in GLONASS
///    time), and the first string 4 that follows strings 1, 2 and 3 completes the state vector and clock.
///
/// The field positions (ICD bit numbers of the top bit, and lengths) are those of the immediate data strings 1 to 5
/// of the ICD Edition 5.1: string number m in b84..b81 of every string; tk, tb, Bn, gamma_n, tau_n, n, NT, NA, tau_c,
/// N4 as listed in decodeFields(); and for each axis the velocity (b64..b41, 2^-20 km/s), acceleration (b40..b36,
/// 2^-30 km/s^2) and position (b35..b9, 2^-11 km), signed as sign and magnitude.
#include "GlonassNav.h"
#include "Constants.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <vector>

namespace gnss {
namespace glo {

namespace {

constexpr int kMarkSymbols = 30;          ///< time mark length (symbols of 10 ms)
/// String period kStringMs (2 s), symbol length kSymbolMs (10 ms) and time mark length kMarkMs (300 ms), in ms.
///@{
constexpr int kStringMs = 2000, kSymbolMs = 10, kMarkMs = kMarkSymbols * kSymbolMs;
///@}
/// The time mark: a shortened pseudo-random sequence of 30 symbols, sent with '1' as -1 and '0' as +1.
constexpr char kMark[] = "111110001101110101000010010110";

/// Bytes hold b85 first, so bit 84 of the buffer is b1. One row per check sum of the ICD's Table 4.13 (section 4.7).
/// Row r (0..7) selects check bit b(r + 1) together with the data bits that check bit covers; a string passes when
/// every row has even parity. Row 7 is the overall check C-sigma: every bit, the check bits b1..b8 included
/// (setHamming() fills it last, after b1..b7).
constexpr uint8_t kMasks[8][11] = {
    {0x55, 0x55, 0x5A, 0xAA, 0xAA, 0xAA, 0xB5, 0x55, 0x6A, 0xD8, 0x08},
    {0x66, 0x66, 0x6C, 0xCC, 0xCC, 0xCC, 0xD9, 0x99, 0xB3, 0x68, 0x10},
    {0x87, 0x87, 0x8F, 0x0F, 0x0F, 0x0F, 0x1E, 0x1E, 0x3C, 0x70, 0x20},
    {0x07, 0xF8, 0x0F, 0xF0, 0x0F, 0xF0, 0x1F, 0xE0, 0x3F, 0x80, 0x40},
    {0xF8, 0x00, 0x0F, 0xFF, 0xF0, 0x00, 0x1F, 0xFF, 0xC0, 0x00, 0x80},
    {0x00, 0x00, 0x0F, 0xFF, 0xFF, 0xFF, 0xE0, 0x00, 0x00, 0x01, 0x00},
    {0xFF, 0xFF, 0xF0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00},
    {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8}};

/// Returns the parity of the bits of a string that a row of kMasks selects.
/// @param b the string
/// @param row mask row 0..7
/// @return 0 or 1
int maskParity(const StringBits& b, int row)
{
    // Mask bit i (MSB of byte 0 first) stands for ICD bit 85 - i
    int p = 0;
    for (int i = 0; i < kStringBits; ++i)
        if (kMasks[row][i / 8] & (0x80 >> (i % 8))) p ^= b[size_t(kStringBits - i)];
    return p;
}

/// Returns an unsigned field.
/// @param b the string
/// @param hi ICD number of the field's top bit
/// @param len field length (bits)
/// @return the bits hi down to hi - len + 1, MSB first
quint64 field(const StringBits& b, int hi, int len)
{
    quint64 v = 0;
    for (int i = 0; i < len; ++i) v = (v << 1) | b[size_t(hi - i)];
    return v;
}

/// Returns a signed field, sign and magnitude: bit hi is the sign (1 = negative), the len - 1 bits below it the
/// magnitude.
/// @param b the string
/// @param hi ICD number of the sign bit
/// @param len field length including the sign (bits)
/// @param lsb value of the least significant bit
/// @return the value in the units of lsb
double sfield(const StringBits& b, int hi, int len, double lsb)
{
    const double m = double(field(b, hi - 1, len - 1)) * lsb;
    return b[size_t(hi)] ? -m : m;
}

} // namespace

bool hammingOk(const StringBits& b)
{
    for (int r = 0; r < 8; ++r)
        if (maskParity(b, r)) return false;
    return true;
}

void setHamming(StringBits& b)
{
    // Clear b1..b8 first, so that each row's parity is that of its data bits alone; that parity is the check bit.
    // Row 7 comes last: it also covers b1..b7, so b8 makes the parity of the whole string even.
    for (int i = 1; i <= 8; ++i) b[size_t(i)] = 0;
    for (int r = 0; r < 8; ++r) b[size_t(r + 1)] = uint8_t(maskParity(b, r));
}

std::array<int8_t, kStringSymbols> modulate(const StringBits& b)
{
    std::array<int8_t, kStringSymbols> out{};
    int d = 0;
    for (int i = 0; i < kStringBits; ++i) {
        // Bit b(85 - i): coded d = previous d xor bit, sent as (+1, -1) for 0 and (-1, +1) for 1
        d ^= b[size_t(kStringBits - i)];                     // relative coding
        out[size_t(2 * i)] = int8_t(d ? -1 : 1);             // Manchester pair
        out[size_t(2 * i + 1)] = int8_t(d ? 1 : -1);
    }
    // The time mark follows the 170 data symbols
    for (int i = 0; i < kMarkSymbols; ++i) out[size_t(2 * kStringBits + i)] = int8_t(kMark[i] == '1' ? -1 : 1);
    return out;
}

void putField(StringBits& b, int hi, int len, quint64 value)
{
    for (int i = 0; i < len; ++i) b[size_t(hi - i)] = uint8_t((value >> (len - 1 - i)) & 1);
}

void putSigned(StringBits& b, int hi, int len, double value, double lsb)
{
    b[size_t(hi)] = value < 0 ? 1 : 0;
    putField(b, hi - 1, len - 1, quint64(std::llround(std::fabs(value) / lsb)));
}

std::array<StringBits, 5> encodeFrame(const GlonassEphemeris& e, int frameStart)
{
    // The ephemeris is in metres; the message counts in kilometres
    constexpr double km = 1000.0;
    std::array<StringBits, 5> s{};
    for (int i = 0; i < 5; ++i) putField(s[size_t(i)], 84, 4, quint64(i + 1));   // string number m, b84..b81
    // String 1: tk (hours b76..b72, minutes b71..b66, 30 s flag b65), then X velocity, acceleration and position
    const int h = frameStart / 3600, m = frameStart / 60 % 60;
    putField(s[0], 76, 5, quint64(h));
    putField(s[0], 71, 6, quint64(m));
    putField(s[0], 65, 1, quint64(frameStart % 60 / 30));
    putSigned(s[0], 64, 24, e.vel[0], km * std::ldexp(1.0, -20));    // b64..b41, 2^-20 km/s
    putSigned(s[0], 40, 5, e.acc[0], km * std::ldexp(1.0, -30));     // b40..b36, 2^-30 km/s^2
    putSigned(s[0], 35, 27, e.pos[0], km * std::ldexp(1.0, -11));    // b35..b9, 2^-11 km
    // String 2: Bn (b80..b78), tb (b76..b70, 15 min units), then Y
    putField(s[1], 80, 3, quint64(e.health));
    putField(s[1], 76, 7, quint64(std::llround(e.tb / 900.0)));
    putSigned(s[1], 64, 24, e.vel[1], km * std::ldexp(1.0, -20));
    putSigned(s[1], 40, 5, e.acc[1], km * std::ldexp(1.0, -30));
    putSigned(s[1], 35, 27, e.pos[1], km * std::ldexp(1.0, -11));
    // String 3: gamma_n (b79..b69, 2^-40), then Z
    putSigned(s[2], 79, 11, e.gammaN, std::ldexp(1.0, -40));
    putSigned(s[2], 64, 24, e.vel[2], km * std::ldexp(1.0, -20));
    putSigned(s[2], 40, 5, e.acc[2], km * std::ldexp(1.0, -30));
    putSigned(s[2], 35, 27, e.pos[2], km * std::ldexp(1.0, -11));
    // String 4: tau_n (b80..b59, 2^-30 s), slot n (b15..b11), day number NT (b26..b16)
    putSigned(s[3], 84 - 4, 22, e.tauN, std::ldexp(1.0, -30));
    putField(s[3], 15, 5, quint64(e.slot));
    putField(s[3], 26, 11, quint64(e.dayNumber));
    // String 5: day number NA (b80..b70), tau_c (b69..b38, 2^-27 s), four-year interval N4 (b36..b32)
    putField(s[4], 80, 11, quint64(e.dayNumber));
    putSigned(s[4], 69, 32, e.tauC, std::ldexp(1.0, -27));
    putField(s[4], 36, 5, quint64(e.fourYear));
    for (StringBits& b : s) setHamming(b);
    return s;
}

QString stringDescription(int number)
{
    switch (number) {
    case 1: return QStringLiteral("Frame time, X position, velocity and acceleration");
    case 2: return QStringLiteral("Health, reference time tb, Y position, velocity and acceleration");
    case 3: return QStringLiteral("Frequency offset, Z position, velocity and acceleration");
    case 4: return QStringLiteral("Satellite clock, slot and day number");
    case 5: return QStringLiteral("GLONASS time correction and four-year interval");
    default: return number >= 6 && number <= 15 ? QStringLiteral("Almanac or spare") : QStringLiteral("Unknown string number");
    }
}

std::vector<DecodedField> decodeFields(const GlonassString& s)
{
    // One field: name, ICD number of the top bit, length, sign and magnitude or not, LSB value, units
    struct Row { const char* name; int hi, len; bool isSigned; double lsb; const char* units; };
    const double km = 1000.0;
    const auto p2 = [](int e) { return std::ldexp(1.0, e); };
    std::vector<Row> rows{{"Idle (b85)", 85, 1, false, 1, ""}, {"String number m", 84, 4, false, 1, ""}};
    const auto add = [&](std::initializer_list<Row> r) { rows.insert(rows.end(), r); };
    // Velocity, acceleration and position of one axis: the same bits in strings 1, 2 and 3 (shown in m, m/s, m/s^2)
    const auto axis = [&](const char* v, const char* a, const char* x) {
        add({{v, 64, 24, true, km * p2(-20), "m/s"}, {a, 40, 5, true, km * p2(-30), "m/s^2"}, {x, 35, 27, true, km * p2(-11), "m"}});
    };
    switch (s.number) {
    case 1:
        add({{"P1", 78, 2, false, 1, ""}, {"tk hours", 76, 5, false, 1, "h"}, {"tk minutes", 71, 6, false, 1, "min"},
             {"tk half minute", 65, 1, false, 30, "s"}});
        axis("X velocity", "X acceleration", "X position");
        break;
    case 2:
        add({{"Bn health", 80, 3, false, 1, ""}, {"P2", 77, 1, false, 1, ""}, {"tb", 76, 7, false, 900, "s"}});
        axis("Y velocity", "Y acceleration", "Y position");
        break;
    case 3:
        add({{"P3", 80, 1, false, 1, ""}, {"gamma n", 79, 11, true, p2(-40), ""}, {"p", 67, 2, false, 1, ""}, {"ln", 65, 1, false, 1, ""}});
        axis("Z velocity", "Z acceleration", "Z position");
        break;
    case 4:
        add({{"tau n", 80, 22, true, p2(-30), "s"}, {"En age", 57, 5, false, 1, "days"}, {"P4", 34, 1, false, 1, ""}, {"Ft accuracy", 33, 4, false, 1, ""},
             {"Nt day", 26, 11, false, 1, "days"}, {"n slot", 15, 5, false, 1, ""}, {"M type", 10, 2, false, 1, ""}});
        break;
    case 5:
        add({{"Na day", 80, 11, false, 1, "days"}, {"tau c", 69, 32, true, p2(-27), "s"}, {"N4 interval", 36, 5, false, 1, ""},
             {"tau GPS", 31, 22, true, p2(-30), "s"}, {"ln", 9, 1, false, 1, ""}});
        break;
    default: break;
    }
    rows.push_back({"Hamming check", 8, 8, false, 1, ""});

    StringBits b{};
    std::copy(s.bits.begin(), s.bits.end(), b.begin());
    std::vector<DecodedField> out;
    for (const Row& r : rows) {
        DecodedField d;
        d.def.key = QLatin1String(r.name);
        d.def.name = QLatin1String(r.name);
        d.def.s1 = r.hi;
        d.def.l1 = r.len;
        d.def.isSigned = r.isSigned;
        d.def.scale = r.lsb;
        d.def.units = QLatin1String(r.units);
        d.def.kind = r.hi == 8 ? FieldKind::Parity : FieldKind::Number;
        for (int i = 0; i < r.len; ++i) d.bitString += QLatin1Char(b[size_t(r.hi - i)] ? '1' : '0');
        // Signed fields are sign and magnitude; rawSigned is the value in LSBs, with its sign
        d.raw = field(b, r.hi, r.len);
        d.value = r.isSigned ? sfield(b, r.hi, r.len, r.lsb) : double(d.raw) * r.lsb;
        d.rawSigned = r.isSigned ? qint64(std::llround(d.value / r.lsb)) : qint64(d.raw);
        d.valueText = QString::number(d.value, 'g', 12);
        // Interpretations: the check result, the string's content, and the health flag (top bit of Bn)
        if (r.hi == 8) d.interpretation = s.hammingOk ? QStringLiteral("OK") : QStringLiteral("FAIL");
        else if (r.hi == 84) d.interpretation = stringDescription(s.number);
        else if (r.hi == 80 && s.number == 2) d.interpretation = (d.raw & 4) ? QStringLiteral("Unhealthy") : QStringLiteral("Healthy");
        out.push_back(d);
    }
    return out;
}

NavChannel decodeChannel(const TrackingChannel& trk, const ReceiverSettings&)
{
    NavChannel nc;
    nc.channel = trk.channel;
    nc.prn = trk.prn;
    nc.eph.prn = trk.prn;
    nc.epochSec = 1e-3;                                      // one tracking index = one 1 ms code period
    const int n = trk.numMs;
    // At least two strings and a time mark
    if (!trk.valid || n < 2 * kStringMs + kMarkMs) {
        nc.status = QStringLiteral("Too little tracking data");
        return nc;
    }

    // ---- time mark: correlate at every ms, as nothing else gives the 10 ms symbol timing
    // Prefix sums of the prompt give the sum of any 10 ms symbol in constant time
    std::vector<double> sum(size_t(n) + 1, 0.0);
    for (int i = 0; i < n; ++i) sum[size_t(i + 1)] = sum[size_t(i)] + trk.IP[size_t(i)];
    const auto symbol = [&](int ms) { return sum[size_t(ms + kSymbolMs)] - sum[size_t(ms)]; };
    std::vector<double> score(kStringMs, 0.0);
    std::vector<double> corr(size_t(n), 0.0);
    // Mean |prompt| (not used further)
    double mean = 0;
    for (int i = 0; i < n; ++i) mean += std::fabs(trk.IP[size_t(i)]);
    mean = std::max(1e-9, mean / n);
    // The mark correlation at every ms m (its sign gives the polarity); the magnitudes add up per position modulo
    // 2 s, as a mark comes every string
    for (int m = 0; m + kMarkMs <= n; ++m) {
        double c = 0;
        for (int i = 0; i < kMarkSymbols; ++i) c += (kMark[i] == '1' ? -1 : 1) * symbol(m + i * kSymbolMs);
        corr[size_t(m)] = c;
        score[size_t(m % kStringMs)] += std::fabs(c);
    }
    // The best position is the mark phase; there is no threshold, so synchronisation always "succeeds" and the
    // Hamming check decides what is usable
    const int phase = int(std::max_element(score.begin(), score.end()) - score.begin());
    nc.bitOffset = phase;
    nc.bitSyncOk = true;
    nc.bitSyncStartMs = phase;
    nc.firstBitMs = phase;

    // ---- strings
    // m is the start of a time mark; the next string's data starts right after it. The loop stops when the 170 data
    // symbols (plus 10 ms) no longer fit in the data.
    std::map<int, std::array<const StringBits*, 5>> frames;
    std::vector<StringBits> strings;
    std::vector<int> starts;
    strings.reserve(size_t(n / kStringMs + 1));
    for (int m = phase; m + kMarkMs + 2 * kStringBits * kSymbolMs <= n - kSymbolMs; m += kStringMs) {
        const int start = m + kMarkMs;
        const bool inverted = corr[size_t(m)] < 0;
        int previous = 0;
        StringBits b{};
        for (int i = 0; i < kStringBits; ++i) {
            // Soft bit: first symbol minus second symbol of the Manchester pair (negative for a coded 1); the mark's
            // polarity corrects the sign, then b = d xor previous d undoes the relative coding (from 0 at b85)
            const double soft = symbol(start + 2 * i * kSymbolMs) - symbol(start + (2 * i + 1) * kSymbolMs);
            nc.softBits.push_back(float(soft));
            const int d = (soft < 0) != inverted ? 1 : 0;
            b[size_t(kStringBits - i)] = uint8_t(d ^ previous);
            previous = d;
        }
        // Every string is listed; only those passing the Hamming check are used and count as verified
        ++nc.parityTotalWords;
        GlonassString gs;
        gs.startMs = start;
        gs.number = int(field(b, 84, 4));
        gs.hammingOk = hammingOk(b);
        gs.inverted = inverted;
        gs.bits = b;
        nc.gloStrings.push_back(gs);
        if (!gs.hammingOk) continue;
        ++nc.parityOkWords;
        nc.verifiedMs.push_back(start);
        strings.push_back(b);
        starts.push_back(start);
    }

    // ---- time and ephemeris: a frame starts at the tk of its string 1
    // latest[k]: the latest string k (1..5) seen so far that passed the check
    std::array<const StringBits*, 6> latest{};
    for (size_t i = 0; i < strings.size(); ++i) {
        const StringBits& b = strings[i];
        const int k = int(field(b, 84, 4));
        if (k < 1 || k > 15) continue;
        if (k == 1) {
            // tk = hours (b76..b72) x 3600 + minutes (b71..b66) x 60 + 30 s flag (b65) x 30, seconds of the day.
            // The first string 1 is the timing reference: tk is the time at the start of its data.
            const int tk = int(field(b, 76, 5)) * 3600 + int(field(b, 71, 6)) * 60 + int(field(b, 65, 1)) * 30;
            if (!nc.timingValid) {
                nc.timingValid = true;
                nc.refMs = starts[i];
                nc.refTow = tk;
            }
        }
        if (k <= 5) latest[size_t(k)] = &b;
        // The immediate data is taken once, at the first string 4 with strings 1, 2 and 3 before it (the latest of
        // each, which normally belong to the same frame)
        if (k != 4 || nc.glo.valid || !latest[1] || !latest[2] || !latest[3]) continue;
        const StringBits& s1 = *latest[1];
        const StringBits& s2 = *latest[2];
        const StringBits& s3 = *latest[3];
        const StringBits& s4 = b;
        constexpr double km = 1000.0;
        GlonassEphemeris& e = nc.glo;
        // X, Y and Z from strings 1, 2 and 3: velocity (2^-20 km/s), acceleration (2^-30 km/s^2), position (2^-11 km)
        for (int a = 0; a < 3; ++a) {
            const StringBits& s = a == 0 ? s1 : a == 1 ? s2 : s3;
            e.vel[a] = sfield(s, 64, 24, km * std::ldexp(1.0, -20));
            e.acc[a] = sfield(s, 40, 5, km * std::ldexp(1.0, -30));
            e.pos[a] = sfield(s, 35, 27, km * std::ldexp(1.0, -11));
        }
        e.health = int(field(s2, 80, 3));                        // string 2: Bn, b80..b78
        e.tb = double(field(s2, 76, 7)) * 900.0;                 // string 2: tb, b76..b70, 15 min
        e.gammaN = sfield(s3, 79, 11, std::ldexp(1.0, -40));     // string 3: gamma_n, b79..b69, 2^-40
        e.tauN = sfield(s4, 80, 22, std::ldexp(1.0, -30));       // string 4: tau_n, b80..b59, 2^-30 s
        e.slot = int(field(s4, 15, 5));                          // string 4: n, b15..b11
        e.dayNumber = int(field(s4, 26, 11));                    // string 4: NT, b26..b16
        e.channel = glonassChannel(trk.prn);
        e.valid = true;
        // The shared Ephemeris only records completeness and the health flag (top bit of Bn)
        nc.eph.sf1 = nc.eph.sf2 = nc.eph.sf3 = true;
        nc.eph.svHealth = e.health >> 2;
    }
    // String 5 (the latest one): tau_c (b69..b38, 2^-27 s) and the four-year interval N4 (b36..b32)
    if (latest[5]) {
        nc.glo.tauC = sfield(*latest[5], 69, 32, std::ldexp(1.0, -27));
        nc.glo.fourYear = int(field(*latest[5], 36, 5));
    }
    // The time of every string, passing the check or not, from the timing reference
    if (nc.timingValid)
        for (GlonassString& gs : nc.gloStrings) gs.time = nc.txTimeAtMs(gs.startMs);
    nc.status = nc.glo.valid ? QStringLiteral("Ephemeris complete")
                             : QStringLiteral("Ephemeris incomplete (%1 of %2 strings passed the Hamming check)")
                                   .arg(nc.parityOkWords).arg(nc.parityTotalWords);
    return nc;
}

} // namespace glo
} // namespace gnss
