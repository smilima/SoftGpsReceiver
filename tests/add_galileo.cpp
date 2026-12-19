/// @file add_galileo.cpp
/// @brief add_galileo: adds simulated Galileo E1 satellites to a GPS recording, to try the Galileo path on it.
///
/// Adds simulated Galileo E1 satellites to a GPS recording, so that the Galileo path can be tried on a file that has
/// none.
///
///     add_galileo <in.bin> <out.bin> [--sats N] [--cn0 dB-Hz] [--isb metres]
///
/// The receiver first solves the recording with GPS alone. Its position, and its clock as a function of sample index,
/// then decide when each simulated signal arrives, so the satellites agree with the GPS ones already in the file:
///
///   - a Walker 24/3/1 constellation of made-up satellites, with broadcast ephemerides that describe them exactly
///   - E1-B and E1-C with sine-phased BOC(1,1) subcarriers at equal power, and the CS25 secondary code on the pilot
///   - I/NAV pages (word types 0 to 6, FEC, interleaving and CRC). There are no almanac words: spare words take their
///     place
///   - the delays that the receiver removes again: Earth rotation, troposphere and, if the file has the data,
///     ionosphere
///
/// The recording's samples are multiplied by a whole number first. A signal is well below one count, so without that it
/// would vanish when rounded back to integers. The GPS signals are unchanged apart from the scale.
///
/// Options: `--sats N` the number of Galileo satellites, the highest in view (default 6); `--cn0 dB-Hz` their strength
/// at the zenith, falling by up to 6 dB towards the horizon (default 47); `--isb metres` how much longer the Galileo
/// pseudoranges are than GPS ones would be, i.e. the Galileo-GPS time offset (default 3 m). Other options are refused;
/// a last option without its value is ignored.
///
/// Input: an int8 real recording whose name gives its sampling frequency and IF (ReceiverSettings::parseFileName())
/// and on which the receiver finds a GPS fix. Output: a new file (not the input) of the same size and format; give it
/// a name with the same fs and IF parts so that it opens with the same settings. The noise level is measured around
/// the IF, so the C/N0 asked for is relative to the recording's own noise.
///
/// Built with -DGNSS_BUILD_TESTS=ON; not run by CTest. The output is written one second of samples per thread, on all
/// processors. Prints the receiver's solution, the satellites with their elevation, azimuth, C/N0 and amplitude, the
/// progress, and the number of clipped samples. Exit code: 0 when written; 1 if the recording cannot be opened, is not
/// int8 real, gives no GPS fix, or a file cannot be opened or written; 2 for a usage error (missing file names, an
/// unknown option, or the output named as the input).

#include "core/Constants.h"
#include "core/Ephemeris.h"
#include "core/GalileoCodes.h"
#include "core/GalileoNav.h"
#include "core/Geodesy.h"
#include "core/Receiver.h"
#include "core/SignalAnalysis.h"

#include <QCoreApplication>
#include <QFile>
#include <QFileInfo>
#include <QThread>
#include <QtConcurrent>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace gnss;

namespace {

constexpr double kHalfChipsPerSec = 2.0 * kCaChipRate;      ///< BOC(1,1): two subcarrier values per chip
constexpr int kHalfChipsPerCode = 2 * kE1CodeLength;        ///< half chips in one 4 ms E1 code period (8184)
constexpr double kOrbitRadius = 29600.0e3;                  ///< m, the semi-major axis of every simulated orbit
constexpr const char* kCs25 = "0011100000001010110110010";  ///< E1-C secondary code, logic 0 = +1

/// Returns 2 to the power @p e, for the scale factors of the I/NAV fields.
double p2(int e) { return std::ldexp(1.0, e); }
/// Rounds @p v to the nearest multiple of @p lsb, as a broadcast field with that resolution carries it.
double quant(double v, double lsb) { return std::round(v / lsb) * lsb; }

/// Wraps an angle into [-pi, pi).
/// @param a angle, radians
/// @return the same angle within [-pi, pi)
double wrapPi(double a)
{
    return a - kTwoPi * std::floor((a + kPi) / kTwoPi);
}

/// The receiver's clock from its GPS solution: true time as a function of sample index, smoothed by a polynomial
/// because single fixes carry metres of noise. Beyond the fixes it continues in a straight line.
///
/// The time is kept in two parts: nominal(), where a perfect sample clock would put sample k, and offset(), the true
/// time minus that, which is the polynomial: a degree 5 least-squares fit over the valid fixes, in the sample index
/// scaled to -1..1 across them.
class RxClock
{
public:
    /// Fits the clock to the valid fixes of a GPS solution.
    ///
    /// For every valid fix, the true time is NavSolution::gpsTime (the receiver time less the clock bias) and the
    /// sample is NavSolution::rxSample. The normal equations of the fit are solved by Gauss-Jordan elimination with
    /// partial pivoting.
    /// @param sols the solutions (from Receiver::runPvt()); invalid ones are skipped
    /// @param fs the sampling frequency, Hz
    /// @return RMS of the fit's residuals, in metres (seconds times the speed of light)
    /// @note Needs at least kTerms valid fixes at different samples: with one, the scale of the sample index is a
    ///       division by zero; with fewer than kTerms, the equations are singular.
    double fit(const std::vector<NavSolution>& sols, double fs)
    {
        fs_ = fs;
        std::vector<double> u, y;
        // Centre and half-width of the span of the fixes, in samples, to scale the index to -1..1
        double lo = 1e300, hi = -1e300;
        for (const NavSolution& s : sols)
            if (s.valid) { lo = std::min(lo, s.rxSample); hi = std::max(hi, s.rxSample); }
        mid_ = (lo + hi) / 2;
        half_ = (hi - lo) / 2;
        // y: true time minus nominal time, both relative to the first fix's (t0_), s
        for (const NavSolution& s : sols) {
            if (!s.valid) continue;
            if (y.empty()) t0_ = s.gpsTime - s.rxSample / fs_;
            u.push_back((s.rxSample - mid_) / half_);
            y.push_back(s.gpsTime - s.rxSample / fs_ - t0_);
        }
        // Normal equations [A^T A | A^T y] with A's columns 1, u, u^2 ... u^5
        double a[kTerms][kTerms + 1] = {};
        for (size_t n = 0; n < u.size(); ++n) {
            double pi[kTerms];
            pi[0] = 1;
            for (int i = 1; i < kTerms; ++i) pi[i] = pi[i - 1] * u[n];
            for (int i = 0; i < kTerms; ++i) {
                for (int j = 0; j < kTerms; ++j) a[i][j] += pi[i] * pi[j];
                a[i][kTerms] += pi[i] * y[n];
            }
        }
        // Gauss-Jordan: for each column, swap the largest pivot up and clear the column in every other row
        for (int i = 0; i < kTerms; ++i) {
            int p = i;
            for (int r = i + 1; r < kTerms; ++r)
                if (std::fabs(a[r][i]) > std::fabs(a[p][i])) p = r;
            std::swap_ranges(a[i], a[i] + kTerms + 1, a[p]);
            for (int r = 0; r < kTerms; ++r) {
                if (r == i) continue;
                const double f = a[r][i] / a[i][i];
                for (int c = i; c <= kTerms; ++c) a[r][c] -= f * a[i][c];
            }
        }
        for (int i = 0; i < kTerms; ++i) c_[i] = a[i][kTerms] / a[i][i];
        double e2 = 0;
        for (size_t n = 0; n < u.size(); ++n) e2 += std::pow(y[n] - value(u[n]), 2);
        return std::sqrt(e2 / double(u.size())) * kSpeedOfLight;
    }

    /// Time of week if the sample clock were perfect.
    /// @param k sample index in the file (may be fractional)
    /// @return t0 + k / fs, s of week
    double nominal(double k) const { return t0_ + k / fs_; }
    /// True time minus nominal(). Kept apart because a time of week in a double only resolves 9 mm, which is 5 % of a
    /// carrier cycle.
    /// @param k sample index in the file (may be fractional)
    /// @return the clock polynomial at k, s; beyond the fixes the straight line through the end value with the end
    ///         slope
    double offset(double k) const
    {
        const double u = (k - mid_) / half_;
        if (u > 1) return value(1) + slope(1) * (u - 1);
        if (u < -1) return value(-1) + slope(-1) * (u + 1);
        return value(u);
    }
    /// Returns the true (GPS) time of week at sample @p k: nominal() + offset().
    double trueTime(double k) const { return nominal(k) + offset(k); }

private:
    static constexpr int kTerms = 6;     ///< polynomial coefficients: degree 5

    /// Evaluates the polynomial at the scaled index @p u (Horner's scheme), s.
    double value(double u) const
    {
        double v = 0;
        for (int i = kTerms - 1; i >= 0; --i) v = v * u + c_[i];
        return v;
    }
    /// Evaluates the polynomial's derivative with respect to the scaled index at @p u, s per unit of u.
    double slope(double u) const
    {
        double v = 0;
        for (int i = kTerms - 1; i >= 1; --i) v = v * u + i * c_[i];
        return v;
    }

    /// fs_: sampling frequency, Hz. mid_: sample index at the centre of the fixes (u = 0). half_: half the span of the
    /// fixes, samples (u = +/-1 at its ends). t0_: nominal time of sample 0, the first fix's time less its sample / fs,
    /// s of week.
    ///@{
    double fs_ = 1, mid_ = 0, half_ = 1, t0_ = 0;
    ///@}
    double c_[kTerms] = {};        ///< polynomial coefficients of offset(), s, lowest power first
};

/// What the simulation needs to know about the recording and the receiver that made it, from its GPS solution.
struct Scene
{
    ///@{
    double fs = 0, ifFreq = 0;   ///< sampling frequency and IF of the recording, Hz
    ///@}
    double sign = 1;             ///< Doppler sign of the front end (-1 with high-side LO injection)
    double carrierDrift = 0;     ///< m/s by which the carrier's clock drift differs from the sample clock's
    Vec3 rx;                     ///< receiver position, ECEF m (the mean of the GPS fixes)
    Geodetic llh;                ///< the same as latitude, longitude (rad) and height (m)
    double isb = 0;              ///< m: Galileo pseudoranges are longer by this
    bool tropo = true;           ///< add the Saastamoinen troposphere delay, as the receiver removes it
    bool iono = false;           ///< add the Klobuchar ionosphere delay (only when the recording broadcast its terms)
    IonoUtc ionoUtc;             ///< the Klobuchar alpha and beta terms from the GPS message
    RxClock clock;               ///< true time of each sample
};

/// One simulated Galileo satellite: its orbit, level, codes and navigation symbols.
struct Satellite
{
    int svid = 0;                ///< 1 to 24
    Ephemeris eph;               ///< orbit and clock, exactly as broadcast
    ///@{
    double el = 0, az = 0;       ///< degrees, in the middle of the file
    ///@}
    double cn0 = 0;              ///< dB-Hz
    double amplitude = 0;        ///< of the carrier, in input counts
    /// E1-B and E1-C primary codes with the BOC(1,1) subcarrier: 8184 half chips of +/-1 each
    ///@{
    std::vector<int8_t> bocB, bocC;
    ///@}
    std::vector<int8_t> symbols; ///< +1/-1 from baseTime on (250 per second: one per 4 ms code period)
    double baseTime = 0;         ///< whole, even second
};

// ---- orbit ------------------------------------------------------------------------------------------------------

/// Makes the broadcast ephemeris of one satellite of the Walker 24/3/1 constellation.
///
/// Rounds to what the words can carry, so that the receiver computes the same orbit as the simulation (each value is
/// quantised to the scale factor of its I/NAV field, as makeWord() writes it). The orbit: semi-major axis kOrbitRadius,
/// inclination 56 degrees, a small eccentricity that varies between satellites, argument of perigee 20 + 13 * slot
/// degrees, and mean argument of latitude (M0 + omega) 45 * slot + 15 * plane degrees at toe (planes 15 degrees apart
/// in phase: the "1" of 24/3/1). The rates and harmonic corrections are small made-up values; the clock has an offset
/// of 0.11 to 0.55 ms and a drift of 2.4e-12 s/s, their signs varying with the SVID.
/// @param svid satellite number, 1 to 24
/// @param plane orbital plane, 0 to 2; the planes are 120 degrees apart
/// @param slot place in the plane, 0 to 7
/// @param toe reference time of ephemeris and clock, s of week
/// @param week week number to store (GST)
/// @param raan longitude of the ascending node of plane 0 at toe, rad
/// @return the ephemeris, with the satellite id kGalileoIdBase + svid and IODnav 40 + svid, marked complete
Ephemeris broadcastEphemeris(int svid, int plane, int slot, double toe, int week, double raan)
{
    // Angles are broadcast in semicircles: their scale factors are 2^-n times pi
    const double sc = kGpsPi;
    const double e = 0.0002 + 0.00002 * ((plane * 8 + slot) % 7);
    const double omega = wrapPi((20.0 + 13.0 * slot) * kPi / 180);
    const double u = (45.0 * slot + 15.0 * plane) * kPi / 180;
    Ephemeris g;
    g.prn = kGalileoIdBase + svid;
    g.weekNumber = week;
    g.toe = g.toc = toe;
    g.iode2 = g.iode3 = g.iodc = 40 + svid;
    g.uraIndex = 107;
    g.sqrtA = quant(std::sqrt(kOrbitRadius), p2(-19));
    g.e = quant(e, p2(-33));
    g.m0 = quant(wrapPi(u - omega), p2(-31) * sc);
    g.omega = quant(omega, p2(-31) * sc);
    g.i0 = quant(56.0 * kPi / 180, p2(-31) * sc);
    // Omega0 refers to the start of the week: the orbit computation subtracts OmegaEDot * toe from it, which this
    // adds back, so the node lies at raan + plane * 120 degrees of longitude at toe
    g.omega0 = quant(wrapPi(raan + plane * 120.0 * kPi / 180 + kOmegaEDot * toe), p2(-31) * sc);
    g.omegaDot = quant(-2.9e-9, p2(-43) * sc);
    g.idot = quant(1.2e-10, p2(-43) * sc);
    g.deltaN = quant(3.1e-9, p2(-43) * sc);
    g.cuc = quant(-2.1e-6, p2(-29));
    g.cus = quant(8.3e-6, p2(-29));
    g.crc = quant(151.0, p2(-5));
    g.crs = quant(-42.0, p2(-5));
    g.cic = quant(3.0e-8, p2(-29));
    g.cis = quant(-2.0e-8, p2(-29));
    g.af0 = quant((svid % 2 ? 1.0 : -1.0) * 1.1e-4 * (1 + svid % 5), p2(-34));
    g.af1 = quant((svid % 3 ? 1.0 : -1.0) * 2.4e-12, p2(-46));
    // The flags Ephemeris::complete() checks (named after the GPS subframes)
    g.sf1 = g.sf2 = g.sf3 = true;
    return g;
}

// ---- navigation message -----------------------------------------------------------------------------------------

/// One 128-bit I/NAV word, the data of one page (an even and an odd part).
struct Word
{
    std::array<uint8_t, 128> bits{};   ///< 0 or 1, first transmitted bit first (bit 0 is the top bit of the type)
    /// Writes @p v into bits start .. start + len - 1, most significant bit first. A negative value goes in as two's
    /// complement, which is how the signed I/NAV fields are coded.
    void put(int start, int len, qint64 v)
    {
        for (int i = 0; i < len; ++i) bits[size_t(start + i)] = uint8_t((v >> (len - 1 - i)) & 1);
    }
    /// Writes @p v in units of @p lsb (rounded to the nearest), as put(int, int, qint64) does.
    void put(int start, int len, double v, double lsb) { put(start, len, qint64(std::llround(v / lsb))); }
};

/// Fills an I/NAV word of a given type from an ephemeris.
///
/// Field positions are those of inav::decodeFields, with the scale factors of the Galileo OS SIS ICD: type 0 the
/// time (week and time of week), 1 to 4 the ephemeris and clock (IODnav in each), 5 the ionosphere term a_i0, week
/// and time of week, 6 the leap seconds and time of week. Fields not written stay 0.
/// @param type word type, 0 to 6 (another type gives a word with only its type set)
/// @param g the ephemeris; angles in radians, written in semicircles
/// @param week GST week number
/// @param tow GST time of week, s: that of the page, for the types that carry it
/// @return the word
Word makeWord(int type, const Ephemeris& g, int week, int tow)
{
    const double sc = kGpsPi;
    Word w;
    w.put(0, 6, qint64(type));
    switch (type) {
    case 0:
        // Time field 2 (binary 10): the week and time of week are valid
        w.put(6, 2, qint64(2));
        w.put(96, 12, qint64(week));
        w.put(108, 20, qint64(tow));
        break;
    case 1:
        // IODnav, toe (60 s units), M0, e, sqrt(A)
        w.put(6, 10, qint64(g.iode2));
        w.put(16, 14, qint64(std::llround(g.toe / 60)));
        w.put(30, 32, g.m0, p2(-31) * sc);
        w.put(62, 32, g.e, p2(-33));
        w.put(94, 32, g.sqrtA, p2(-19));
        break;
    case 2:
        // IODnav, Omega0, i0, omega, IDOT
        w.put(6, 10, qint64(g.iode2));
        w.put(16, 32, g.omega0, p2(-31) * sc);
        w.put(48, 32, g.i0, p2(-31) * sc);
        w.put(80, 32, g.omega, p2(-31) * sc);
        w.put(112, 14, g.idot, p2(-43) * sc);
        break;
    case 3:
        // IODnav, OmegaDot, delta n, the six harmonic corrections, SISA (here the URA index)
        w.put(6, 10, qint64(g.iode2));
        w.put(16, 24, g.omegaDot, p2(-43) * sc);
        w.put(40, 16, g.deltaN, p2(-43) * sc);
        w.put(56, 16, g.cuc, p2(-29));
        w.put(72, 16, g.cus, p2(-29));
        w.put(88, 16, g.crc, p2(-5));
        w.put(104, 16, g.crs, p2(-5));
        w.put(120, 8, qint64(g.uraIndex));
        break;
    case 4:
        // IODnav, SVID, Cic, Cis, toc (60 s units), af0, af1, af2
        w.put(6, 10, qint64(g.iode2));
        w.put(16, 6, qint64(svidOf(g.prn)));
        w.put(22, 16, g.cic, p2(-29));
        w.put(38, 16, g.cis, p2(-29));
        w.put(54, 14, qint64(std::llround(g.toc / 60)));
        w.put(68, 31, g.af0, p2(-34));
        w.put(99, 21, g.af1, p2(-46));
        w.put(120, 6, g.af2, p2(-59));
        break;
    case 5:
        // a_i0 (the other ionosphere terms, BGDs and health stay 0), week, time of week
        w.put(6, 11, 60.0, p2(-2));             // a_i0: NeQuick, which this receiver does not use
        w.put(73, 12, qint64(week));
        w.put(85, 20, qint64(tow));
        break;
    case 6:
        // GST-UTC conversion: only the leap seconds and the time of week are set
        w.put(62, 8, qint64(16));               // leap seconds
        w.put(105, 20, qint64(tow));
        break;
    }
    return w;
}

/// The word sent at a given even second of the 30 s subframe.
///
/// Follows the nominal I/NAV order for the word types simulated: 2, 4, 6 in the first three pages and 1, 3, 5 at
/// 20, 22 and 24 s; every other page carries a spare word (type 0) in place of the almanac and other words.
/// @param tow GST time of week of the page's start, s (even)
/// @return the word type
int wordType(int tow)
{
    switch (tow % 30) {
    case 0: return 2;
    case 2: return 4;
    case 4: return 6;
    case 20: return 1;
    case 22: return 3;
    case 24: return 5;
    default: return 0;
    }
}

/// Returns the parity of @p v: 1 if it has an odd number of bits set, else 0.
int parity(unsigned v)
{
    int p = 0;
    for (; v; v &= v - 1) p ^= 1;      // each step clears the lowest set bit
    return p;
}

/// Encodes one page part into the 250 symbols sent in one second.
///
/// A page part: 10 sync symbols, then the 120 bits coded at rate 1/2 and interleaved. The inverse of inav::viterbi and
/// inav::deinterleave.
/// @param bits the 120 bits of the part, 0 or 1; its last 6 (the tail) must be 0, which returns the encoder to the
///             zero state
/// @param symbols receives kInavPartSymbols (250) symbols of +/-1, logic 0 as +1
void encodePart(const uint8_t* bits, int8_t* symbols)
{
    // Synchronisation pattern 0101100000
    static const int sync[inav::kSyncSymbols] = {0, 1, 0, 1, 1, 0, 0, 0, 0, 0};
    for (int i = 0; i < inav::kSyncSymbols; ++i) symbols[i] = int8_t(1 - 2 * sync[i]);
    // Convolutional code, constraint length 7: the new bit enters at the top of a 7-bit register holding the six
    // before it. Generators G1 = 171 and G2 = 133 (octal); the G2 output is inverted.
    uint8_t coded[inav::kCodedSymbols];
    unsigned st = 0;
    for (int t = 0; t < inav::kPartBits; ++t) {
        const unsigned reg = (unsigned(bits[t]) << 6) | st;
        coded[2 * t] = uint8_t(parity(reg & 0171));
        coded[2 * t + 1] = uint8_t(parity(reg & 0133) ^ 1);
        st = reg >> 1;
    }
    // Block interleaver of 30 columns by 8 rows: the coded symbols fill it column by column, 8 to a column, and go out
    // row by row
    for (int r = 0; r < 8; ++r)
        for (int c = 0; c < 30; ++c)
            symbols[inav::kSyncSymbols + r * 30 + c] = int8_t(1 - 2 * coded[c * 8 + r]);
}

/// Encodes one word into a nominal I/NAV page: an even part and an odd part, 2 x 250 symbols over 2 s.
///
/// Even part: even/odd bit 0, page type 0, word bits 0 to 111, tail. Odd part: even/odd bit 1, page type 0, word bits
/// 112 to 127, then the fields not simulated (left 0), the CRC-24Q from bit 82, and the tail. The CRC covers the
/// first 114 bits of the even part and the first 82 of the odd part (196 bits).
/// @param w the word
/// @param symbols receives 2 * kInavPartSymbols symbols, the even part first
void encodePage(const Word& w, int8_t* symbols)
{
    uint8_t even[inav::kPartBits] = {}, odd[inav::kPartBits] = {};
    std::copy_n(w.bits.begin(), 112, even + 2);
    odd[0] = 1;
    std::copy_n(w.bits.begin() + 112, 16, odd + 2);
    uint8_t covered[196];
    std::copy_n(even, 114, covered);
    std::copy_n(odd, 82, covered + 114);
    const uint32_t crc = inav::crc24q(covered, 196);
    for (int i = 0; i < 24; ++i) odd[82 + i] = uint8_t((crc >> (23 - i)) & 1);
    encodePart(even, symbols);
    encodePart(odd, symbols + kInavPartSymbols);
}

// ---- signal -----------------------------------------------------------------------------------------------------

/// What one satellite's signal is doing at one sample of the file.
struct Emission
{
    double code;                 ///< time on the satellite's clock of what arrives at this sample, from baseTime (s)
    double cycles;               ///< carrier phase at IF (cycles)
};

/// Computes where one satellite's code and carrier are at a sample of the file.
///
/// The receiver's measurement equation run backwards: see buildObservations() and evaluate() in Pvt.cpp. The true
/// time of the sample comes from the clock fit. The light time tau is found by four fixed-point iterations: the
/// satellite's position at t - tau, rotated by the Earth's turn during the flight, the elevation, then the geometric
/// range plus troposphere, ionosphere (when enabled) and the Galileo-GPS offset. The code is the satellite clock's
/// reading at transmission; the carrier is the IF less the pseudorange in L1 wavelengths (with the front end's
/// Doppler sign).
/// @param sc the scene
/// @param sat the satellite
/// @param k sample index in the file (may be fractional)
/// @return the code time and carrier phase at sample k
Emission emission(const Scene& sc, const Satellite& sat, double k)
{
    const double t = sc.clock.trueTime(k);
    double tau = 0.08, satClock = 0, ionoDelay = 0;     // tau starts near a Galileo satellite's light time, s
    for (int i = 0; i < 4; ++i) {
        const SatState st = orbit::satState(sat.eph, t - tau);
        const Vec3 rot = geo::rotateEarth(st.pos, (st.pos - sc.rx).norm() / kSpeedOfLight);
        double az = 0, el = 0;
        geo::azimuthElevation(sc.rx, rot, &az, &el);
        const double tropo = sc.tropo ? geo::tropoSaastamoinen(sc.llh.lat, sc.llh.h, el) : 0.0;
        ionoDelay = sc.iono ? geo::ionoKlobuchar(sc.ionoUtc.alpha, sc.ionoUtc.beta, sc.llh.lat, sc.llh.lon, az, el, t - tau) : 0.0;
        satClock = st.clockBias;
        tau = ((rot - sc.rx).norm() + tropo + ionoDelay + sc.isb) / kSpeedOfLight;
    }
    // Carrier phase follows the pseudorange on the receiver's own clock, and the ionosphere advances it.
    // Pseudorange = c * (receiver clock reading - satellite clock reading) = c * (tau - satClock - clock offset); the
    // carrier sees the ionosphere with the opposite sign (-2 x the code's delay), and the carrier drift term gives the
    // carrier the clock drift that the GPS Doppler measured, where it differs from the sample clock's.
    const double range = kSpeedOfLight * (tau - satClock - sc.clock.offset(k)) - 2 * ionoDelay + sc.carrierDrift * k / sc.fs;
    return {t - sat.baseTime - tau + satClock, sc.ifFreq * k / sc.fs - sc.sign * range / kL1Wavelength};
}

/// Adds one satellite's signal to a block of samples.
///
/// Adds one satellite to out[0..n), which holds samples first to first + n - 1 of the file. The signal is real, at the
/// IF: (E1-B x data - E1-C x pilot secondary code) x amplitude / sqrt(2) x cos(carrier phase), each code with its
/// BOC(1,1) subcarrier. emission() is evaluated every millisecond; in between the code time and the carrier phase
/// advance linearly, the phase in a 32-bit fixed-point accumulator (2^32 = one cycle) whose top 12 bits index a cosine
/// table.
/// @param sc the scene
/// @param sat the satellite
/// @param first file index of out[0]
/// @param n number of samples
/// @param out the samples to add to, in input counts
/// @note Thread-safe for different blocks: it only reads @p sc and @p sat (the cosine table is built once, on first
///       use).
void addSatellite(const Scene& sc, const Satellite& sat, qint64 first, int n, float* out)
{
    // 4096 values at the centres of equal phase steps
    static const std::vector<float> cosine = [] {
        std::vector<float> c(4096);
        for (int i = 0; i < 4096; ++i) c[size_t(i)] = float(std::cos(kTwoPi * (i + 0.5) / 4096));
        return c;
    }();
    const float gain = float(sat.amplitude / std::sqrt(2.0));   // the two components share the power
    const int block = std::max(1, int(sc.fs / 1000));
    Emission a = emission(sc, sat, double(first));
    for (int at = 0; at < n; at += block) {
        const int len = std::min(block, n - at);
        const Emission b = emission(sc, sat, double(first + at + len));
        // Code position in half chips and its step per sample; carrier phase start and step in 2^-32 cycles. The
        // step's conversion through qint64 lets a negative step wrap correctly.
        const double h0 = a.code * kHalfChipsPerSec;
        const double dh = (b.code - a.code) * kHalfChipsPerSec / len;
        const double frac = a.cycles - std::floor(a.cycles);
        const uint32_t ph0 = uint32_t(frac * 4294967296.0);
        const uint32_t dph = uint32_t(qint64(std::llround((b.cycles - a.cycles) / len * 4294967296.0)));
        float* y = out + at;
        for (int i = 0; i < len; ++i) {
            // Half chip within the 4 ms code period, and the code period since baseTime: one I/NAV symbol each
            const qint64 h = qint64(std::floor(h0 + i * dh));
            const int chip = int(h % kHalfChipsPerCode);
            const qint64 epoch = h / kHalfChipsPerCode;
            const int data = sat.symbols[size_t(epoch)];
            // CS25 repeats every 25 code periods (100 ms); baseTime is an even second, so it stays aligned
            const int pilot = kCs25[epoch % 25] == '0' ? 1 : -1;
            const int v = sat.bocB[size_t(chip)] * data - sat.bocC[size_t(chip)] * pilot;
            y[i] += gain * float(v) * cosine[(ph0 + uint32_t(i) * dph) >> 20];
        }
        a = b;
    }
}

// ---- recording --------------------------------------------------------------------------------------------------

/// One piece of the file, processed by one thread: up to a second of int8 real samples (one byte each).
struct Chunk
{
    qint64 first = 0;            ///< index of the first sample in the file
    ///@{
    QByteArray in, out;          ///< the recording's samples, and the same with the satellites added
    ///@}
    qint64 clipped = 0;          ///< output samples that reached the int8 limits
};

/// Noise density of the recording around the IF (counts^2/Hz), which sets the signal levels.
///
/// Averages a Welch spectrum of the first second (8192-point segments) over +/-1.2 MHz around the IF, where the E1
/// signal's main lobes lie. The GPS signals are far below the noise, so this is the noise.
/// @param src the open recording
/// @param fs sampling frequency, Hz
/// @param fif IF, Hz
/// @return the mean density, counts^2/Hz; 0 if no bin lies in the range
double noiseDensity(const SignalSource& src, double fs, double fif)
{
    const Psd p = analysis::welchPsd(src, fs, 0, qint64(fs), 8192);
    double sum = 0;
    int n = 0;
    for (size_t i = 0; i < p.freq.size(); ++i)
        if (std::fabs(p.freq[i] - fif) < 1.2e6) { sum += std::pow(10.0, p.powerDb[i] / 10); ++n; }
    return n ? sum / n : 0;
}

/// Estimates the largest sample magnitude of an int8 recording.
///
/// Reads 4 MiB at each of 16 places spread over the file rather than the whole file, so a larger sample elsewhere is
/// possible (main() counts the samples that clip).
/// @param f the open file; left positioned at its start
/// @return the largest |sample| seen, in counts
int largestSample(QFile& f)
{
    int most = 0;
    for (int part = 0; part < 16; ++part) {
        f.seek(f.size() / 16 * part);
        const QByteArray b = f.read(1 << 22);
        for (char v : b) most = std::max(most, std::abs(int(static_cast<signed char>(v))));
    }
    f.seek(0);
    return most;
}

/// Prints the command line.
/// @return 2, the exit code for a usage error
int usage()
{
    std::printf("usage: add_galileo <in.bin> <out.bin> [--sats N] [--cn0 dB-Hz] [--isb metres]\n");
    return 2;
}

} // namespace

/// Writes the recording with Galileo satellites added (see the file header for the options and the method).
/// @param argc number of arguments
/// @param argv [1] the GPS recording, [2] the file to write, then option and value pairs
/// @return 0 when written; 1 if a file cannot be read or written or the recording gives no GPS fix; 2 for a usage
///         error
int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    const QStringList args = app.arguments();
    if (args.size() < 3) return usage();
    const QString inPath = args[1], outPath = args[2];
    int wanted = 6;
    double cn0Zenith = 47.0, isb = 3.0;
    // Options in pairs after the two file names
    for (int i = 3; i + 1 < args.size(); i += 2) {
        if (args[i] == "--sats") wanted = args[i + 1].toInt();
        else if (args[i] == "--cn0") cn0Zenith = args[i + 1].toDouble();
        else if (args[i] == "--isb") isb = args[i + 1].toDouble();
        else return usage();
    }
    if (QFileInfo(inPath).absoluteFilePath() == QFileInfo(outPath).absoluteFilePath()) {
        std::printf("The output must be a new file\n");
        return 2;
    }

    // ---- what the recording says about the receiver
    // The whole batch pipeline with the default settings and those from the file name, GPS only
    Receiver rx;
    QString err;
    if (!rx.openFile(inPath, &err)) {
        std::printf("%s\n", qPrintable(err));
        return 1;
    }
    if (rx.settings.format != SampleFormat::Int8Real) {
        std::printf("Only int8 real recordings are supported\n");
        return 1;
    }
    rx.settings.constellations = Constellations::GpsOnly;
    std::printf("Solving the recording with GPS...\n");
    std::fflush(stdout);
    if (!rx.runAll() || rx.pvt.nValid == 0) {
        std::printf("No GPS solution: %s\n", qPrintable(rx.pvt.error));
        return 1;
    }
    // The scene from the solution: position, Doppler sign, clocks, and the corrections the receiver applies (so that
    // it removes exactly what is added here)
    Scene sc;
    sc.fs = rx.settings.samplingFreq;
    sc.ifFreq = rx.settings.ifFreq;
    sc.sign = rx.pvt.dopplerSign;
    sc.carrierDrift = rx.pvt.meanDrift - rx.pvt.biasDrift;
    sc.rx = rx.pvt.meanPos;
    sc.llh = rx.pvt.meanLlh;
    sc.isb = isb;
    sc.tropo = rx.settings.useTropo;
    sc.iono = rx.settings.useIono && rx.gnav.ionoUtc.valid;
    sc.ionoUtc = rx.gnav.ionoUtc;
    const double clockRms = sc.clock.fit(rx.pvt.sols, sc.fs);
    // PvtOutput::weekNumber is the GPS week modulo 1024
    const int gstWeek = rx.pvt.weekNumber;                  // GST weeks count from the first GPS rollover
    // One byte per sample (int8 real), so the size is the number of samples
    const qint64 total = QFileInfo(inPath).size();
    const double midTime = sc.clock.trueTime(double(total) / 2);
    const double endTime = sc.clock.trueTime(double(total));
    // Ephemeris and clock reference: the 10-minute mark at or before the first sample
    const double toe = std::floor(sc.clock.trueTime(0) / 600) * 600;
    std::printf("Receiver at %.7f, %.7f, %.1f m; clock fit to %.2f m RMS; carrier drift differs by %.3f m/s\n",
                sc.llh.lat * 180 / kPi, sc.llh.lon * 180 / kPi, sc.llh.h, clockRms, sc.carrierDrift);

    // ---- the satellites in view: the highest, up to the number asked for
    // All 24 (SVIDs 1 to 24, plane 0's node at 40 degrees of longitude); those above 10 degrees in the middle of the
    // file are kept, highest first
    std::vector<Satellite> sats;
    for (int plane = 0, svid = 1; plane < 3; ++plane)
        for (int slot = 0; slot < 8; ++slot, ++svid) {
            Satellite s;
            s.svid = svid;
            s.eph = broadcastEphemeris(svid, plane, slot, toe, gstWeek, 40.0 * kPi / 180);
            const SatState st = orbit::satState(s.eph, midTime);
            double az = 0, el = 0;
            geo::azimuthElevation(sc.rx, st.pos, &az, &el);
            s.el = el * 180 / kPi;
            s.az = az * 180 / kPi;
            if (s.el > 10) sats.push_back(std::move(s));
        }
    std::sort(sats.begin(), sats.end(), [](const Satellite& a, const Satellite& b) { return a.el > b.el; });
    if (int(sats.size()) > wanted) sats.resize(size_t(wanted));
    if (sats.size() < 4) std::printf("Warning: only %d satellites in view\n", int(sats.size()));

    // ---- levels, codes and navigation symbols
    // The symbols start at an even second (a page boundary) at least 2 s before the first sample, as signals arrive
    // about 80 ms after they leave, and run on to 4 s after the last sample
    const double n0 = noiseDensity(rx.source, sc.fs, sc.ifFreq);
    const double base = 2 * std::floor((sc.clock.trueTime(0) - 2) / 2);
    const int pages = int((endTime + 4 - base) / 2);
    double peak = 0;                  // the largest the sum of all signals can reach, counts
    for (Satellite& s : sats) {
        // Weaker towards the horizon: 6 dB less at 0 degrees than at the zenith. A real carrier A cos() has the
        // power A^2 / 2 = C, with C = N0 * C/N0.
        s.cn0 = cn0Zenith - 6 * (1 - std::sin(s.el * kPi / 180));
        s.amplitude = std::sqrt(2 * n0 * std::pow(10.0, s.cn0 / 10));
        // B - C reaches 2, times amplitude / sqrt(2) (see addSatellite())
        peak += std::sqrt(2.0) * s.amplitude;
        s.bocB = GalileoCode::boc11(GalileoCode::e1b(s.svid));
        s.bocC = GalileoCode::boc11(GalileoCode::e1c(s.svid));
        s.baseTime = base;
        // One page (even and odd part, 500 symbols) per 2 s, its word chosen by the page's time of week
        s.symbols.resize(size_t(pages) * 2 * kInavPartSymbols);
        for (int p = 0; p < pages; ++p) {
            const int tow = int(base) + 2 * p;
            encodePage(makeWord(wordType(tow), s.eph, gstWeek, tow), s.symbols.data() + size_t(p) * 2 * kInavPartSymbols);
        }
    }

    QFile in(inPath), out(outPath);
    if (!in.open(QIODevice::ReadOnly) || !out.open(QIODevice::WriteOnly)) {
        std::printf("Cannot open the files: %s %s\n", qPrintable(in.errorString()), qPrintable(out.errorString()));
        return 1;
    }
    // The largest whole factor that keeps the largest sample plus all signals within 120 counts, short of the int8
    // limit of 127; at least 1
    const int scale = std::max(1, int(120.0 / (largestSample(in) + peak)));

    std::printf("Noise density %.2f dB re counts^2/Hz; samples multiplied by %d; GST week %d, ephemeris reference %.0f s\n",
                10 * std::log10(n0), scale, gstWeek, toe);
    std::printf("Satellite  elevation  azimuth  C/N0   amplitude (counts)\n");
    for (const Satellite& s : sats)
        std::printf("   E%02d      %5.1f     %5.1f   %4.1f   %.3f\n", s.svid, s.el, s.az, s.cn0, s.amplitude);
    std::printf("Galileo minus GPS time offset: %.2f m\n", isb);
    std::fflush(stdout);

    // ---- a second of samples at a time, on all processors
    // Each round reads one chunk per processor, processes them in parallel on the global thread pool and writes them
    // in order
    const qint64 chunkBytes = qint64(sc.fs);
    const int threads = std::max(1, QThread::idealThreadCount());
    std::vector<Chunk> batch(static_cast<size_t>(threads));
    qint64 done = 0, clipped = 0;
    // Adds every satellite to one chunk, then scales and rounds back to int8, counting what clips. The recording and
    // the satellites are scaled together, so the C/N0 stays as computed against the recording's noise.
    const auto work = [&](Chunk& c) {
        const int n = int(c.in.size());
        std::vector<float> sum(static_cast<size_t>(n), 0.f);
        for (const Satellite& s : sats) addSatellite(sc, s, c.first, n, sum.data());
        c.out.resize(n);
        c.clipped = 0;
        for (int i = 0; i < n; ++i) {
            const int v = int(std::lround(scale * (float(static_cast<signed char>(c.in[i])) + sum[size_t(i)])));
            c.clipped += v > 127 || v < -128 ? 1 : 0;
            c.out[i] = char(std::clamp(v, -128, 127));
        }
    };
    while (done < total) {
        // Fills as many chunks as the file still has, at most one per processor
        int used = 0;
        for (Chunk& c : batch) {
            c.first = done;
            c.in = in.read(chunkBytes);
            if (c.in.isEmpty()) break;
            done += c.in.size();
            ++used;
        }
        QtConcurrent::blockingMap(batch.begin(), batch.begin() + used, work);
        for (int i = 0; i < used; ++i) {
            if (out.write(batch[size_t(i)].out) != batch[size_t(i)].out.size()) {
                std::printf("Writing failed: %s\n", qPrintable(out.errorString()));
                return 1;
            }
            clipped += batch[size_t(i)].clipped;
        }
        std::printf("%.0f s of %.0f s\n", double(done) / sc.fs, double(total) / sc.fs);
        std::fflush(stdout);
    }
    out.close();
    std::printf("Wrote %s (%lld bytes), %lld samples clipped\n", qPrintable(outPath), (long long)total, (long long)clipped);
    return 0;
}
