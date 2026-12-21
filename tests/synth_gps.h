/// @file synth_gps.h
/// @brief A made-up GPS L1 C/A recording for the tests that need signal to replay but no position.
///
/// synth::writeGps() writes a few satellites over white noise as complex int8 samples at zero IF, small enough to
/// make in a few seconds and keep in a temporary directory. Each satellite has its C/A code with code Doppler to
/// match its carrier Doppler, and random data bits that change on code epochs every 20 ms, so the receiver acquires
/// it, tracks it and finds its bit edges. The bits form no navigation message: no subframe passes parity, and no
/// position can be solved. LiveEngine drops a channel that decodes nothing verified for 25 s, so keep recordings for
/// a live run shorter than that.
///
/// Used by test_replay (the replay's pause and moves in LiveEngine) and test_gui (the player's controls). Header
/// only: every function is inline.

#pragma once

#include "core/CaCode.h"
#include "core/Constants.h"

#include <QFile>
#include <QString>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

namespace synth {

/// One satellite of a made-up recording.
struct Sat
{
    int prn = 1;                 ///< GPS PRN, 1 to 32
    double doppler = 0;          ///< Hz, carrier Doppler (the IF is 0); the code runs fast or slow to match
    double codeDelay = 0;        ///< chips: how far into its code period the code is at the first sample (0..1023)
    double cn0 = 47;             ///< dB-Hz
};

/// Sample rate of the recordings writeGps() makes, Hz: the least GPS works from.
constexpr double kFs = 2.0e6;

/// Returns a file name for a recording made by writeGps(), from which the receiver reads its sample rate, IF and
/// format (ReceiverSettings::parseFileName()): "<stem>-fs2-if0-int8iq.bin".
/// @param stem start of the name
inline QString gpsFileName(const QString& stem)
{
    return stem + QStringLiteral("-fs2-if0-int8iq.bin");
}

/// The satellites the tests use: four, apart in Doppler and code phase, all strong.
inline std::vector<Sat> defaultSats()
{
    return {{3, 1200.0, 100.25, 48.0}, {11, -2300.0, 511.5, 47.0}, {19, 3100.0, 873.0, 46.0}, {27, -700.0, 342.75, 47.0}};
}

/// Writes a made-up GPS recording: complex int8 samples at kFs with zero IF, the satellites over white noise.
///
/// The noise has a standard deviation of 20 counts in I and in Q, which gives a noise density of N0 = 2 x 20^2 / fs;
/// a satellite's amplitude follows from its C/N0. The same seed gives the same file.
/// @param path file to write; name it with gpsFileName()
/// @param seconds length of the recording
/// @param sats the satellites
/// @param seed seed of the noise and of the data bits
/// @return false if the file could not be written
inline bool writeGps(const QString& path, double seconds, const std::vector<Sat>& sats = defaultSats(), unsigned seed = 1)
{
    using gnss::kCaChipRate;
    using gnss::kCaCodeLength;
    constexpr double kSigma = 20.0;              // counts, per component
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return false;

    // What each satellite carries from one sample to the next
    struct State
    {
        std::vector<int8_t> code;                // one period of +1/-1 chips
        double amp = 0;                          // counts
        double chip = 0, chipStep = 0;           // code phase (chips) and its advance per sample
        double c = 1, s = 0, dc = 1, ds = 0;     // carrier as a unit vector, and its rotation per sample
        int periods = 0, bit = 1;                // code periods begun, and the data bit being sent
        std::mt19937 bits;                       // source of its data bits
    };
    std::vector<State> st(sats.size());
    for (size_t i = 0; i < sats.size(); ++i) {
        State& a = st[i];
        a.code = gnss::CaCode::chips(sats[i].prn);
        a.amp = std::sqrt(std::pow(10.0, sats[i].cn0 / 10.0) * 2.0 * kSigma * kSigma / kFs);
        a.chip = sats[i].codeDelay;
        // Code Doppler: the chip rate changes in proportion to the carrier's
        a.chipStep = kCaChipRate * (1.0 + sats[i].doppler / gnss::kL1Freq) / kFs;
        const double w = gnss::kTwoPi * sats[i].doppler / kFs;
        a.dc = std::cos(w);
        a.ds = std::sin(w);
        a.bits.seed(seed * 1000u + unsigned(sats[i].prn));
        a.bit = (a.bits() & 1u) ? 1 : -1;
    }

    std::mt19937 rng(seed);
    std::normal_distribution<float> noise(0.0f, float(kSigma));
    const qint64 total = qint64(seconds * kFs);
    const int block = 1 << 18;                   // samples made and written at a time
    std::vector<float> fi(block), fq(block);
    std::vector<int8_t> iq(size_t(block) * 2);
    for (qint64 done = 0; done < total;) {
        const int n = int(std::min<qint64>(block, total - done));
        for (int k = 0; k < n; ++k) {
            fi[size_t(k)] = noise(rng);
            fq[size_t(k)] = noise(rng);
        }
        for (State& a : st) {
            for (int k = 0; k < n; ++k) {
                const double v = a.amp * a.bit * a.code[size_t(a.chip)];
                fi[size_t(k)] += float(v * a.c);
                fq[size_t(k)] += float(v * a.s);
                // Next sample: turn the carrier, advance the code; a new data bit every 20 code periods
                const double c2 = a.c * a.dc - a.s * a.ds;
                a.s = a.s * a.dc + a.c * a.ds;
                a.c = c2;
                a.chip += a.chipStep;
                if (a.chip >= kCaCodeLength) {
                    a.chip -= kCaCodeLength;
                    if (++a.periods % 20 == 0) a.bit = (a.bits() & 1u) ? 1 : -1;
                }
            }
            // The rotation gains or loses a little length with every step: bring it back to 1
            const double len = std::hypot(a.c, a.s);
            a.c /= len;
            a.s /= len;
        }
        for (int k = 0; k < n; ++k) {
            iq[size_t(2 * k)] = int8_t(std::clamp(std::lround(fi[size_t(k)]), -127L, 127L));
            iq[size_t(2 * k + 1)] = int8_t(std::clamp(std::lround(fq[size_t(k)]), -127L, 127L));
        }
        if (out.write(reinterpret_cast<const char*>(iq.data()), qint64(n) * 2) != qint64(n) * 2) return false;
        done += n;
    }
    return true;
}

} // namespace synth
