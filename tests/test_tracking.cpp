/// @file test_tracking.cpp
/// @brief test_tracking: carrier tracking through an oscillator jump, and the names given to live recordings.
///
/// Checks that a GPS channel keeps its carrier through a jump of the receiver's oscillator, and that recordings made
/// in live mode are named so that they open again with the right IF.
///
/// A HackRF One against an N200 jumped by about 0.1 ppm every 15 to 40 s: every Doppler ramped by 120 to 200 Hz within
/// half a second. The PLL cannot follow that, and once the ramp is over the carrier is out of its reach. The tracking
/// loops (Tracking::trackChannel()) must notice the lost phase lock and pull the carrier in again with the FLL
/// (TrackingChannel::carrierPullIns counts that).
///
/// Tests:
/// - trackThroughJump() simulates 7 s of PRN 1 and tracks it with no jump, a +170 Hz and a -200 Hz ramp. Each must end
///   on the true carrier (within 5 Hz) with a mean phase lock indicator above 0.8 over the last second; with no jump
///   there must be no pull-in, with +170 Hz at least one.
/// - checkName() parses recording names, among them those LiveEngine gives its recordings (a negative IF written
///   "if_-"), with ReceiverSettings::parseFileName().
///
/// Running: `test_tracking`, with no arguments, inputs or environment variables (built with -DGNSS_BUILD_TESTS=ON and
/// run by CTest). It writes its own signal, about 70 MB, into a temporary directory that is removed afterwards.
/// Output: one "pass" or "FAIL" line per check, then "all passed" or "FAILED". Passing means every check passed:
/// the exit code is then 0, otherwise 1.

#include "core/CaCode.h"
#include "core/Constants.h"
#include "core/Settings.h"
#include "core/SignalSource.h"
#include "core/Tracking.h"

#include <QDir>
#include <QFile>
#include <QTemporaryDir>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <vector>

using namespace gnss;

namespace {

/// Number of checks that failed so far; main() returns 1 if it is not 0.
int failures = 0;

/// Prints the outcome of one check and counts a failure.
/// @param ok whether the check passed
/// @param what what was checked, printed after "pass" or "FAIL"
void check(bool ok, const char* what)
{
    std::printf("%s  %s\n", ok ? "pass" : "FAIL", what);
    failures += ok ? 0 : 1;
}

/// What one tracking run of trackThroughJump() ended with.
struct Result
{
    int pullIns = 0;         ///< times the channel lost phase lock and the FLL pulled the carrier in again
    double finalFreq = 0;    ///< Hz: carrier NCO frequency of the last code period (the Doppler, as the IF is 0)
    double lastPli = 0;      ///< mean phase lock indicator over the last second (1 = locked, about 0 = noise)
};

/// Simulates a GPS signal whose carrier jumps, tracks it from a slightly wrong frequency, and reports the outcome.
///
/// Tracks 7 s of PRN 1 at 45 dB-Hz with 50 bit/s data, 2.5 MS/s complex at IF 0. From 3 s on the carrier ramps by
/// 'jumpHz' within 0.4 s. The acquisition hands the tracker a frequency 15 Hz off.
///
/// The carrier starts at 1200 Hz (the Doppler, as the IF is 0). The code runs at the nominal chip rate, without code
/// Doppler. The samples are complex int16 written to a temporary file named like a recording
/// ("jump-fs2_5-if0-int16iq.bin"), which a SignalSource then reads as the tracker's input. Prints one line with the
/// outcome.
/// @param jumpHz size of the carrier ramp in Hz (0 for none; negative lowers the carrier)
/// @return the run's outcome; all zero if the file could not be written
Result trackThroughJump(double jumpHz)
{
    constexpr double fs = 2.5e6, f0 = 1200.0, seconds = 7.0, rampStart = 3.0, rampLen = 0.4;
    const auto code = CaCode::chips(1);
    // Fixed seed: every run makes the same noise and data
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(0.0, 1000.0);
    std::uniform_int_distribution<int> bit(0, 1);
    // Noise of 1000 counts per component gives N0 = 2 * 1000^2 / fs (counts^2/Hz); the carrier power amp^2 is
    // 10^4.5 times that, i.e. C/N0 = 45 dB-Hz
    const double amp = std::sqrt(std::pow(10.0, 4.5) * 2.0 * 1000.0 * 1000.0 / fs);

    QTemporaryDir dir;
    const QString path = QDir(dir.path()).filePath(QStringLiteral("jump-fs2_5-if0-int16iq.bin"));
    const qint64 n = qint64(fs * seconds);
    std::vector<int16_t> iq(size_t(n) * 2);
    double phase = 0;              // cycles
    int data = 1;
    for (qint64 k = 0; k < n; ++k) {
        const double t = double(k) / fs;
        if (k % 50000 == 0) data = bit(rng) ? 1 : -1;     // a new data bit every 20 ms
        // Carrier frequency: f0, then a linear ramp of jumpHz between rampStart and rampStart + rampLen
        const double f = f0 + jumpHz * std::clamp((t - rampStart) / rampLen, 0.0, 1.0);
        const double a = amp * data * code[size_t(qint64(std::floor(t * kCaChipRate)) % kCaCodeLength)];
        iq[size_t(2 * k)] = int16_t(std::lround(a * std::cos(kTwoPi * phase) + noise(rng)));
        iq[size_t(2 * k + 1)] = int16_t(std::lround(a * std::sin(kTwoPi * phase) + noise(rng)));
        // The phase is the integral of the frequency, kept within one cycle so the double keeps its precision
        phase += f / fs;
        phase -= std::floor(phase);
    }
    QFile out(path);
    if (!out.open(QIODevice::WriteOnly)) return {};
    out.write(reinterpret_cast<const char*>(iq.data()), qint64(iq.size()) * 2);
    out.close();

    // Tracks the whole file from sample 0, where the code starts (code phase 0), as after an acquisition
    ReceiverSettings s;
    s.samplingFreq = fs;
    s.ifFreq = 0;
    s.format = SampleFormat::Int16IQ;
    SignalSource src;
    src.open(path, s.format, 0, nullptr);
    AcqResult acq;
    acq.prn = 1;
    acq.fineFreq = f0 + 15.0;
    TrackingChannel ch;
    Tracking::trackChannel(src, s, acq, 0, ch, nullptr, nullptr);
    src.close();

    // One PLI value per 1 ms code period, so the last 1000 cover the last second
    Result r;
    r.pullIns = ch.carrierPullIns;
    r.finalFreq = ch.carrFreq.empty() ? 0.0 : ch.carrFreq.back();
    const int last = std::min<int>(1000, int(ch.pli.size()));
    for (int i = int(ch.pli.size()) - last; i < int(ch.pli.size()); ++i) r.lastPli += ch.pli[size_t(i)];
    r.lastPli /= std::max(1, last);
    std::printf("      jump %+.0f Hz: %d pull-in(s), final carrier %.1f Hz (true %.1f), phase lock %.2f over the last second\n",
                jumpHz, r.pullIns, r.finalFreq, f0 + jumpHz, r.lastPli);
    return r;
}

/// Returns whether @p a lies within @p tol of @p b (inclusive).
bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

/// Checks that ReceiverSettings::parseFileName() reads a recording name as expected.
///
/// Passes if the name parses and the sampling frequency and IF agree within 1 mHz and the format exactly; otherwise
/// also prints what was read.
/// @param name the file name
/// @param fs expected sampling frequency, Hz
/// @param fif expected IF, Hz (negative when the band lies below the centre)
/// @param fmt expected sample format
void checkName(const char* name, double fs, double fif, SampleFormat fmt)
{
    // fs and IF start at values no case expects, so one left unset fails
    double gotFs = 0, gotIf = 1e9;
    SampleFormat gotFmt = SampleFormat::Int8Real;
    const bool ok = ReceiverSettings::parseFileName(QString::fromLatin1(name), &gotFs, &gotIf, &gotFmt);
    const bool pass = ok && near(gotFs, fs, 1e-3) && near(gotIf, fif, 1e-3) && gotFmt == fmt;
    if (!pass) std::printf("      %s -> fs %.3f, IF %.3f, format %d\n", name, gotFs, gotIf, int(gotFmt));
    check(pass, name);
}

} // namespace

/// Runs the tracking and file-name tests (see the file header).
/// @return 0 if every check passed, otherwise 1
int main()
{
    // ---- The carrier starts at 1200 Hz; after the ramp it is 1200 + jump Hz
    std::printf("Carrier tracking through an oscillator jump\n");
    const Result steady = trackThroughJump(0.0);
    check(steady.pullIns == 0, "no jump: no second pull-in");
    check(near(steady.finalFreq, 1200.0, 5.0) && steady.lastPli > 0.8, "no jump: carrier held");
    const Result up = trackThroughJump(170.0);
    check(up.pullIns >= 1, "+170 Hz in 0.4 s: phase lock lost and the carrier pulled in again");
    check(near(up.finalFreq, 1370.0, 5.0) && up.lastPli > 0.8, "+170 Hz in 0.4 s: carrier found again");
    const Result down = trackThroughJump(-200.0);
    check(near(down.finalFreq, 1000.0, 5.0) && down.lastPli > 0.8, "-200 Hz in 0.4 s: carrier found again");

    // ---- Names in MHz with "_" or "." as the decimal point. The hackrf and usrp names are as LiveEngine writes them
    // (radio, date and time, fs and IF with six decimals, a negative IF as "if_-", int16iq).
    std::printf("Recording names\n");
    checkName("GPSdata-DiscreteComponents-fs38_192-if9_55.bin", 38.192e6, 9.55e6, SampleFormat::Int8Real);
    checkName("GPS_sim-fs5-if0-int8iq.bin", 5e6, 0, SampleFormat::Int8IQ);
    checkName("capture-fs4-if-0_25-int8iq.bin", 4e6, 0.25e6, SampleFormat::Int8IQ);      // "-" after "if" separates
    checkName("hackrf-20261105-102314-fs2_500000-if0_000000-int16iq.bin", 2.5e6, 0, SampleFormat::Int16IQ);
    checkName("hackrf-20261105-102314-fs2_500000-if_-0_250000-int16iq.bin", 2.5e6, -0.25e6, SampleFormat::Int16IQ);
    checkName("usrp-20261105-102314-fs5_000000-if0_300000-int16iq.bin", 5e6, 0.3e6, SampleFormat::Int16IQ);
    checkName("capture_fs=4_if=-1.5_int16iq.bin", 4e6, -1.5e6, SampleFormat::Int16IQ);

    std::printf("%s\n", failures ? "FAILED" : "all passed");
    return failures ? 1 : 0;
}
