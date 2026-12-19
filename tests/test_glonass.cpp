/// @file test_glonass.cpp
/// @brief test_glonass: the GLONASS L1OF chain (code, ids, band splitter, orbit, message, acquisition and tracking).
///
/// Checks the GLONASS code and the satellite id scheme, and the GLONASS parts of the receiver from simulated input:
/// - testSplitter(): the BandSplitter that SmInput uses passes the GPS/Galileo or the GLONASS band of the SM200's
///   50 MS/s stream and rejects the other band and the image left by decimation;
/// - testOrbit(): orbit::glonassState() integrates forward and back to the start, and orbit::glonassTime() applies
///   tauN and gammaN as the ICD says;
/// - testMessage(): strings pass and fail the Hamming check as they should, and glo::decodeChannel() decodes three
///   minutes of noisy, inverted prompt output into the ephemeris and the time of a frame;
/// - testSearchAndTrack(): a simulated satellite on channel +2 is acquired on the right channel and Doppler, with no
///   false channel, and tracked in phase lock;
/// - main(): the 511-chip code is a maximal-length sequence, satellite ids, channel numbers, frequencies and names.
///
/// Running: `test_glonass`, with no arguments, inputs or environment variables (built with -DGNSS_BUILD_TESTS=ON and
/// run by CTest). testSearchAndTrack() writes a 320 MB signal file into a temporary directory, removed afterwards.
/// Output: one "ok" or "FAILED" line per check, with some measured values, then the number of failures. Passing
/// means no failure: the exit code is then 0, otherwise 1.

#include "core/Acquisition.h"
#include "core/BandSplitter.h"
#include "core/Constants.h"
#include "core/Ephemeris.h"
#include "core/GlonassCode.h"
#include "core/GlonassNav.h"
#include "core/Settings.h"
#include "core/SignalSource.h"
#include "core/Tracking.h"

#include <QDir>
#include <QFile>
#include <QTemporaryDir>
#include <cmath>
#include <random>
#include <vector>

#include <cstdio>

using namespace gnss;

/// Number of checks that failed so far; main() returns 1 if it is not 0.
static int failures = 0;

/// Prints the outcome of one check and counts a failure.
/// @param ok whether the check passed
/// @param what what was checked, printed after "ok" or "FAILED"
static void check(bool ok, const char* what)
{
    std::printf("%s  %s\n", ok ? "ok    " : "FAILED", what);
    failures += ok ? 0 : 1;
}

/// Acquires and tracks a simulated GLONASS satellite.
///
/// 4 s of one satellite on channel +2 with 50 Hz data, at 48 dB-Hz in white noise. The file is complex int16 at
/// 20 MS/s with IF 0 at channel 0 (1602 MHz), as a GLONASS-only recording is: the satellite's carrier sits at
/// 2 * 562.5 kHz plus a Doppler of 1730 Hz, its code is 123.4 chips late and runs at the rate the Doppler gives it.
/// The search over every channel must find this one only, within 15 Hz of the Doppler; tracking it to the end of
/// the file must end within 5 Hz of the Doppler with a phase lock indicator above 0.7.
static void testSearchAndTrack()
{
    QTemporaryDir dir;
    const QString path = QDir(dir.path()).filePath(QStringLiteral("t-fs20-if0-int16iq.bin"));
    // Hz, Hz, counts per component, chips
    const double fs = 20e6, doppler = 1730, sigma = 300, delayChips = 123.4;
    // complex noise power 2 sigma^2 over fs gives N0; carrier power is amp^2
    const double amp = std::sqrt(std::pow(10.0, 4.8) * 2 * sigma * sigma / fs);
    const auto c = GlonassCode::chips();
    std::mt19937 gen(1);
    std::normal_distribution<float> noise(0.0f, float(sigma));
    QFile f(path);
    f.open(QIODevice::WriteOnly);
    std::vector<qint16> buf(2000000);
    const double carrier = 2 * kGlonassL1Step + doppler;
    // Code Doppler: the chip rate scales with the carrier's Doppler, relative to the channel's own frequency
    const double chipRate = kGlonassChipRate * (1 + doppler / glonassFreq(2));
    // Written in blocks of a million complex samples (50 ms)
    for (qint64 k = 0, n = qint64(4 * fs); k < n;) {
        const int block = int(std::min<qint64>(n - k, 1000000));
        for (int i = 0; i < block; ++i, ++k) {
            // Chip position of the delayed code; a whole code length is added so it stays positive at the start
            const double t = k / fs, chip = chipRate * t + kGlonassCodeLength - delayChips;
            // 20 ms data bits in a fixed pattern: bit n is -1 when n is a multiple of 3, else +1
            const int bit = (int(t * 50) * 7 % 3) ? 1 : -1;
            const double a = amp * bit * c[size_t(qint64(chip) % kGlonassCodeLength)];
            const double p = kTwoPi * carrier * t;
            buf[size_t(2 * i)] = qint16(std::lround(a * std::cos(p) + noise(gen)));
            buf[size_t(2 * i + 1)] = qint16(std::lround(a * std::sin(p) + noise(gen)));
        }
        f.write(reinterpret_cast<const char*>(buf.data()), block * 4);
    }
    f.close();

    ReceiverSettings s;
    s.samplingFreq = fs;
    s.ifFreq = 0;
    s.format = SampleFormat::Int16IQ;
    s.constellations = Constellations::GlonassOnly;
    SignalSource src;
    QString err;
    check(src.open(path, s.format, 0, &err), "opened the test signal");
    // GLONASS only: the search covers every frequency channel; only channel +2 carries a signal
    const AcquisitionOutput out = Acquisition::run(src, s, nullptr, nullptr);
    // A search cancelled before it starts reports "Cancelled" and no results, as the GPS and Galileo searches do
    const std::atomic<bool> cancelled{true};
    const AcquisitionOutput stopped = Acquisition::run(src, s, &cancelled, nullptr);
    check(stopped.error == QLatin1String("Cancelled") && stopped.results.empty(), "a cancelled search says so");
    const AcqResult* hit = nullptr;
    int count = 0;
    for (const AcqResult& r : out.results)
        if (r.acquired) { ++count; if (r.prn == glonassId(2)) hit = &r; }
    std::printf("acquired %d channel(s)\n", count);
    check(hit != nullptr, "found channel +2");
    check(count == 1, "no false channels");
    if (!hit) return;
    std::printf("Doppler %.1f Hz\n", hit->doppler);
    check(std::fabs(hit->doppler - doppler) < 15, "fine Doppler within 15 Hz");
    // Tracks complex samples from the code start found, one code period per step, to the end of the file. The NCO
    // frequency includes the channel's IF, which is taken off to give the Doppler.
    TrackingChannel ch;
    ChannelTracker tr(s, *hit, hit->codePhase, true, ch);
    while (tr.step(src, src.numSamples())) {}
    const double finalDoppler = ch.carrFreq.back() - s.glonassIf(2);
    std::printf("%d ms tracked, C/N0 %.1f, Doppler %.1f, PLI %.2f\n", int(ch.carrFreq.size()), ch.cn0.back(), finalDoppler, ch.pli.back());
    check(std::fabs(finalDoppler - doppler) < 5 && ch.pli.back() > 0.7, "tracking holds phase lock on the right frequency");
}

/// Tests the GLONASS navigation message: the Hamming check, and decoding a channel's prompt output.
///
/// Three minutes of prompt correlator output carrying frames, with noise, a cycle slip's polarity and an offset start.
/// First, string 1 of an encoded frame must pass the Hamming check and fail it with any one of bits b1 to b84 inverted,
/// and 200 random strings encoded by setHamming() must meet the check sums of the ICD's Table 4.13, written out
/// independently of the decoder's masks (C-sigma covers all 85 bits, b1..b8 included). Then six 30 s frames are
/// modulated into one prompt value per millisecond, as tracking would give them: strings 1 to 5 carry the ephemeris
/// below, strings 6 to 15 only their number and check bits. The values are inverted (as after a half-cycle slip), have
/// unit Gaussian noise added to an amplitude of 1.5, and start 1234 ms into the first frame. glo::decodeChannel() must
/// pass all strings but one at most (of more than 80), decode the ephemeris to within the message's resolution
/// (positions to 0.3 m, as the step is 2^-11 km, about 0.49 m), and time the frame that starts 30 s in (39630 s of the
/// day) at the right millisecond.
static void testMessage()
{
    // An ephemeris with values that exercise signs and fractions. Units: m, m/s, m/s^2, s of the day (tb is
    // 44 x 15 min = 11:00), s for tauN; gammaN is 3 steps of 2^-40.
    GlonassEphemeris e;
    e.pos[0] = 12345678.5; e.pos[1] = -9876543.0; e.pos[2] = 20000000.25;
    e.vel[0] = -1234.5; e.vel[1] = 2345.25; e.vel[2] = 345.75;
    e.acc[0] = 1.86e-6; e.acc[1] = -2.79e-6; e.acc[2] = 0;
    e.tb = 900 * 44;
    e.tauN = -1.25e-5;
    e.gammaN = 9.094947e-13 * 3;
    e.slot = 7;
    e.dayNumber = 321;
    // String 1 of the frame starting at 39600 s; bits b1 to b84 are then inverted one at a time (b85 is always 0)
    glo::StringBits flip = glo::encodeFrame(e, 39600)[0];
    check(glo::hammingOk(flip), "Hamming check accepts an encoded string");
    bool caught = true;
    for (int i = 1; i <= 84; ++i) {
        flip[size_t(i)] ^= 1;
        caught = caught && !glo::hammingOk(flip);
        flip[size_t(i)] ^= 1;
    }
    check(caught, "Hamming check rejects every single-bit error");

    // The check sums of the ICD's Table 4.13 (Edition 5.1, section 4.7), written out from the table rather than taken
    // from the decoder's masks: C1..C7 each cover their check bit b1..b7 and the data bits listed; C-sigma covers all
    // 85 bits. Random strings encoded by setHamming() must give zero for every one and pass hammingOk(). About half of
    // them have odd parity in b1..b7, which an overall check leaving out b1..b7 would reject.
    {
        const auto span = [](std::vector<int> v, int a, int b) {   // v with a..b appended
            for (int k = a; k <= b; ++k) v.push_back(k);
            return v;
        };
        std::vector<std::vector<int>> sums{
            {1, 9, 10, 12, 13, 15, 17, 19, 20, 22, 24, 26, 28, 30, 32, 34, 35, 37, 39, 41, 43, 45, 47, 49, 51, 53,
             55, 57, 59, 61, 63, 65, 66, 68, 70, 72, 74, 76, 78, 80, 82, 84},
            {2, 9, 11, 12, 14, 15, 18, 19, 21, 22, 25, 26, 29, 30, 33, 34, 36, 37, 40, 41, 44, 45, 48, 49, 52, 53,
             56, 57, 60, 61, 64, 65, 67, 68, 71, 72, 75, 76, 79, 80, 83, 84},
            {3, 10, 11, 12, 16, 17, 18, 19, 23, 24, 25, 26, 31, 32, 33, 34, 38, 39, 40, 41, 46, 47, 48, 49, 54, 55,
             56, 57, 62, 63, 64, 65, 69, 70, 71, 72, 77, 78, 79, 80, 85},
            span(span(span(span(span({4}, 13, 19), 27, 34), 42, 49), 58, 65), 73, 80),
            span(span(span({5}, 20, 34), 50, 65), 81, 85),
            span({6}, 35, 65),
            span({7}, 66, 85),
            span({}, 1, 85)};
        std::mt19937 bitsGen(7);
        int icdOk = 0, accepted = 0, oddCheckBits = 0;
        const int n = 200;
        for (int s = 0; s < n; ++s) {
            glo::StringBits b{};
            for (int k = 9; k <= 84; ++k) b[size_t(k)] = uint8_t(bitsGen() & 1);   // b85 is always 0
            glo::setHamming(b);
            bool zero = true;
            for (const auto& sum : sums) {
                int parity = 0;
                for (int k : sum) parity ^= b[size_t(k)];
                zero = zero && parity == 0;
            }
            icdOk += zero ? 1 : 0;
            accepted += glo::hammingOk(b) ? 1 : 0;
            oddCheckBits += (b[1] ^ b[2] ^ b[3] ^ b[4] ^ b[5] ^ b[6] ^ b[7]) ? 1 : 0;
        }
        std::printf("       %d of %d random strings have odd parity in b1..b7\n", oddCheckBits, n);
        check(icdOk == n && oddCheckBits > 0, "setHamming() meets every ICD check sum, C-sigma over all 85 bits");
        check(accepted == n, "hammingOk() accepts every string that meets the ICD's check sums");
    }

    // ---- A channel's prompt output, made by hand: 6 frames x 15 strings x 200 symbols x 10 ms = 180 s
    std::mt19937 gen(2);
    std::normal_distribution<float> noise(0.0f, 1.0f);
    TrackingChannel t;
    t.valid = true;
    t.prn = glonassId(-3);
    const int offsetMs = 1234;
    for (int frame = 0; frame < 6; ++frame) {
        const auto strings = glo::encodeFrame(e, 39600 + 30 * frame);
        for (int k = 0; k < 15; ++k) {
            // Strings 6 to 15: only the string number m (b84..b81) and the check bits
            glo::StringBits spare{};
            glo::putField(spare, 84, 4, quint64(k + 1));
            glo::setHamming(spare);
            const auto sym = glo::modulate(k < 5 ? strings[size_t(k)] : spare);
            // Each 10 ms symbol becomes ten 1 ms prompt values; those before offsetMs are left out
            for (int i = 0; i < glo::kStringSymbols; ++i)
                for (int ms = 0; ms < 10; ++ms)
                    if (frame * 30000 + k * 2000 + i * 10 + ms >= offsetMs)
                        t.IP.push_back(-1.5f * sym[size_t(i)] + noise(gen));
        }
    }
    t.numMs = int(t.IP.size());
    const NavChannel n = glo::decodeChannel(t, ReceiverSettings());
    std::printf("%d of %d strings ok, timing %d, ref ms %d, tow %.0f\n", n.parityOkWords, n.parityTotalWords, n.timingValid, n.refMs, n.refTow);
    check(n.parityOkWords >= n.parityTotalWords - 1 && n.parityTotalWords > 80, "strings pass in noise and inverted");
    // The X position as the Navigation page's string view shows it, from the field table
    double shownX = 0;
    for (const GlonassString& gs : n.gloStrings)
        if (gs.number == 1 && gs.hammingOk)
            for (const DecodedField& d : glo::decodeFields(gs))
                if (d.def.name == QLatin1String("X position")) shownX = d.value;
    check(std::fabs(shownX - e.pos[0]) < 0.3 && !n.gloStrings.empty() && n.gloStrings[1].time > 0, "string view: fields and time");
    check(n.glo.valid && n.glo.slot == 7 && n.glo.dayNumber == 321, "ephemeris assembled");
    check(std::fabs(n.glo.pos[0] - e.pos[0]) < 0.3 && std::fabs(n.glo.pos[1] - e.pos[1]) < 0.3 && std::fabs(n.glo.pos[2] - e.pos[2]) < 0.3, "position");
    check(std::fabs(n.glo.vel[1] - e.vel[1]) < 0.001 && std::fabs(n.glo.acc[1] - e.acc[1]) < 1e-6 && n.glo.tb == e.tb, "velocity, acceleration, tb");
    check(std::fabs(n.glo.tauN - e.tauN) < 1e-9, "clock");
    // The first whole frame in the data starts 30 s into the made-up output, i.e. at millisecond 30000 - offsetMs of
    // the channel, at 39630 s of the day; 4000 ms later the transmit time must be 4 s later
    check(n.timingValid && std::fabs(n.txTimeAtMs(n.refMs + 4000) - (n.refTow + 4)) < 1e-9 && n.refMs == 30000 - offsetMs && n.refTow == 39630, "time of frame start");
}

/// Tests the GLONASS orbit integration and clock correction.
///
/// Starts a satellite at 25510 km on the x axis moving at 1 km/s along y and 3 km/s along z (PZ-90, m and m/s) at
/// tb = 1000 s, integrates 900 s forward, makes that state a new ephemeris and integrates back: it must return within
/// 1 cm and stay between 24000 and 27000 km from the centre. The clock check uses tauN = 1e-5 s and gammaN = 1e-11
/// at 100 s after tb, so the correction is 1e-5 - 1e-9 s.
static void testOrbit()
{
    GlonassEphemeris e;
    e.pos[0] = 25510e3; e.vel[1] = 1000.0; e.vel[2] = 3000.0;
    e.tb = 1000;
    const SatState a = orbit::glonassState(e, 1900);
    // The state at 1900 s becomes the reference of a second ephemeris, integrated back to 1000 s
    GlonassEphemeris back = e;
    back.tb = 1900;
    for (int i = 0; i < 3; ++i) {
        back.pos[i] = i == 0 ? a.pos.x : i == 1 ? a.pos.y : a.pos.z;
        back.vel[i] = i == 0 ? a.vel.x : i == 1 ? a.vel.y : a.vel.z;
    }
    const SatState b = orbit::glonassState(back, 1000);
    const double err = (b.pos - Vec3(25510e3, 0, 0)).norm();
    std::printf("orbit radius %.0f km after 900 s, return error %.4f m\n", a.pos.norm() / 1000, err);
    check(err < 0.01, "integrating forward and back returns to the start");
    check(a.pos.norm() > 24000e3 && a.pos.norm() < 27000e3, "radius stays near the orbit");
    // System time from the satellite time tag 1100 s: 1100 + tauN - gammaN * (1100 - tb)
    double bias = 0;
    e.tauN = 1e-5;
    e.gammaN = 1e-11;
    const double t = orbit::glonassTime(e, 1100, &bias);
    check(std::fabs(t - (1100 + 1e-5 - 1e-9)) < 1e-12, "clock correction follows t = tsv + tauN - gamma (t - tb)");

    // Across midnight: t_b at 23:55 (86100 s), and the instant ten minutes later given both as 86700 s and as 300 s of
    // the next day. Both must give the same state and clock; unwrapped, 300 s would mean integrating a day backwards.
    e.tb = 86100;
    const SatState late = orbit::glonassState(e, 86700), next = orbit::glonassState(e, 300);
    double biasLate = 0, biasNext = 0;
    orbit::glonassTime(e, 86700, &biasLate);
    orbit::glonassTime(e, 300, &biasNext);
    check((late.pos - next.pos).norm() < 1e-6 && std::fabs(late.clockBias - next.clockBias) < 1e-15
              && std::fabs(biasLate - biasNext) < 1e-15,
          "a time just after midnight is ten minutes from a t_b just before it, not a day");
}

/// Measures how a BandSplitter set up as in SmInput passes a tone.
///
/// Tone power after a splitter, for a tone at f in a 50 MS/s stream. The splitter decimates by 5 to 10 MS/s around
/// @p offset with a 4.5 MHz cutoff, as SmInput uses it. The tone has unit amplitude and the output is scaled by
/// 10000, so a tone passed whole comes out at 10000^2 = 1e8 counts^2, i.e. 0 dB. The first 1000 output samples, the
/// filter's start, are left out.
/// @param f tone frequency relative to the stream's centre, Hz
/// @param offset centre of the band kept, relative to the stream's centre, Hz
/// @return output power relative to the input tone, dB (about -120 dB for nothing at all)
static double splitPower(double f, double offset)
{
    BandSplitter band(50e6, 5, offset, 4.5e6);
    // 20 ms of a complex tone
    std::vector<float> iq(2 * 1000000);
    for (int k = 0; k < 1000000; ++k) {
        iq[size_t(2 * k)] = float(std::cos(kTwoPi * f * k / 50e6));
        iq[size_t(2 * k + 1)] = float(std::sin(kTwoPi * f * k / 50e6));
    }
    // 200000 output samples, with room to spare
    std::vector<int16_t> out(2 * 200010);
    const int n = band.process(iq.data(), 1000000, 10000.0f, out.data());
    double p = 0;
    for (int i = 1000; i < n; ++i) p += double(out[size_t(2 * i)]) * out[size_t(2 * i)] + double(out[size_t(2 * i + 1)]) * out[size_t(2 * i + 1)];
    return 10 * std::log10(p / (n - 1000) / 1e8 + 1e-12);
}

/// Tests the band splitter of the SM200 input with the stream centred on 1590 MHz (the default SM centre).
///
/// L1 (1575.42 MHz) lies 14.58 MHz below the centre and the GLONASS band (1602 MHz, channel 0) 12 MHz above it. A tone
/// 3.4 MHz above the GLONASS centre and one 1 MHz above L1 must each pass their band within 1 dB. A tone 10 MHz above
/// the GLONASS centre, where decimation to 10 MS/s would fold it onto the band, and L1 with the GLONASS band selected
/// must both be at least 40 dB down.
static void testSplitter()
{
    const double l1 = kL1Freq - 1590e6, glo = kGlonassL1Base - 1590e6;
    const double inBandGlo = splitPower(glo + 3.4e6, glo), inBandL1 = splitPower(l1 + 1e6, l1);
    const double image = splitPower(glo + 10e6, glo), other = splitPower(l1, glo);
    std::printf("band pass %.2f / %.2f dB, 10 MHz image %.1f dB, L1 in the GLONASS band %.1f dB\n", inBandGlo, inBandL1, image, other);
    check(std::fabs(inBandGlo) < 1 && std::fabs(inBandL1) < 1, "each band passes its signals");
    check(image < -40 && other < -40, "the splitter rejects what lies outside the band");
}

/// Runs the GLONASS tests (see the file header), then checks the code and the satellite id scheme.
/// @return 0 if every check passed, otherwise 1
int main()
{
    testSplitter();
    testOrbit();
    testMessage();
    testSearchAndTrack();
    // Periodic autocorrelation of the 511-chip code at every lag but 0: -1 throughout for a maximal-length sequence
    const auto c = GlonassCode::chips();
    bool sidelobes = true;
    for (int lag = 1; lag < kGlonassCodeLength; ++lag) {
        int r = 0;
        for (int i = 0; i < kGlonassCodeLength; ++i) r += c[size_t(i)] * c[size_t((i + lag) % kGlonassCodeLength)];
        sidelobes = sidelobes && r == -1;
    }
    check(sidelobes, "code is a maximal sequence: every sidelobe is -1");
    // Satellite ids (Constants.h): GLONASS channels -7..+6 lie above the Galileo ids (136 is E36); channel +1 is at
    // 1602 + 0.5625 MHz; names are "R" and the signed channel
    check(!isGalileo(glonassId(0)) && isGlonass(glonassId(-7)) && isGalileo(136) && !isGlonass(136), "ids do not overlap");
    check(glonassChannel(glonassId(-7)) == -7 && glonassChannel(glonassId(6)) == 6, "channel round trip");
    check(glonassFreq(1) == 1602.5625e6, "channel frequency");
    check(satName(glonassId(-3)) == QLatin1String("R-3") && satName(glonassId(2)) == QLatin1String("R+2"), "names");
    std::printf("%d failure(s)\n", failures);
    return failures ? 1 : 0;
}
