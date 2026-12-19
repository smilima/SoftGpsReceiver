/// @file gen_glonass.cpp
/// @brief gen_glonass: writes a simulated GLONASS L1OF recording of made-up satellites, to try the GLONASS path.
///
/// Writes a fully simulated GLONASS L1OF recording: complex int8 samples centred on channel 0 (1602 MHz), with white
/// noise.
///
///     gen_glonass <out-fs10-if0-int8iq.bin> [--seconds N] [--cn0 dB-Hz]
///
/// The satellites are made up: a circular 24-satellite constellation seen from a fixed point. The receiver's position
/// is printed, so a solution can be compared with it. Only the troposphere is added, as there is no ionosphere data to
/// remove it.
///
/// Options: `--seconds N` length of the recording (default 90 s); `--cn0 dB-Hz` strength of every satellite (default
/// 46). Options follow the file name in pairs; others are ignored. Name the file so that the receiver reads it right:
/// "fs10", "if0" and "int8iq" give its sample rate, IF and format, and "glonass" in the name selects GLONASS only,
/// as in GLONASS_sim-fs10-if0-int8iq.bin.
///
/// What is simulated: up to seven satellites of three orbital planes (makeOrbit()) that stand at least 15 degrees
/// above the horizon in the middle of the recording, each on its own frequency channel, with its own clock offset
/// tauN. They broadcast strings 1 to 5 of the immediate data in every 30 s frame (glo::encodeFrame()) and filler
/// strings 6 to 15. The receiver at 40 N, 105 W, 1600 m has a clock error of 150 us drifting by 0.1 ppm. Signals
/// arrive with the light time, the Earth's rotation during it, and the Saastamoinen troposphere delay; the code,
/// symbols and carrier phase follow the satellite's clock. The generator shares the receiver's code, message and
/// orbit routines, so a good solution shows that the chain works end to end, not that it matches real satellites.
///
/// Built with -DGNSS_BUILD_TESTS=ON; not run by CTest. Every second of signal is computed independently (its noise has
/// a seed of its own), 16 seconds at a time on the global thread pool. Prints the satellites, the progress and the
/// true position. Exit code: 0 when written; 1 with fewer than four satellites in view or if the file cannot be
/// written; 2 without a file name.

#include "core/Constants.h"
#include "core/Ephemeris.h"
#include "core/Geodesy.h"
#include "core/GlonassCode.h"
#include "core/GlonassNav.h"

#include <QCoreApplication>
#include <QFile>
#include <QtConcurrent>

#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <vector>

using namespace gnss;

namespace {

constexpr double kFs = 10e6;              ///< complex sample rate, Hz
constexpr int kStartTime = 39615;          ///< seconds of the day: the receiver clock's reading at the first sample
constexpr double kTb = 39600.0;            ///< reference time tb of every ephemeris, s of the day (11:00)
constexpr double kRxBias = 1.5e-4;         ///< receiver clock error, s
constexpr double kRxDrift = 1e-7;          ///< s/s
constexpr double kNoiseSigma = 20.0;       ///< counts per rail

/// One simulated satellite: its orbit and clock, and the symbols it sends over the whole recording.
struct Sat
{
    GlonassEphemeris eph;      ///< orbit, clock (tauN), slot and frequency channel, as broadcast
    /// The five immediate-data strings of each frame, by the frame's start time (s of the day)
    std::map<int, std::array<glo::StringBits, 5>> frames;
    std::vector<std::array<int8_t, glo::kStringSymbols>> symbols;   ///< per string since 'firstString'
    int firstString = 0;       ///< number of the first string, counted in 2 s from the start of the day
    double elevation = 0;      ///< degrees, seen from the receiver in the middle of the recording
};

/// Makes up the ephemeris of one satellite on a circular orbit.
///
/// The orbit has a radius of 25510 km and an inclination of 64.8 degrees, as GLONASS orbits have. The three planes
/// are 120 degrees apart in right ascension of the ascending node; the eight slots of a plane are 45 degrees apart in
/// argument of latitude, and each plane is shifted by 15 degrees. At tb the inertial and Earth-fixed axes are taken
/// to coincide, so the position is used as it is and the velocity is made Earth-relative by taking off
/// omega x r. The luni-solar accelerations stay zero.
/// @param plane orbital plane, 0 to 2
/// @param slot place in the plane, 0 to 7
/// @return position (m) and velocity (m/s) in PZ-90 at tb = kTb, with day number 321 and four-year interval 7;
///         slot, channel and clock are left for the caller
GlonassEphemeris makeOrbit(int plane, int slot)
{
    // Radius (m), inclination (rad), Earth's GM (m^3/s^2) and rotation rate (rad/s)
    constexpr double a = 25510e3, inc = 64.8 * kPi / 180, mu = 398600.4418e9, w = 7.292115e-5;
    const double raan = plane * 2 * kPi / 3, u = slot * kPi / 4 + plane * kPi / 12;
    const double v = std::sqrt(mu / a);        // circular orbit speed
    const double cu = std::cos(u), su = std::sin(u), ci = std::cos(inc), si = std::sin(inc), co = std::cos(raan), so = std::sin(raan);
    // Position and inertial velocity from the orbital plane's orientation (node, inclination, argument of latitude)
    const double r[3] = {a * (co * cu - so * su * ci), a * (so * cu + co * su * ci), a * su * si};
    const double vi[3] = {v * (-co * su - so * cu * ci), v * (-so * su + co * cu * ci), v * cu * si};
    GlonassEphemeris e;
    e.tb = kTb;
    e.dayNumber = 321;
    e.fourYear = 7;
    // Rounded to what the message can carry, so that what is transmitted is what is simulated: steps of 2^-11 km for
    // the position and 2^-20 km/s for the velocity (in metres here)
    const double lp = 1000 * std::ldexp(1.0, -11), lv = 1000 * std::ldexp(1.0, -20);
    e.pos[0] = std::round(r[0] / lp) * lp;
    e.pos[1] = std::round(r[1] / lp) * lp;
    e.pos[2] = std::round(r[2] / lp) * lp;
    e.vel[0] = std::round((vi[0] + w * r[1]) / lv) * lv;
    e.vel[1] = std::round((vi[1] - w * r[0]) / lv) * lv;
    e.vel[2] = std::round(vi[2] / lv) * lv;
    return e;
}

} // namespace

/// Generates the recording (see the file header for the options and what is simulated).
/// @param argc number of arguments
/// @param argv [1] the file to write, then option and value pairs
/// @return 0 when written; 1 with fewer than four satellites in view or if the file cannot be written; 2 without a
///         file name
int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    if (argc < 2) {
        std::printf("usage: gen_glonass <out-fs10-if0-int8iq.bin> [--seconds N] [--cn0 dB-Hz]\n");
        return 2;
    }
    int seconds = 90;
    double cn0 = 46;
    for (int i = 2; i + 1 < argc; i += 2) {
        if (!qstrcmp(argv[i], "--seconds")) seconds = atoi(argv[i + 1]);
        if (!qstrcmp(argv[i], "--cn0")) cn0 = atof(argv[i + 1]);
    }
    // ---- the receiver's true position (WGS-84 geodetic; ECEF for the geometry)
    Geodetic truth;
    truth.lat = 40.0 * kPi / 180;
    truth.lon = -105.0 * kPi / 180;
    truth.h = 1600;
    const Vec3 rx = geo::geodeticToEcef(truth);

    // ---- the satellites in view, each given its own frequency channel
    // Planes and slots in order; a satellite counts if it stands 15 degrees or more above the horizon in the middle
    // of the recording, up to seven of them. Each takes the next channel of the list, slot number 1 to 24, and a clock
    // offset tauN of -7.5, -5, ... +7.5 us, so that the satellite clocks differ.
    static const int channels[] = {-5, -2, 0, 1, 3, 4, 6};
    std::vector<Sat> sats;
    for (int p = 0; p < 3; ++p)
        for (int s = 0; s < 8 && sats.size() < 7; ++s) {
            Sat sat;
            sat.eph = makeOrbit(p, s);
            double az, el;
            geo::azimuthElevation(rx, orbit::glonassState(sat.eph, kStartTime + seconds / 2.0).pos, &az, &el);
            if (el < 15 * kPi / 180) continue;
            sat.elevation = el * 180 / kPi;
            sat.eph.slot = p * 8 + s + 1;
            sat.eph.channel = channels[sats.size()];
            sat.eph.tauN = (double(sats.size()) - 3) * 2.5e-6;
            sats.push_back(sat);
        }
    if (sats.size() < 4) { std::printf("only %d satellites in view\n", int(sats.size())); return 1; }

    // ---- the symbols of every string the recording can contain. The first string starts at least 2 s before the
    // first sample, as the signal then arriving left the satellite about 70 ms earlier (and the clocks are off), and
    // three more strings than the recording lasts cover its end.
    const int firstString = (kStartTime - 2) / 2;
    const int strings = seconds / 2 + 3;
    for (Sat& s : sats) {
        s.firstString = firstString;
        for (int i = 0; i < strings; ++i) {
            // Start of the string (s of the day), of its 30 s frame, and its place in the frame (0 = string 1)
            const int second = (firstString + i) * 2, frame = second / 30 * 30, k = (second - frame) / 2;
            if (!s.frames.count(frame)) s.frames[frame] = glo::encodeFrame(s.eph, frame);
            glo::StringBits b{};
            if (k < 5) b = s.frames[frame][size_t(k)];
            else {
                // Strings 6 to 15 carry no almanac here: only the string number m (b84..b81) and the check bits
                glo::putField(b, 84, 4, quint64(k + 1));
                glo::setHamming(b);
            }
            s.symbols.push_back(glo::modulate(b));
        }
        std::printf("R%+d slot %d elevation %.1f\n", s.eph.channel, s.eph.slot, s.elevation);
    }

    // Complex noise of power 2 sigma^2 over kFs gives N0; the carrier power amp^2 is C/N0 times that
    const auto chips = GlonassCode::chips();
    const double amp = std::sqrt(std::pow(10.0, cn0 / 10) * 2 * kNoiseSigma * kNoiseSigma / kFs);

    // Transmit time of the signal that reaches the receiver at true system time 'trueTime', on the satellite's clock
    // (system time plus its offset tsv - t, from tauN and gammaN): the time tag the receiver reads from the signal and
    // turns back into system time. The light time tau comes from four fixed-point iterations: satellite position at
    // trueTime - tau, rotated by the Earth's turn during tau, distance plus troposphere delay.
    const auto arrival = [&](const Sat& s, double trueTime) {
        double tau = 0.07;
        for (int i = 0; i < 4; ++i) {
            const SatState st = orbit::glonassState(s.eph, trueTime - tau);
            const Vec3 rot = geo::rotateEarth(st.pos, tau);
            double az, el;
            geo::azimuthElevation(rx, rot, &az, &el);
            tau = ((rot - rx).norm() + geo::tropoSaastamoinen(truth.lat, truth.h, el)) / kSpeedOfLight;
        }
        const double te = trueTime - tau;
        return te + orbit::glonassState(s.eph, te).clockBias;
    };

    // One second of the recording ('sec' counted from the first sample) as interleaved int8 I/Q: the sum of all
    // satellites plus noise. Safe to run for several seconds at once: it only reads the shared data.
    const auto makeSecond = [&](int sec) {
        const int n = int(kFs);
        std::vector<float> I(size_t(n), 0.0f), Q(size_t(n), 0.0f);
        const int block = 10000;            // 1 ms: transmit time and phase are exact at its ends, linear between
        for (const Sat& s : sats) {
            // Offset of the channel from channel 0 (the band centre), Hz, and its carrier wavelength, m
            const double df = s.eph.channel * kGlonassL1Step;
            const double lambda = kSpeedOfLight / glonassFreq(s.eph.channel);
            for (int b = 0; b < n; b += block) {
                // Receiver time of the block's ends (s since the first sample), and the true time at which the
                // receiver's clock reads it
                const double t0 = sec + double(b) / kFs, t1 = t0 + block / kFs;
                const auto trueTime = [](double t) { return kStartTime + t - (kRxBias + kRxDrift * t); };
                // Satellite time tags and pseudoranges (receiver clock reading minus tag, m) at both ends
                const double T0 = arrival(s, trueTime(t0)), T1 = arrival(s, trueTime(t1));
                const double rho0 = kSpeedOfLight * (kStartTime + t0 - T0), rho1 = kSpeedOfLight * (kStartTime + t1 - T1);
                const double dT = (T1 - T0) / block;
                // Carrier phase in cycles: the channel's offset from the band centre, less the pseudorange in
                // wavelengths, whose change makes the Doppler
                const double ph0 = df * t0 - rho0 / lambda, dph = (df * (t1 - t0) - (rho1 - rho0) / lambda) / block;
                for (int i = 0; i < block; ++i) {
                    const double T = T0 + i * dT;
                    // Chip within the 1 ms code period, string (2 s) and 10 ms symbol within it, all from the tag
                    const double ms = T * 1000.0, whole = std::floor(ms);
                    const int chip = std::min(kGlonassCodeLength - 1, int((ms - whole) * kGlonassCodeLength));
                    const int str = int(std::floor(T / 2));
                    const int sym = std::min(glo::kStringSymbols - 1, int((T - str * 2.0) * 100.0));
                    const double a = amp * chips[size_t(chip)] * s.symbols[size_t(str - s.firstString)][size_t(sym)];
                    const double p = kTwoPi * (ph0 + i * dph);
                    I[size_t(b + i)] += float(a * std::cos(p));
                    Q[size_t(b + i)] += float(a * std::sin(p));
                }
            }
        }
        // Noise seeded by the second, so the file is the same however the seconds are spread over threads
        std::mt19937 gen(unsigned(sec + 1));
        std::normal_distribution<float> noise(0.0f, float(kNoiseSigma));
        QByteArray out(2 * n, Qt::Uninitialized);
        for (int i = 0; i < n; ++i) {
            out[2 * i] = char(std::clamp(int(std::lround(I[size_t(i)] + noise(gen))), -127, 127));
            out[2 * i + 1] = char(std::clamp(int(std::lround(Q[size_t(i)] + noise(gen))), -127, 127));
        }
        return out;
    };

    // ---- 16 seconds at a time in parallel, written in order
    QFile f(QString::fromLocal8Bit(argv[1]));
    if (!f.open(QIODevice::WriteOnly)) { std::printf("cannot write %s\n", argv[1]); return 1; }
    for (int s = 0; s < seconds;) {
        QList<int> batch;
        for (int i = 0; i < 16 && s < seconds; ++i) batch << s++;
        const QList<QByteArray> parts = QtConcurrent::blockingMapped(batch, makeSecond);
        for (const QByteArray& p : parts) f.write(p);
        std::printf("%d s\n", s);
        std::fflush(stdout);
    }
    std::printf("Truth: lat %.8f lon %.8f h %.2f, %d satellites, C/N0 %.1f dB-Hz\n", truth.lat * 180 / kPi, truth.lon * 180 / kPi, truth.h, int(sats.size()), cn0);
    return 0;
}
