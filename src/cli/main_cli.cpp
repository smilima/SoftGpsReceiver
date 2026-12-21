/// @file main_cli.cpp
/// @brief gnss_cli: the command-line front end, which runs the receiver on a recording or live and prints the results.
///
/// Command-line front end: runs the full receiver pipeline on a recording and prints the intermediate results. Useful
/// for batch processing and testing. It links only the `gnsscore` library (no widgets) and does not read the GUI's
/// saved settings: everything not given on the command line keeps the defaults of ReceiverSettings and LiveSettings.
///
/// One Receiver holds the settings, the sample source and the results, and main() runs it in one of two flows:
///
/// - Batch: opens the recording and runs the stages one after the other on the main thread
///   (Receiver::runAcquisition(), runTracking(), runNavigation(), runPvt()). After each stage it prints what that stage
///   found: the acquisition table, the subframes or I/NAV words and the ephemeris of every channel, one line per
///   position fix, and the statistics of all fixes.
/// - Live: runLive() hands the settings to a LiveEngine, which processes samples as they arrive, and prints one line
///   per update and a summary at the end. The samples come from the recording played in real time, a USRP through
///   UHD, a HackRF One, a Signal Hound SM200 or GPSSim's TCP stream.
///
/// Usage (main() describes every option):
///
///     gnss_cli <file.bin> [--ms N] [--channels N] [--fs Hz] [--if Hz] [--gnss all|gps|gal|glo] [--csv out.csv]
///
/// Live mode processes samples as they arrive, printing one line per update:
///
///     gnss_cli <file.bin> --live [--speed X] [--seconds N]    plays the recording in real time (or X times that)
///     gnss_cli --usrp [--args addr=192.168.10.2] [--rate 5e6] [--center 1575.42e6] [--gain 30] [--antenna RX2]
///              [--subdev A:0] [--clock internal] [--lo-offset Hz] [--uhd path/uhd.dll] [--record dir] [--seconds N]
///     gnss_cli --hackrf [--serial digits] [--rate 5e6] [--center 1575.42e6] [--lna 32] [--vga 20] [--amp]
///              [--antenna-power] [--ppm X] [--lo-offset Hz] [--hackrf-dll path/hackrf.dll] [--record dir]
///              [--seconds N]
///     gnss_cli --sm [--sm-dll path/sm_api.dll] [--sm-center Hz] [--ref-level dBm] [--record dir] [--seconds N]
///     gnss_cli --tcp host:port [--record dir] [--seconds N]
///
/// Further live options: --update-ms N, --window s, --acq-interval s, --search Hz (Doppler search, +/-)
///
/// Output goes to standard output through out(); the receiver's and the live engine's log messages are printed there
/// as well. The exit code says how far the run got (see main()).

#include "core/Constants.h"
#include "core/Geodesy.h"
#include "core/LiveEngine.h"
#include "core/Receiver.h"

#include <QCoreApplication>
#include <QFile>
#include <QTextStream>
#include <QTimer>
#include <cmath>
#include <cstdio>

using namespace gnss;

/// Returns the program's one text stream on standard output.
///
/// Every printout goes through it, so that output is written in order; callers flush it after each line or table
/// so that the text appears at once when standard output is a pipe or a file.
/// @return the stream, created on first use
/// @note QTextStream is not thread-safe. In a live run the engine's signals reach their lambdas on the engine's
///       threads (see runLive()), so this stream is then written from more than one thread.
static QTextStream& out()
{
    static QTextStream s(stdout);
    return s;
}

/// Writes the valid position fixes of a solution to a CSV file, one row per fix.
///
/// Columns: epoch index, GPS time of week of the fix (s, NavSolution::gpsTime), satellites used, latitude and
/// longitude (degrees), height above the WGS-84 ellipsoid (m), ECEF x, y, z (m), receiver clock bias (m), PDOP, HDOP,
/// VDOP, and the velocity east, north, up (m/s). Invalid fixes are left out.
/// @param csv path of the file, replaced if it exists; empty to write nothing. A file that cannot be opened is skipped
///            without a message.
/// @param p the solutions, from Receiver::runPvt() or the last live snapshot
static void writeCsv(const QString& csv, const PvtOutput& p)
{
    if (csv.isEmpty()) return;
    QFile f(csv);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) return;
    QTextStream ts(&f);
    ts << "epoch,gpsTow,nSat,lat,lon,h,x,y,z,bias,pdop,hdop,vdop,ve,vn,vu\n";
    for (const auto& s : p.sols)
        if (s.valid)
            // Angles are stored in radians: converted to degrees with 9 decimals (about 0.1 mm)
            ts << QString::asprintf("%d,%.4f,%d,%.9f,%.9f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                                    s.index, s.gpsTime, s.nUsed, s.llh.lat * 180 / kPi, s.llh.lon * 180 / kPi,
                                    s.llh.h, s.pos.x, s.pos.y, s.pos.z, s.bias, s.pdop, s.hdop, s.vdop,
                                    s.velEnu.x, s.velEnu.y, s.velEnu.z);
}

/// Runs the receiver live, printing one status line per update, until the source ends or @p seconds have passed.
///
/// Starts a LiveEngine on the receiver's settings and sample source: for a replay the open recording is read at its
/// real rate, for a radio or a TCP stream the engine attaches its sample ring to the source. The Qt event loop then
/// runs on the main thread. Each snapshot the engine publishes is moved into @p rx (Receiver::applyLiveSnapshot()) and
/// printed as one line:
///
///     t=stream seconds  ch=channels  usable=channels with orbit and timing  lag=ms behind the newest sample
///     rate=measured MS/s  ovf=overflows  lost=lost samples  level=RMS in ADC counts
///     | fix lat lon (degrees) h (m) sats pdop rms (residual RMS, m) tow (GPS time of week, s)
///
/// The fix part shows the newest valid fix and appears once there is one. When the run ends, the last snapshot is
/// taken, a summary of the fixes (mean position, scatter, CEP50, mean satellites and PDOP, effective IF) is printed
/// and the CSV is written.
///
/// @param rx receiver holding the settings and the source (opened only for a replay); its results are replaced by
///           the live ones
/// @param seconds stops the run after this many seconds of wall-clock time; 0 runs until the engine finishes (the end
///                of a replayed recording, or a failure of the source)
/// @param csv file for the valid fixes, see writeCsv(); empty for none
/// @return 7 if the source could not be started (the error is printed), 8 if the run kept no valid fix, otherwise 0
/// @note The logMessage and snapshotReady lambdas have the engine, which lives on the main thread, as their context
///       object, so the signals the engine's threads (acquisition, pipeline, recorder) emit are queued to the main
///       thread: only it writes the output and touches rx, while it runs the event loop. finished is queued there
///       too, where it ends the event loop; the queued calls still pending then die with the engine.
static int runLive(Receiver& rx, int seconds, const QString& csv)
{
    LiveEngine live;
    LiveStatus last;                                  // status of the newest snapshot, for the summary
    // Both lambdas run on the main thread (the engine is their context object), whichever thread emits: one thread
    // writes the output, and the pipeline thread never touches rx
    QObject::connect(&live, &LiveEngine::logMessage, &live, [](const QString& t) {
        out() << t << "\n";
        out().flush();
    });
    // The pipeline thread publishes a snapshot once per --update-ms
    QObject::connect(&live, &LiveEngine::snapshotReady, &live, [&] {
        LiveSnapshot snap;
        if (!live.takeSnapshot(snap)) return;         // already taken: nothing new
        const LiveStatus st = snap.status;
        rx.applyLiveSnapshot(std::move(snap));
        last = st;
        // Newest valid fix, searching back from the end
        const NavSolution* fix = nullptr;
        for (auto it = rx.pvt.sols.rbegin(); it != rx.pvt.sols.rend() && !fix; ++it)
            if (it->valid) fix = &*it;
        QString line = QString::asprintf("t=%6.1f ch=%2d usable=%2d lag=%6.1fms rate=%.3fMS/s ovf=%lld lost=%lld level=%.1f",
                                         st.streamSec, st.channels, st.usable, st.lagMs, st.measuredRate / 1e6,
                                         st.overflows, st.lostSamples, st.levelRms);
        if (fix)
            line += QString::asprintf(" | fix %.7f %.7f %.1f m sats=%d pdop=%.2f rms=%.1f tow=%.1f", fix->llh.lat * 180 / kPi,
                                      fix->llh.lon * 180 / kPi, fix->llh.h, fix->nUsed, fix->pdop, fix->rms, fix->gpsTime);
        out() << line << "\n";
        out().flush();
    });
    // The engine emits finished from its pipeline thread when the run ends for any reason
    QObject::connect(&live, &LiveEngine::finished, QCoreApplication::instance(), &QCoreApplication::quit, Qt::QueuedConnection);
    QString err;
    if (!live.start(rx.settings, &rx.source, &err)) {
        out() << err << "\n";
        return 7;
    }
    // stop() ends the run and joins the engine's threads; the pipeline emits finished as it ends, which ends exec()
    if (seconds > 0) QTimer::singleShot(seconds * 1000, &live, [&live] { live.stop(); });
    QCoreApplication::exec();
    // Joins the threads if the run ended by itself (a second stop() does nothing), so nothing below races the engine
    live.stop();
    // The final snapshot, published as the pipeline ended, may not have been taken yet
    LiveSnapshot snap;
    if (live.takeSnapshot(snap)) {
        last = snap.status;
        rx.applyLiveSnapshot(std::move(snap));
    }
    // Summary of the run. The first fix time is the stream time of the first fix, -1 if there was none; the engine
    // keeps the fixes of the last LiveSettings::historySeconds only
    const auto& p = rx.pvt;
    out() << QString::asprintf("\nLive summary: %.1f s of signal, %d fixes kept, first fix at %.1f s, %d overflows, %lld samples lost, %d channels at the end\n",
                               last.streamSec, p.nValid, last.ttffSec, int(last.overflows), last.lostSamples, last.channels);
    if (p.nValid > 0) {
        out() << QString::asprintf("Mean: lat %.8f lon %.8f h %.2f  (ECEF %.2f %.2f %.2f)\n", p.meanLlh.lat * 180 / kPi,
                                   p.meanLlh.lon * 180 / kPi, p.meanLlh.h, p.meanPos.x, p.meanPos.y, p.meanPos.z);
        out() << QString::asprintf("std E/N/U %.2f %.2f %.2f m, CEP50 %.2f m, sats %.1f, PDOP %.2f, effective IF %.1f Hz\n", p.stdE, p.stdN, p.stdU,
                                   p.cep50, p.meanSats, p.meanPdop, p.effectiveIf);
    }
    writeCsv(csv, p);
    out().flush();
    return p.nValid > 0 ? 0 : 8;
}

/// Entry point of gnss_cli: reads the command line, then processes a recording as a batch or runs the receiver live.
///
/// The first argument is the recording. It is not needed, and not opened, when a radio or stream option (--usrp,
/// --hackrf, --sm, --tcp) appears anywhere on the line: that selects a live run from that source. Otherwise the
/// recording is opened before the options are read (Receiver::openFile()): a file name such as
/// "...-fs38_192-if9_55.bin" sets the sampling frequency, IF and sample format, and a name containing "glonass"
/// selects GLONASS only. The options then override these. The sample format has no option: it comes from the file name
/// (int8 real when the name does not say).
///
/// Batch options:
/// - `--ms N`            processes only the first N ms of the recording (0, the default: the whole file)
/// - `--channels N`      tracking channels per constellation (default 12)
/// - `--fs Hz`           sampling frequency
/// - `--if Hz`           intermediate frequency
/// - `--gnss G`          signals to use: `gps`, `gal` (Galileo E1), `glo` (GLONASS L1OF); any other value, such as
///                       `all`, means GPS and Galileo together (the default)
/// - `--search Hz`       half-width of the acquisition's Doppler search around the IF (default +/-10000 Hz); also
///                       used live
/// - `--csv file`        writes the valid fixes to a CSV file at the end, see writeCsv(); also after a live run
///
/// Live run and its source. With several source options the first of --tcp, --sm, --hackrf, --usrp wins:
/// - `--live`            processes the recording in real time instead of as a batch (LiveSourceKind::Replay)
/// - `--usrp`            a USRP through UHD
/// - `--hackrf`          a HackRF One
/// - `--sm`              a Signal Hound SM200 (50 MS/s, split down to the GPS/Galileo or GLONASS band)
/// - `--tcp host[:port]` GPSSim's sample stream (port 5555 when not given)
///
/// Live options for every source:
/// - `--seconds N`       stops the run after N s of wall-clock time (default 0: until the source ends or fails)
/// - `--speed X`         replays at X times real time (replay only; default 1)
/// - `--update-ms N`     how often the position is solved and a status line printed (ms, default 1000, at least 50)
/// - `--window N`        seconds of tracking history kept per channel (whole seconds; default 60, at least 36)
/// - `--acq-interval N`  seconds between searches for satellites without a channel (whole seconds; default 10)
/// - `--record dir`      also writes the received samples to a file in that directory, named so that it opens again
///                       with the right settings. Only for radios and TCP; a replay records nothing
///
/// USRP options (the rate, centre and LO offset also apply to the HackRF):
/// - `--args text`       UHD device address (default addr=192.168.10.2)
/// - `--rate Hz`         sample rate (default 5e6; the N200 offers 100 MHz divided by an integer)
/// - `--center Hz`       centre frequency (default 1575.42e6)
/// - `--gain dB`         receive gain (default 30)
/// - `--antenna name`, `--subdev spec`   daughterboard antenna and subdevice (default: the device's own)
/// - `--clock source`    reference clock (default internal)
/// - `--lo-offset Hz`    tunes the LO this far from the centre to keep its DC spike out of the band. The USRP's
///                       down-converter moves the band back to the centre; on a HackRF the band then sits at that IF
/// - `--uhd path`        uhd.dll to load (default: search the usual places)
///
/// HackRF options:
/// - `--serial digits`   serial number or its last digits (default: the first HackRF found)
/// - `--lna dB`          LNA gain, 0 to 40 in steps of 8 (default 32)
/// - `--vga dB`          baseband (VGA) gain, 0 to 62 in steps of 2 (default 40)
/// - `--amp`             switches on the 14 dB RF amplifier, for a passive antenna
/// - `--antenna-power`   puts 3.3 V on the antenna port, for an active antenna. Never into another radio
/// - `--ppm X`           error of the HackRF's crystal, positive when it runs fast
/// - `--hackrf-dll path` hackrf.dll to load (default: next to the program, then the system path)
///
/// Signal Hound SM200 options:
/// - `--sm-dll path`     sm_api.dll to load (default: next to the program, then the system path)
/// - `--sm-center Hz`    centre frequency of the 41.5 MHz wide stream (default 1590e6)
/// - `--ref-level dBm`   reference level, which becomes full scale (default -40)
///
/// An option that takes a value ends the parsing when it is the last argument (its value is missing); arguments
/// that are not options are skipped. Values are not checked: a value that is not a number reads as 0.
///
/// @param argc number of command-line arguments
/// @param argv the arguments: argv[1] is the recording unless a radio or stream option is given
/// @return 0 on success; 1 no arguments (usage printed); 2 the recording could not be opened; 3 acquisition,
///         4 tracking, 5 navigation decoding or 6 the position solution failed; 7 the live source could not be
///         started; 8 a live run ended without a valid fix
int main(int argc, char** argv)
{
    // The application object supplies the arguments and, for a live run, the event loop and timers
    QCoreApplication app(argc, argv);
    const QStringList args = app.arguments();
    if (args.size() < 2) {
        // A short reminder only: the file header and this function's documentation list every option
        out() << "usage: gnss_cli <file.bin> [--ms N] [--channels N] [--fs Hz] [--if Hz] [--gnss all|gps|gal] [--csv out.csv]\n"
                 "       gnss_cli <file.bin> --live [--speed X] [--seconds N]\n"
                 "       gnss_cli --tcp host:port [--seconds N]\n"
                 "       gnss_cli --usrp [--args addr=192.168.10.2] [--rate 5e6] [--gain 30] [--seconds N] [--record dir]\n"
                 "       gnss_cli --hackrf [--rate 5e6] [--lna 32] [--vga 20] [--amp] [--ppm X] [--seconds N] [--record dir]\n";
        return 1;
    }
    // The receiver's own log (file opened, stage summaries) goes to standard output as it comes
    Receiver rx;
    QObject::connect(&rx, &Receiver::logMessage, [](const QString& t) { out() << t << "\n"; out().flush(); });
    // The source options are looked for anywhere on the line, before the rest is parsed. 'usrp' ends up true for any
    // radio or stream source, which needs no recording.
    const bool sm = args.contains("--sm");
    const bool tcp = args.contains("--tcp");
    const bool hackrf = args.contains("--hackrf");
    const bool usrp = args.contains("--usrp") || sm || tcp || hackrf;
    QString err;
    // Opening applies the settings read from the file name; the options below may override them
    if (!usrp && !rx.openFile(args[1], &err)) {
        out() << err << "\n";
        return 2;
    }
    QString csv;
    bool live = usrp;
    int seconds = 0;
    LiveSettings& ls = rx.settings.live;
    ls.source = tcp ? LiveSourceKind::GpsSim : sm ? LiveSourceKind::SignalHound : hackrf ? LiveSourceKind::HackRf
                : usrp ? LiveSourceKind::Usrp : LiveSourceKind::Replay;
    // Parses the options from argv[1] on. The recording's name and the flags --usrp, --sm and --hackrf (handled above)
    // match none of the cases, so they are passed over.
    for (int i = 1; i < args.size(); ++i) {
        const bool more = i + 1 < args.size();
        // Flags without a value first
        if (args[i] == "--live") live = true;
        else if (args[i] == "--amp") ls.hackrfAmp = true;
        else if (args[i] == "--antenna-power") ls.hackrfAntennaPower = true;
        // Every other option takes the next argument as its value: with none left, parsing ends
        else if (!more) break;
        else if (args[i] == "--ms") rx.settings.msToProcess = args[++i].toInt();
        else if (args[i] == "--channels") rx.settings.numChannels = args[++i].toInt();
        else if (args[i] == "--fs") rx.settings.samplingFreq = args[++i].toDouble();
        else if (args[i] == "--if") rx.settings.ifFreq = args[++i].toDouble();
        else if (args[i] == "--gnss") {
            const QString g = args[++i];
            rx.settings.constellations = g == "gps" ? Constellations::GpsOnly
                                         : g == "gal" ? Constellations::GalileoOnly : g == "glo" ? Constellations::GlonassOnly : Constellations::GpsGalileo;
        }
        else if (args[i] == "--csv") csv = args[++i];
        else if (args[i] == "--speed") ls.replaySpeed = args[++i].toDouble();
        else if (args[i] == "--seconds") seconds = args[++i].toInt();
        else if (args[i] == "--update-ms") ls.updateMs = args[++i].toInt();
        else if (args[i] == "--window") ls.windowSeconds = args[++i].toInt();
        else if (args[i] == "--acq-interval") ls.acqIntervalSec = args[++i].toInt();
        else if (args[i] == "--tcp") {
            const QStringList at = args[++i].split(':');
            ls.tcpHost = at[0];
            if (at.size() > 1) ls.tcpPort = at[1].toInt();
        }
        else if (args[i] == "--args") ls.deviceArgs = args[++i];
        else if (args[i] == "--rate") ls.sampleRate = args[++i].toDouble();
        else if (args[i] == "--center") ls.centerFreq = args[++i].toDouble();
        else if (args[i] == "--gain") ls.gainDb = args[++i].toDouble();
        else if (args[i] == "--antenna") ls.antenna = args[++i];
        else if (args[i] == "--subdev") ls.subdev = args[++i];
        else if (args[i] == "--clock") ls.clockSource = args[++i];
        else if (args[i] == "--lo-offset") ls.loOffset = args[++i].toDouble();
        else if (args[i] == "--uhd") ls.uhdLibrary = args[++i];
        else if (args[i] == "--sm-dll") ls.smLibrary = args[++i];
        else if (args[i] == "--sm-center") ls.smCenter = args[++i].toDouble();
        else if (args[i] == "--ref-level") ls.smRefLevel = args[++i].toDouble();
        else if (args[i] == "--serial") ls.hackrfSerial = args[++i];
        else if (args[i] == "--lna") ls.hackrfLnaGain = args[++i].toInt();
        else if (args[i] == "--vga") ls.hackrfVgaGain = args[++i].toInt();
        else if (args[i] == "--ppm") ls.hackrfPpm = args[++i].toDouble();
        else if (args[i] == "--hackrf-dll") ls.hackrfLibrary = args[++i];
        else if (args[i] == "--search") rx.settings.acqSearchBand = args[++i].toDouble();
        else if (args[i] == "--record") { ls.record = true; ls.recordDir = args[++i]; }
    }
    // ---- Live flow: a radio or stream source, or --live on a recording
    if (live) return runLive(rx, seconds, csv);

    // ---- Batch flow: the stages run one after the other on this thread, each printing what it found.
    // Acquisition: one row per satellite searched, with its peak / second-peak metric, the code phase (samples within
    // the code period), Doppler (Hz), the fine frequency estimate minus the coarse bin (Hz), C/N0 (dB-Hz) and ACQ if
    // it was acquired. Galileo satellites are named E01 to E36; GPS and GLONASS show their numeric id.
    if (!rx.runAcquisition()) return 3;
    out() << "\n PRN  metric   code(samp)  Doppler(Hz)  fine-coarse  C/N0\n";
    for (const auto& r : rx.acq.results)
        out() << QString::asprintf(" %3s  %6.2f  %10d  %11.1f  %11.1f  %5.1f %s\n",
                                   qPrintable(isGalileo(r.prn) ? satName(r.prn) : QString::number(r.prn)), r.metric, r.codePhase,
                                   r.doppler, r.fineDelta, r.cn0, r.acquired ? "ACQ" : "");
    out().flush();

    // Tracking prints nothing of its own here (the receiver logs its summary). Navigation decoding: one line per
    // channel listing what was decoded, then its ephemeris once complete.
    if (!rx.runTracking()) return 4;
    if (!rx.runNavigation()) return 5;
    for (const auto& n : rx.nav) {
        if (isGalileo(n.prn)) {
            // Word types of the first 24 I/NAV words; * marks a failed CRC
            out() << QString::asprintf(" %s words:", qPrintable(satName(n.prn)));
            for (size_t i = 0; i < n.inavWords.size() && i < 24; ++i)
                out() << QString::asprintf(" %d%s", n.inavWords[i].type, n.inavWords[i].crcOk ? "" : "*");
        } else {
            // Subframe ids with the HOW's TOW count (6 s units) in brackets; * marks a word that failed parity.
            // GLONASS channels also take this branch.
            out() << QString::asprintf(" PRN %2d subframes:", n.prn);
            for (const auto& sf : n.subframes)
                out() << QString::asprintf(" %d%s(%d)", sf.id, sf.allParityOk() ? "" : "*", sf.towCount);
        }
        out() << "\n";
        // Week number, reference times (s of week), issue of data (IODE from subframes 2 and 3), health, URA index,
        // eccentricity and square root of the semi-major axis (m^0.5)
        if (n.eph.complete())
            out() << QString::asprintf("   WN %d toe %.0f toc %.0f IODE %d/%d IODC %d health %d URA %d e %.6f sqrtA %.3f\n",
                                       n.eph.weekNumber, n.eph.toe, n.eph.toc, n.eph.iode2, n.eph.iode3, n.eph.iodc,
                                       n.eph.svHealth, n.eph.uraIndex, n.eph.e, n.eph.sqrtA);
    }
    out().flush();
    if (!rx.runPvt()) return 6;

    // Position: one row per epoch (every ReceiverSettings::navSolPeriodMs). The time printed under "rxTime" is the
    // fix's GPS time of week (NavSolution::gpsTime, the receiver time less the clock bias), in s. E/N/U are relative to
    // the mean position, the clock bias is in metres and vE/vN/vU in m/s. An invalid epoch prints the reason instead.
    const auto& p = rx.pvt;
    out() << "\nEpoch   rxTime        nSat   lat(deg)      lon(deg)      h(m)      E(m)    N(m)    U(m)   bias(m)      PDOP  vE     vN     vU\n";
    for (const auto& s : p.sols) {
        if (!s.valid) { out() << QString::asprintf("%4d  invalid: %s\n", s.index, qPrintable(s.message)); continue; }
        out() << QString::asprintf("%4d  %12.4f  %2d  %12.8f  %12.8f  %8.2f  %6.2f  %6.2f  %6.2f  %12.2f  %4.2f  %5.2f  %5.2f  %5.2f\n",
                                   s.index, s.gpsTime, s.nUsed, s.llh.lat * 180 / kPi, s.llh.lon * 180 / kPi, s.llh.h,
                                   s.enu.x, s.enu.y, s.enu.z, s.bias, s.pdop, s.velEnu.x, s.velEnu.y, s.velEnu.z);
    }
    // Statistics over the valid fixes: mean position (degrees, m, and ECEF in m), its UTM coordinates, the standard
    // deviation in east, north and up, CEP50 and 2DRMS; then the receiver clock: the drift of the clock bias, the
    // clock drift from the Doppler solution, and the frequency offset common to all satellites, which gives the
    // effective IF
    out() << QString::asprintf("\nMean: lat %.8f lon %.8f h %.2f  (ECEF %.2f %.2f %.2f)\n", p.meanLlh.lat * 180 / kPi,
                               p.meanLlh.lon * 180 / kPi, p.meanLlh.h, p.meanPos.x, p.meanPos.y, p.meanPos.z);
    out() << QString::asprintf("UTM zone %d%c  E %.2f  N %.2f\n", p.utm.zone, p.utm.band.toLatin1(), p.utm.easting, p.utm.northing);
    out() << QString::asprintf("std E/N/U %.2f %.2f %.2f m, CEP50 %.2f m, 2DRMS %.2f m\n", p.stdE, p.stdN, p.stdU, p.cep50, p.drms2);
    out() << QString::asprintf("clock bias drift %.3f m/s, Doppler clock drift %.3f m/s, common freq offset %.1f Hz -> effective IF %.1f Hz\n",
                               p.biasDrift, p.meanDrift, p.commonFreqOffset, p.effectiveIf);
    // The broadcast GPS week number has 10 bits, so it repeats every 1024 weeks: the date of the first fix is printed
    // for 0 to 3 rollovers, the last in the future, and the reader picks the plausible one
    if (p.weekNumber >= 0) {
        for (int k = 0; k < geo::kWeekPeriods; ++k) {
            const QDateTime dt = geo::gpsToDateTime(p.weekNumber + 1024 * k, p.firstGpsTime);
            out() << QString::asprintf("If %d week rollovers: %s (GPS time)\n", k, qPrintable(dt.toString(Qt::ISODate)));
        }
    }
    writeCsv(csv, p);
    out().flush();
    return 0;
}
