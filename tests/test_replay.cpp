/// @file test_replay.cpp
/// @brief test_replay: pausing a replayed recording and moving it forwards and backwards (ReplayInput, LiveEngine).
///
/// A recording replayed live can be paused and moved to another place while the receiver runs. The tests check each
/// part of that on a made-up GPS recording (synth::writeGps(): four satellites, 20 s, no navigation message, so there
/// are channels but no position):
/// - testTrackerState(): a channel taken back to a loop state kept earlier (ChannelTracker::state() and restore())
///   tracks the same signal again to the very same values.
/// - testReplayInput(): ReplayInput holds its position while paused, goes where seek() puts it, plays on from
///   there, and at the end of the recording either finishes or, told to, waits.
/// - testSolverMove(): pvt::LiveSolver::moveTo() keeps the solutions before the new place and drops the rest.
/// - testEngine(): LiveEngine with a replay. Paused, the position holds and no more snapshots come. Moved back, the
///   channels hold exactly what they held when the replay first passed that place; moved forward again, exactly what
///   they held before. A move with no channels to keep starts the receiver again from before the new place. At the
///   end of the recording the replay pauses and plays again from the start, also when Play comes at the very moment
///   it pauses. Without the wait at the end, the run ends by itself as it always did.
///
/// Running: `test_replay`, with no arguments, inputs or environment variables (built with -DGNSS_BUILD_TESTS=ON and
/// run by CTest). It writes its recording, 80 MB, into a temporary directory that is removed afterwards, and takes
/// about half a minute. Output: one "ok" or "FAILED" line per check, then the number of failures. Passing means no
/// failure: the exit code is then 0; 1 if a check failed, 2 if the recording could not be written.

#include "synth_gps.h"

#include "core/LiveEngine.h"
#include "core/LiveInput.h"
#include "core/Pvt.h"
#include "core/Settings.h"
#include "core/SignalSource.h"
#include "core/Tracking.h"

#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QMutex>
#include <QTemporaryDir>
#include <QThread>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <vector>

using namespace gnss;

/// Number of checks that failed so far; main() returns 1 if it is not 0.
static int failures = 0;

/// Prints the outcome of one check and counts a failure.
/// @param ok whether the check passed
/// @param what what was checked, printed after "ok" or "FAILED"
static void check(bool ok, const QString& what)
{
    std::printf("%s  %s\n", ok ? "ok    " : "FAILED", qPrintable(what));
    std::fflush(stdout);
    failures += ok ? 0 : 1;
}

/// Length of the made-up recording, s. Under the 25 s after which LiveEngine drops a channel that decodes nothing.
static constexpr double kSeconds = 20.0;

/// Returns the settings for the made-up recording: its rate, IF and format, GPS only.
static ReceiverSettings settingsFor()
{
    ReceiverSettings s;
    s.samplingFreq = synth::kFs;
    s.ifFreq = 0;
    s.format = SampleFormat::Int8IQ;
    s.constellations = Constellations::GpsOnly;
    return s;
}

/// Returns whether two tracking records hold the same values in their first n entries, bit for bit: the samples each
/// block read, the loops' frequencies and phases, the correlator outputs and what was derived from them.
/// @param a, b the records
/// @param n entries to compare; both must hold at least that many
static bool sameEntries(const TrackingChannel& a, const TrackingChannel& b, size_t n)
{
    if (a.IP.size() < n || b.IP.size() < n) return false;
    const auto same = [n](const auto& x, const auto& y) { return std::equal(x.begin(), x.begin() + qsizetype(n), y.begin()); };
    return same(a.blockStart, b.blockStart) && same(a.blockSize, b.blockSize) && same(a.codeEpochSample, b.codeEpochSample)
           && same(a.carrFreq, b.carrFreq) && same(a.codeFreq, b.codeFreq) && same(a.remCarrPhase, b.remCarrPhase)
           && same(a.remCodePhase, b.remCodePhase) && same(a.IE, b.IE) && same(a.IP, b.IP) && same(a.IL, b.IL)
           && same(a.QE, b.QE) && same(a.QP, b.QP) && same(a.QL, b.QL) && same(a.pllDisc, b.pllDisc)
           && same(a.fllDisc, b.fllDisc) && same(a.dllDisc, b.dllDisc) && same(a.carrNco, b.carrNco)
           && same(a.codeNco, b.codeNco) && same(a.cn0, b.cn0) && same(a.pli, b.pli) && same(a.adr, b.adr)
           && same(a.lock, b.lock);
}

/// Tests that a tracker taken back to a kept state tracks the same again.
///
/// Tracks the first satellite of the recording for 3 s from its true code phase and a frequency 20 Hz off, taking
/// the loop state after 1 s. It then goes back to that state and tracks the last 2 s again: the record must hold
/// 1000 entries after going back and end up equal to the first one in every value.
/// @param path the made-up recording
static void testTrackerState(const QString& path)
{
    std::printf("\nA channel taken back to an earlier loop state\n");
    const ReceiverSettings s = settingsFor();
    SignalSource src;
    src.open(path, s.format, 0, nullptr);
    const synth::Sat sat = synth::defaultSats().front();
    AcqResult acq;
    acq.prn = sat.prn;
    acq.fineFreq = sat.doppler + 20.0;
    // The code is codeDelay chips into its period at sample 0, so its next period starts this many samples on
    const qint64 start = qint64(std::llround((kCaCodeLength - sat.codeDelay) / kCaChipRate * s.samplingFreq));
    TrackingChannel ch;
    ChannelTracker tracker(s, acq, start, true, ch);
    const qint64 all = src.numSamples();
    ChannelTracker::State kept;
    for (int k = 0; k < 3000 && tracker.step(src, all); ++k)
        if (k + 1 == 1000) kept = tracker.state();
    const TrackingChannel first = ch;
    double pli = 0;
    for (size_t i = first.pli.size() - 500; i < first.pli.size(); ++i) pli += first.pli[i];
    check(first.IP.size() == 3000 && pli / 500 > 0.8,
          QStringLiteral("tracked 3 s of PRN %1, phase lock %2").arg(sat.prn).arg(pli / 500, 0, 'f', 2));

    tracker.restore(kept, int(kept.epoch));
    check(ch.IP.size() == 1000 && ch.IB.empty() && tracker.epoch() == 1000 && tracker.nextSample() == kept.pos,
          QStringLiteral("going back keeps the first 1000 entries of the record"));
    for (int k = 1000; k < 3000 && tracker.step(src, all); ++k) {}
    check(ch.IP.size() == 3000 && sameEntries(ch, first, 3000) && ch.carrierPullIns == first.carrierPullIns,
          QStringLiteral("tracking on from there gives the same 3000 entries again"));
}

/// Tests ReplayInput on its own: pause, move, play, and the two ways the end of the recording can go.
///
/// Plays the recording at 4 times real time. Checks that the position grows while playing and stands still while
/// paused; that seek() puts it where asked, also beyond the ends (brought into the recording) and while paused; and
/// that playing on continues from there. Then an input left to itself must finish at the end, while one told to wait
/// must stay at the end unfinished and play on after being moved back.
/// @param path the made-up recording
static void testReplayInput(const QString& path)
{
    std::printf("\nThe replay input: pause, move and the end of the recording\n");
    ReceiverSettings s = settingsFor();
    s.live.replaySpeed = 4.0;
    SignalSource src;
    src.open(path, s.format, 0, nullptr);
    const qint64 total = src.totalFileSamples();
    {
        ReplayInput in(&src, s);
        in.setHoldAtEnd(true);
        QString err;
        check(in.start(&err) && in.totalSamples() == total, QStringLiteral("replay started on %1 samples").arg(total));
        QThread::msleep(150);
        const qint64 playing = in.position();
        check(playing > 0 && playing < total && src.numSamples() == in.position(),
              QStringLiteral("playing, the position grows (%1 s)").arg(double(playing) / s.samplingFreq, 0, 'f', 2));
        in.setPaused(true);
        const qint64 held = in.position();
        QThread::msleep(100);
        check(in.isPaused() && in.position() == held && held >= playing, QStringLiteral("paused, it stands still"));
        in.seek(total / 2);
        QThread::msleep(50);
        check(in.position() == total / 2, QStringLiteral("moved while paused, it stands at the new place"));
        in.setPaused(false);
        QThread::msleep(100);
        const qint64 on = in.position();
        // 100 ms at 4 times real time are 0.4 s of signal: well under a second, whatever the timer does
        check(on > total / 2 && on < total / 2 + qint64(s.samplingFreq), QStringLiteral("played on from there"));
        in.seek(-5);
        const qint64 low = in.position();
        in.seek(total + 5);
        QThread::msleep(50);
        check(low < qint64(0.1 * s.samplingFreq) && in.position() == total, QStringLiteral("a move beyond the ends stops at them"));
        QThread::msleep(100);
        check(!in.finished() && in.position() == total, QStringLiteral("told to wait, it stays at the end unfinished"));
        in.seek(total - qint64(s.samplingFreq));
        QThread::msleep(50);
        check(in.position() > total - qint64(s.samplingFreq) && in.position() < total,
              QStringLiteral("and plays again once moved back"));
        in.stop();
        check(in.finished() && src.numSamples() == total, QStringLiteral("stopped, the whole recording is visible again"));
    }
    {
        ReplayInput in(&src, s);
        in.start(nullptr);
        in.seek(total - qint64(0.2 * s.samplingFreq));
        QElapsedTimer t;
        t.start();
        while (!in.finished() && t.elapsed() < 3000) QThread::msleep(10);
        check(in.finished() && in.position() == total, QStringLiteral("left to itself, it finishes at the end"));
    }
}

/// Tests pvt::LiveSolver::moveTo() on made-up solutions.
///
/// Ten solutions one second of samples apart, every second one valid: moved to 4.5 s, the first five must stay with
/// the count of valid ones, and moved to 0, none.
static void testSolverMove()
{
    std::printf("\nThe position solution after a move\n");
    const ReceiverSettings s = settingsFor();
    PvtOutput out;
    for (int i = 0; i < 10; ++i) {
        NavSolution sol;
        sol.index = i;
        sol.rxSample = i * s.samplingFreq;
        sol.valid = i % 2 == 0;
        sol.pos = Vec3(6378137.0, 100.0 * i, 0);
        out.sols.push_back(sol);
    }
    pvt::LiveSolver solver;
    solver.moveTo(4.5 * s.samplingFreq, -1.0, s, out);
    check(out.sols.size() == 5 && out.sols.back().index == 4 && out.nValid == 3,
          QStringLiteral("the solutions before the new place stay: %1, %2 of them valid").arg(out.sols.size()).arg(out.nValid));
    solver.moveTo(0.0, 0.0, s, out);
    check(out.sols.empty() && out.nValid == 0, QStringLiteral("moved to the start, none is left"));
}

/// What the engine test keeps of a snapshot: its status, and each channel's tracking record by satellite.
struct Seen
{
    LiveStatus status;                       ///< the snapshot's status
    std::map<int, TrackingChannel> trk;      ///< the tracking record of each channel, by satellite id
    std::map<int, LiveChannelStatus> row;    ///< the status row of each channel, by satellite id
};

/// Takes snapshots from the engine until one satisfies a condition, or a time runs out.
/// @param live the engine, running
/// @param seen receives the snapshot that satisfied the condition; otherwise the last one taken, if any
/// @param want the condition on a snapshot
/// @param ms the longest wait, in milliseconds
/// @return whether a snapshot satisfied the condition
static bool waitFor(LiveEngine& live, Seen& seen, const std::function<bool(const Seen&)>& want, int ms)
{
    QElapsedTimer t;
    t.start();
    while (t.elapsed() < ms) {
        LiveSnapshot snap;
        if (!live.takeSnapshot(snap)) {
            QThread::msleep(5);
            continue;
        }
        seen.status = snap.status;
        seen.trk.clear();
        seen.row.clear();
        for (size_t i = 0; i < snap.trk.size(); ++i) {
            seen.trk[snap.trk[i].prn] = std::move(snap.trk[i]);
            seen.row[snap.channels[i].prn] = snap.channels[i];
        }
        if (want(seen)) return true;
    }
    return false;
}

/// Returns whether every channel of a snapshot has tracked right up to the replay's position: the next code period
/// of each would need samples beyond it.
/// @param seen the snapshot
static bool arrived(const Seen& seen)
{
    for (const auto& kv : seen.row)
        if (seen.status.streamSec - kv.second.atSec > 0.002) return false;       // a code period is 1 ms
    return seen.status.lagMs < 2.0;
}

/// Tests LiveEngine with a replay that is paused and moved (see the file header for what is checked).
/// @param path the made-up recording
static void testEngine(const QString& path)
{
    std::printf("\nThe live receiver on a replay that is paused and moved\n");
    ReceiverSettings s = settingsFor();
    s.live.source = LiveSourceKind::Replay;
    s.live.replaySpeed = 4.0;
    s.live.updateMs = 50;
    s.live.acqIntervalSec = 3600;            // only the searches the test causes, so that a pause stays quiet
    const double fs = s.samplingFreq;
    SignalSource src;
    src.open(path, s.format, 0, nullptr);
    const int sats = int(synth::defaultSats().size());

    LiveEngine live;
    // finished comes from the pipeline thread; with no event loop here it is taken directly, under a mutex
    QMutex mutex;
    QString ended;
    std::atomic<bool> finished{false};
    QObject::connect(&live, &LiveEngine::finished, &live, [&](const QString& why) {
        QMutexLocker lock(&mutex);
        ended = why;
        finished = true;
    }, Qt::DirectConnection);
    QString err;
    live.setHoldAtEnd(true);
    check(live.start(s, &src, &err) && live.isReplay() && std::fabs(live.replayLength() - kSeconds) < 1e-6,
          QStringLiteral("replay of %1 s started").arg(live.replayLength(), 0, 'f', 1));

    // ---- playing: every satellite gets a channel
    Seen seen;
    check(waitFor(live, seen, [&](const Seen& x) { return int(x.trk.size()) == sats && x.status.streamSec > 6.0; }, 20000)
              && seen.status.replay && !seen.status.paused && std::fabs(seen.status.totalSec - kSeconds) < 1e-6,
          QStringLiteral("playing: %1 channels after %2 s").arg(seen.trk.size()).arg(seen.status.streamSec, 0, 'f', 1));

    // ---- paused: the position holds, the channels stop at it, and then no more snapshots come
    live.setPaused(true);
    Seen paused;
    check(waitFor(live, paused, [&](const Seen& x) { return x.status.paused && arrived(x); }, 5000) && live.isPaused(),
          QStringLiteral("paused at %1 s with every channel there").arg(paused.status.streamSec, 0, 'f', 2));
    Seen later;
    const bool quiet = !waitFor(live, later, [](const Seen&) { return true; }, 700);
    check(quiet && src.numSamples() == paused.status.samples, QStringLiteral("paused, the position holds and no snapshot comes"));
    const qint64 at = paused.status.samples;

    // ---- moved back by 2.5 s while paused: every channel is there, holding what it held when it first passed
    const qint64 back = at - qint64(2.5 * fs);
    int n = live.seek(double(back) / fs);
    Seen rewound;
    bool ok = waitFor(live, rewound, [&](const Seen& x) { return x.status.seeksDone == n && arrived(x); }, 5000);
    check(ok && rewound.status.samples == back && rewound.status.paused && int(rewound.trk.size()) == sats,
          QStringLiteral("moved back to %1 s, still paused, with %2 channels").arg(double(back) / fs, 0, 'f', 2).arg(rewound.trk.size()));
    bool same = ok, whole = ok;
    for (const auto& kv : rewound.trk) {
        const TrackingChannel& now = kv.second;
        const TrackingChannel& was = paused.trk[kv.first];
        const size_t m = now.IP.size();
        same = same && m > 0 && m < was.IP.size() && sameEntries(now, was, m);
        // Every code period that ends before the new place, and none beyond it
        whole = whole && m > 0 && m < was.IP.size() && now.blockStart[m - 1] + now.blockSize[m - 1] <= back
                && was.blockStart[m] + was.blockSize[m] > back;
    }
    check(same, QStringLiteral("each channel holds what it held when the replay first passed there"));
    check(whole, QStringLiteral("up to the last code period before the new place"));

    // ---- moved forward again to where it was paused: the channels track on, to exactly what they held then
    n = live.seek(double(at) / fs);
    Seen again;
    ok = waitFor(live, again, [&](const Seen& x) { return x.status.seeksDone == n && arrived(x); }, 5000);
    same = ok && again.status.samples == at && int(again.trk.size()) == sats;
    for (const auto& kv : again.trk) {
        const TrackingChannel& was = paused.trk[kv.first];
        same = same && kv.second.IP.size() == was.IP.size() && sameEntries(kv.second, was, was.IP.size());
    }
    check(same, QStringLiteral("moved forward again, each channel holds exactly what it held before"));

    // ---- playing on, then moved back while playing: it plays on from the new place
    live.setPaused(false);
    Seen playing;
    check(waitFor(live, playing, [&](const Seen& x) { return !x.status.paused && x.status.samples > at + qint64(fs); }, 5000),
          QStringLiteral("playing on from there"));
    n = live.seek(3.0);
    ok = waitFor(live, playing, [&](const Seen& x) { return x.status.seeksDone == n; }, 5000);
    check(ok && !playing.status.paused && playing.status.streamSec >= 3.0 && playing.status.streamSec < 6.0
              && int(playing.trk.size()) == sats,
          QStringLiteral("moved back to 3 s while playing: playing at %1 s with %2 channels")
              .arg(playing.status.streamSec, 0, 'f', 2).arg(playing.trk.size()));

    // ---- back to the start, paused: nothing was tracking there, so no channel is left
    live.setPaused(true);
    n = live.seek(0.0);
    Seen start;
    ok = waitFor(live, start, [&](const Seen& x) { return x.status.seeksDone == n && x.status.paused; }, 5000);
    check(ok && start.status.samples == 0 && start.trk.empty(),
          QStringLiteral("paused and moved to the start in one go: at sample %1 with %2 channels")
              .arg(start.status.samples).arg(start.trk.size()));

    // ---- a move with no channels to keep starts the receiver again from before the new place (here from the start
    // of the recording, as its run-up is longer than that): the new channels have tracked all the way up to it
    n = live.seek(8.0);
    Seen restarted;
    ok = waitFor(live, restarted, [&](const Seen& x) {
        return x.status.seeksDone == n && int(x.trk.size()) == sats && arrived(x);
    }, 20000);
    bool ranUp = ok;
    for (const auto& kv : restarted.row) ranUp = ranUp && kv.second.ageSec > 7.5 && std::fabs(kv.second.atSec - 8.0) < 0.002;
    check(ranUp && restarted.status.paused,
          QStringLiteral("moved to 8 s with nothing to keep: %1 new channels that tracked up to it").arg(restarted.trk.size()));

    // ---- the end of the recording: the replay pauses there, and the run goes on
    n = live.seek(kSeconds - 1.0);
    live.setPaused(false);
    Seen end;
    ok = waitFor(live, end, [&](const Seen& x) { return x.status.atEnd && x.status.paused; }, 10000);
    check(ok && live.isPaused() && live.isRunning() && !finished.load() && end.status.running,
          QStringLiteral("at the end of the recording the replay pauses and the run goes on"));
    // ---- played from the end, it starts again from the beginning
    live.setPaused(false);
    Seen replayed;
    ok = waitFor(live, replayed, [&](const Seen& x) { return !x.status.paused && !x.status.atEnd && x.status.streamSec > 0.5; }, 5000);
    check(ok && replayed.status.streamSec < 5.0,
          QStringLiteral("played from the end, it starts again: at %1 s").arg(replayed.status.streamSec, 0, 'f', 2));
    // ---- and every time, however soon after the pause Play is asked for. The pipeline pauses the replay at the end
    // by itself, which once could undo a Play that came just then: each round asks a little later in its 5 ms pass.
    int restarts = 0;
    const int rounds = 12;
    for (int i = 0; i < rounds; ++i) {
        live.seek(kSeconds - 0.3);
        Seen round;
        if (!waitFor(live, round, [](const Seen& x) { return x.status.atEnd && x.status.paused; }, 10000)) break;
        QThread::usleep(600 * i);
        live.setPaused(false);
        restarts += waitFor(live, round, [](const Seen& x) { return !x.status.paused && !x.status.atEnd && x.status.streamSec < 5.0; }, 3000) ? 1 : 0;
    }
    check(restarts == rounds, QStringLiteral("played from the end %1 times, each as it paused there: it started again %2 times").arg(rounds).arg(restarts));

    live.stop();
    {
        QMutexLocker lock(&mutex);
        check(finished.load() && ended == QLatin1String("Stopped"), QStringLiteral("stopped: \"%1\"").arg(ended));
    }
    check(!live.isReplay() && !live.isPaused() && live.seek(1.0) == 0, QStringLiteral("stopped, there is no replay to pause or move"));

    // ---- without the wait at the end, as the command-line program runs it: the run ends by itself
    finished = false;
    live.setHoldAtEnd(false);
    s.live.replaySpeed = 16.0;
    check(live.start(s, &src, &err), QStringLiteral("started again, at 16 times real time"));
    QElapsedTimer t;
    t.start();
    while (!finished.load() && t.elapsed() < 20000) QThread::msleep(10);
    live.stop();
    QMutexLocker lock(&mutex);
    check(finished.load() && ended == QLatin1String("End of recording"),
          QStringLiteral("left to itself, the run ends at the end of the recording: \"%1\"").arg(ended));
}

/// Writes the recording and runs the tests (see the file header).
/// @param argc, argv the command line, which QCoreApplication wants; no arguments are read
/// @return 0 if every check passed, 1 if any failed, 2 if the recording could not be written
int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    QTemporaryDir dir;
    const QString path = QDir(dir.path()).filePath(synth::gpsFileName(QStringLiteral("replay")));
    if (!synth::writeGps(path, kSeconds)) {
        std::printf("cannot write %s\n", qPrintable(path));
        return 2;
    }
    testTrackerState(path);
    testReplayInput(path);
    testSolverMove();
    testEngine(path);
    std::printf("\n%d failure(s)\n", failures);
    return failures ? 1 : 0;
}
