/// @file LiveEngine.cpp
/// @brief LiveEngine: starting and stopping a live run, and the acquisition, recorder and pipeline threads.
///
/// start() opens the input and its sample ring, then starts the threads; stop() joins them. The acquisition thread
/// runs Acquisition::run() on the newest samples for the satellites without a channel and queues what it finds. The
/// pipeline thread makes channels (ChannelTracker) of those results, steps every channel up to the newest sample in
/// parallel, and once per update period copies the tracking windows, decodes them (nav::decodeChannel()), adds the new
/// epochs to the position solution (pvt::LiveSolver) and publishes a LiveSnapshot. A channel is dropped when it stays
/// weak or out of phase lock for 3 s, falls behind the ring, or produces no data that passes its check for 25 s; its
/// satellite is then searched for again at once.
///
/// A replayed recording can be paused and moved (setPaused(), seek()). Both are requests that the pipeline thread
/// carries out between two passes of its loop (steerReplay()): it alone owns the channels, which have to go to the
/// new place with the replay. moveTo() chooses how: the channels track on to a place a little ahead, go back to a
/// loop state kept from before (rewindTo()), or are started again with a run-up (restartAt()).
#include "LiveEngine.h"
#include "Constants.h"
#include "Receiver.h"

#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QThread>
#include <QtConcurrent/QtConcurrentMap>

#include <algorithm>
#include <cmath>

namespace gnss {

namespace {

constexpr double kWeakCn0 = 22.0;        ///< dB-Hz: below this a channel is not really tracking anything
constexpr double kLostAfterSec = 3.0;    ///< s: a channel below kWeakCn0, or out of phase lock, this long is dropped
constexpr double kUnverifiedSec = 25.0;  ///< s: tracking without data that passes its check is a false lock

/// s of signal: the most one pass of the pipeline loop advances a channel by. A channel with far to go (the replay
/// was moved, or processing fell behind) then takes several passes, between which the loop can publish, stop or move
/// again. Tracking runs several times faster than real time, so a pass stays well under a second.
constexpr double kSliceSec = 0.5;
/// s of signal between the loop states a replayed channel keeps for going back (ChannelTracker::State). Going back
/// tracks again at most this much per channel.
constexpr double kStateEverySec = 0.5;
/// s of signal: a replay moved forwards by no more than this is tracked through to the new place, which keeps every
/// channel and all it has decoded. Further than that the receiver starts again near the new place.
constexpr double kTrackThroughSec = 60.0;
/// s of signal before the new place at which the receiver starts again after a move it can neither track through nor
/// go back over: a whole GPS frame of five subframes and one more subframe, so that a channel arrives with its bit
/// and frame timing, and with its orbit if that was not known yet. It is also the history a channel must still hold
/// before the new place to be taken back to it instead.
constexpr double kRunUpSec = 36.0;
/// ms: after a move of the replay, the least time between two snapshots that show where it has got to. Moves can
/// come many times a second while a slider is dragged, and a snapshot copies every channel's history.
constexpr int kAfterMoveMs = 100;

} // namespace

/// One tracking channel of the live receiver: a satellite followed from an acquisition result until it is dropped.
/// Created by adoptAcquisitions(), stepped by advanceChannels() (one task on pool_ per channel), judged by
/// updateChannels() and publish(). Used only by the pipeline thread and, during advanceChannels(), by pool_.
struct LiveEngine::Channel
{
    int slot = 0;                               ///< channel number: the lowest one free when it started
    int prn = 0;                                ///< satellite id
    qint64 startSample = 0;                     ///< sample at which tracking started (search start + code phase)
    std::unique_ptr<TrackingChannel> data;      ///< the tracking history the tracker appends to (rolling window)
    std::unique_ptr<ChannelTracker> tracker;    ///< the loops; each step() adds one code period
    double weakSec = 0;                         ///< s, how long C/N0 or the phase lock has stayed too low
    bool outOfBuffer = false;                   ///< the samples it needs have left the ring: it fell behind
    bool remove = false;                        ///< drop it at the next updateChannels()
    bool behind = false;                        ///< the last advanceChannels() stopped it short of the newest sample
    qint64 judgedTo = 0;                        ///< sample it had reached at the last updateChannels(), for weakSec
    /// Replay only: the loops at the start and after every kStateEverySec of signal, oldest first, for going back.
    /// Those from before the history still kept are dropped with it.
    std::vector<ChannelTracker::State> states;
    qint64 trimmed = 0;                         ///< entries trimmed from the front of data since the channel started
    qint64 droppedAt = 0;                       ///< once dropped (kept in retired_): the sample it had reached
};

LiveEngine::LiveEngine(QObject* parent) : QObject(parent) {}

LiveEngine::~LiveEngine()
{
    stop();
}

bool LiveEngine::start(const ReceiverSettings& settings, SignalSource* source, QString* error)
{
    // The worker threads start only at the end, and those of an earlier run were joined by stop(), which the caller
    // calls first: every member may be set here
    if (running_.load()) return false;
    s_ = settings;
    setUpdatePeriod(s_.live.updateMs);
    src_ = source;
    stop_ = false;
    searchCancel_ = false;
    paused_ = false;                  // every run starts playing
    clearState();

    // Settings that differ in live mode: a long enough tracking window, and no limit on the length processed
    // (msToProcess = 0: a channel runs until it is dropped)
    s_.live.windowSeconds = std::max(s_.live.windowSeconds, 36);    // SF1-3 of one frame must fit
    s_.msToProcess = 0;
    ring_.reset();
    // ---- the input. A replay reads the open file, whose rate, IF and format stay as they are. Every other input
    // is opened first, and its ring sized from the rate it really gives: LiveSettings::ringSeconds (at least 2 s)
    // of complex int16 samples. The source is then attached to the ring, which closes the file it had open.
    replay_ = nullptr;
    if (s_.live.source == LiveSourceKind::Replay) {
        auto replay = std::make_unique<ReplayInput>(source, s_);
        replay->setHoldAtEnd(holdAtEnd_);
        replay_ = replay.get();
        input_ = std::move(replay);
    } else if (s_.live.source == LiveSourceKind::GpsSim) {
        auto tcp = std::make_unique<TcpInput>(s_.live);
        if (!tcp->open(error)) return false;
        const LiveInputInfo& info = tcp->info();
        s_.samplingFreq = info.sampleRate;
        s_.ifFreq = kL1Freq - info.centerFreq;
        s_.format = SampleFormat::Int16IQ;
        ring_ = std::make_shared<LiveRing>(qint64(info.sampleRate * std::max(2, s_.live.ringSeconds)));
        source->attachRing(ring_);
        tcp->setRing(ring_);
        input_ = std::move(tcp);
    } else if (s_.live.source == LiveSourceKind::SignalHound) {
        auto sm = std::make_unique<SmInput>(s_.live, s_.useGlonass());
        if (!sm->open(error)) return false;
        const LiveInputInfo& info = sm->info();
        s_.samplingFreq = info.sampleRate;
        s_.ifFreq = 0;                            // the splitter centres the band
        s_.format = SampleFormat::Int16IQ;
        ring_ = std::make_shared<LiveRing>(qint64(info.sampleRate * std::max(2, s_.live.ringSeconds)));
        source->attachRing(ring_);
        sm->setRing(ring_);
        log(info.details);
        input_ = std::move(sm);
    } else if (s_.live.source == LiveSourceKind::HackRf) {
        auto hackrf = std::make_unique<HackRfInput>(s_.live);
        if (!hackrf->open(error)) return false;
        const LiveInputInfo& info = hackrf->info();
        s_.samplingFreq = info.sampleRate;
        s_.ifFreq = kL1Freq - info.centerFreq;    // with an LO offset the band sits off centre
        s_.format = SampleFormat::Int16IQ;
        ring_ = std::make_shared<LiveRing>(qint64(info.sampleRate * std::max(2, s_.live.ringSeconds)));
        source->attachRing(ring_);
        hackrf->setRing(ring_);
        log(info.details);
        input_ = std::move(hackrf);
    } else {
        auto uhd = std::make_unique<UhdInput>(s_.live);
        if (!uhd->open(error)) return false;
        const LiveInputInfo& info = uhd->info();
        s_.samplingFreq = info.sampleRate;
        s_.ifFreq = kL1Freq - info.centerFreq;    // the band sits there in the complex baseband stream
        s_.format = SampleFormat::Int16IQ;
        ring_ = std::make_shared<LiveRing>(qint64(info.sampleRate * std::max(2, s_.live.ringSeconds)));
        source->attachRing(ring_);
        uhd->setRing(ring_);
        log(info.details);
        input_ = std::move(uhd);
    }
    // The Galileo E1 search needs about 4 MS/s; below that only GPS is searched for
    if (s_.samplingFreq < 4e6 && s_.useGalileo()) {
        log(QStringLiteral("Galileo E1 needs about 4 MS/s or more: searching GPS only at %1 MS/s").arg(s_.samplingFreq / 1e6));
        s_.constellations = Constellations::GpsOnly;
    }
    log(QStringLiteral("Live: %1").arg(input_->info().description));

    // ---- the recording: only a stream in a ring is recorded (a replay already is a recording)
    if (ring_ && s_.live.record) {
        QDir dir(s_.live.recordDir.isEmpty() ? QDir::currentPath() : s_.live.recordDir);
        dir.mkpath(QStringLiteral("."));
        // The name carries what is needed to open the recording again later: the sample rate, the IF with its sign
        // (an LO offset puts the band below centre, and ReceiverSettings::parseFileName reads "if-" as a separator,
        // so a negative IF is written "if_-"), and for GLONASS the band it is centred on.
        const QString radio = s_.live.source == LiveSourceKind::HackRf ? QStringLiteral("hackrf")
                              : s_.live.source == LiveSourceKind::SignalHound ? QStringLiteral("sm200")
                              : s_.live.source == LiveSourceKind::GpsSim ? QStringLiteral("gpssim")
                                                                          : QStringLiteral("usrp");
        const QString fsText = QString::number(s_.samplingFreq / 1e6, 'f', 6).replace('.', '_');
        const double ifMHz = std::round(s_.ifFreq) / 1e6;       // whole Hz, so that -0.3 Hz does not become "-0_000000"
        const QString ifText = (ifMHz < 0 ? QStringLiteral("_-") : QString()) + QString::number(std::fabs(ifMHz), 'f', 6).replace('.', '_');
        const QString name = QStringLiteral("%1%2-%3-fs%4-if%5-int16iq.bin")
                                 .arg(radio, s_.useGlonass() ? QStringLiteral("-glonass") : QString(),
                                      QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss"), fsText, ifText);
        recordFile_.setFileName(dir.filePath(name));
        if (recordFile_.open(QIODevice::WriteOnly)) log(QStringLiteral("Recording to %1").arg(recordFile_.fileName()));
        else log(QStringLiteral("Cannot record to %1: %2").arg(recordFile_.fileName(), recordFile_.errorString()));
    }

    // ---- start the stream, reserve a processor for this thread (every other thread, the input's included, keeps
    // off it from now on) and start the workers: the pipeline at high priority, as it has to keep up with the
    // stream, the searches, which take seconds, at low priority
    if (!input_->start(error)) {
        input_.reset();
        replay_ = nullptr;
        return false;
    }
    running_ = true;
    reservedCore_.reserve();
    pipelineThread_ = QThread::create([this] { pipeline(); });
    pipelineThread_->start(QThread::HighPriority);
    acqThread_ = QThread::create([this] { acquisitionLoop(); });
    acqThread_->start(QThread::LowPriority);
    if (recordFile_.isOpen()) {
        recordThread_ = QThread::create([this] { recorderLoop(); });
        recordThread_->start();
    }
    return true;
}

void LiveEngine::clearState()
{
    channels_.clear();
    retired_.clear();
    seeksDone_ = 0;
    arriving_ = false;
    showSoon_ = false;
    shown_ = 0;
    {
        QMutexLocker lock(&seekMutex_);
        seekPending_ = false;
        seeksAsked_ = 0;
    }
    searchEra_ = 0;
    searchFrom_ = -1;
    trackedSats_.clear();
    newlyAcquired_.clear();
    acqBySat_.clear();
    gpsBins_.clear();
    acqCycles_ = 0;
    acqDirty_ = false;
    haveCommonDoppler_ = false;
    gnav_ = GlobalNavData();
    pvt_ = PvtOutput();
    solver_ = pvt::LiveSolver();
    ephCache_.clear();
    ttff_ = -1;
    lastHead_ = 0;
    lastTickNs_ = 0;
    rateClock_.start();
    measuredRate_ = 0;
    recordedBytes_ = 0;
    recordDropped_ = 0;
    // The hand-off members under their mutex, as everywhere
    QMutexLocker lock(&snapMutex_);
    latest_ = LiveSnapshot();
    haveLatest_ = false;
}

void LiveEngine::release()
{
    stop();
    clearState();
    ring_.reset();
    src_ = nullptr;
}

void LiveEngine::stop()
{
    // The pipeline and the acquisition first: the pipeline publishes its last snapshot and emits finished() as it
    // ends. Both read the input's status, so the input is stopped only once they have ended. In this order: the
    // acquisition thread clears the cancel flag as a round of searches begins and then looks at stop_, so a search
    // either sees the flag or never starts.
    stop_ = true;
    searchCancel_ = true;
    const auto join = [](QThread*& t) {
        if (t) {
            t->wait();
            delete t;
            t = nullptr;
        }
    };
    join(pipelineThread_);
    join(acqThread_);
    // Then the input, so that the ring stops growing, and only then the recorder: it leaves once it has written
    // everything up to the ring's head, which it could never reach while the input kept adding samples faster than
    // the disk takes them. It still writes what the ring holds, so the recording keeps its last samples.
    if (input_) input_->stop();
    join(recordThread_);
    replay_ = nullptr;
    input_.reset();
    if (recordFile_.isOpen()) recordFile_.close();
    reservedCore_.release();
    running_ = false;
}

bool LiveEngine::takeSnapshot(LiveSnapshot& out)
{
    // Move rather than copy: the lock is held only briefly, and the pipeline never waits long in publish()
    QMutexLocker lock(&snapMutex_);
    if (!haveLatest_) return false;
    out = std::move(latest_);
    latest_ = LiveSnapshot();
    haveLatest_ = false;
    return true;
}

// ---------------------------------------------------------------------------
// Replay controls: requests from the controlling thread, carried out by the pipeline (steerReplay())
// ---------------------------------------------------------------------------
double LiveEngine::replayLength() const
{
    return replay_ ? double(replay_->totalSamples()) / s_.samplingFreq : 0.0;
}

void LiveEngine::setPaused(bool paused)
{
    if (replay_) paused_ = paused;
}

int LiveEngine::seek(double seconds)
{
    if (!replay_) return 0;
    // The newest request replaces one the pipeline has not got to yet
    QMutexLocker lock(&seekMutex_);
    seekTarget_ = std::clamp<qint64>(qint64(std::llround(seconds * s_.samplingFreq)), 0, replay_->totalSamples());
    seekPending_ = true;
    return ++seeksAsked_;
}

// ---------------------------------------------------------------------------
// Acquisition thread
// ---------------------------------------------------------------------------
void LiveEngine::acquisitionLoop()
{
    const qint64 need = qint64(0.2 * s_.samplingFreq);    // the search reads about 90 ms of the newest data
    QElapsedTimer sinceLast;
    bool first = true;
    qint64 searchedAt = -1;                               // newest sample when the last round of searches began
    while (!stop_.load() && !input_->finished()) {
        // Due at the start, when the pipeline asks (a channel was dropped, or the replay starts again elsewhere), and
        // every acqIntervalSec, though not on the samples already searched: a paused replay brings no new ones.
        const qint64 head = src_->numSamples();
        const bool due = first || searchNow_.load()
                         || (sinceLast.elapsed() >= s_.live.acqIntervalSec * 1000 && head != searchedAt);
        // And only once 0.2 s of samples are readable: the newest, or those from where a moved replay takes its
        // run-up. Under the lock, so that the round and a move of the replay come one after the other: the round
        // takes the place to search and the era together, and its clearing of the cancel flag cannot undo a move's.
        qint64 from = -1;
        int era = 0;
        bool go = false;
        if (due) {
            QMutexLocker lock(&acqMutex_);
            const qint64 start = searchFrom_ >= 0 ? searchFrom_ : head - need;
            if (start >= src_->oldestSample() && start + need <= head) {
                go = true;
                from = searchFrom_;
                era = searchEra_;
                searchFrom_ = -1;
                searchNow_ = false;
                searchCancel_ = false;
            }
        }
        // Otherwise look again in 20 ms
        if (!go) {
            QThread::msleep(20);
            continue;
        }
        if (stop_.load()) break;              // stop() set its flags around the clearing above: see stop()
        first = false;
        sinceLast.start();
        searchedAt = head;
        // GPS first and on its own: it takes a fraction of a second, and tells the much
        // longer Galileo search where to look. Each starts from the newest samples, unless the round has a run-up.
        if (s_.useGps()) searchFor(false, from, era);
        if (s_.useGalileo() && !searchCancel_.load()) searchFor(true, from, era);
        if (s_.useGlonass() && !searchCancel_.load()) searchGlonass(from, era);
    }
}

void LiveEngine::searchGlonass(qint64 from, int era)
{
    // Search from 0.2 s before the newest sample, or from the run-up of a moved replay (as a start in ms, rounded
    // up), every GLONASS frequency channel each time, tracked or not; searchCancel_ cancels a search in progress
    const double fs = s_.samplingFreq;
    ReceiverSettings a = s_;
    a.acqStartMs = int(double(from >= 0 ? from : src_->numSamples() - qint64(0.2 * fs)) / fs * 1000.0) + 1;
    AcquisitionOutput out = Acquisition::run(*src_, a, &searchCancel_, nullptr);
    if (stop_.load()) return;
    // The code phases refer to the first sample searched. Queue the satellites found that have no channel; keep
    // every result for the Acquisition page.
    const qint64 first = qint64(std::llround(a.acqStartMs * fs / 1000.0));
    QMutexLocker lock(&acqMutex_);
    // The replay was moved meanwhile: the results are of the old place, and a search of the new one is due
    if (era != searchEra_) {
        searchNow_ = true;
        return;
    }
    if (!out.error.isEmpty()) return;
    for (AcqResult& r : out.results) {
        r.startSample = first;
        if (r.acquired && !trackedSats_.contains(r.prn)) newlyAcquired_.push_back(r);
        acqBySat_[r.prn] = r;
    }
    ++acqCycles_;
    acqDirty_ = true;
}

void LiveEngine::searchFor(bool galileo, qint64 from, int era)
{
    // Search from 0.2 s before the newest sample, or from the run-up of a moved replay (as a start in ms, rounded
    // up), one constellation at a time
    const double fs = s_.samplingFreq;
    const qint64 head = src_->numSamples();
    ReceiverSettings a = s_;
    a.acqStartMs = int(double(from >= 0 ? from : head - qint64(0.2 * fs)) / fs * 1000.0) + 1;
    a.acqPrns.clear();
    a.acqGalSvids.clear();
    a.constellations = galileo ? Constellations::GalileoOnly : Constellations::GpsOnly;
    // Under the lock: only the satellites without a channel, and nothing at all when the constellation's channels
    // are all taken (an empty list would mean "search all"). The Doppler common to the GPS satellites narrows the
    // Galileo search.
    {
        QMutexLocker lock(&acqMutex_);
        int nGps = 0, nGal = 0;
        for (int id : trackedSats_) (isGalileo(id) ? nGal : nGps)++;
        if (galileo) {
            if (nGal >= s_.numChannels) return;
            for (int v = 1; v <= kGalileoMaxSv; ++v)
                if (!trackedSats_.contains(kGalileoIdBase + v)) a.acqGalSvids.append(v);
            if (a.acqGalSvids.isEmpty()) return;
        } else {
            if (nGps >= s_.numChannels) return;
            for (int p : s_.prnList())
                if (!trackedSats_.contains(p)) a.acqPrns.append(p);
            if (a.acqPrns.isEmpty()) return;
        }
        a.acqHasDopplerHint = haveCommonDoppler_;
        a.acqDopplerHint = commonDoppler_;
    }
    // The search itself runs without the lock; searchCancel_ cancels it
    AcquisitionOutput out = Acquisition::run(*src_, a, &searchCancel_, nullptr);
    if (stop_.load()) return;
    // Queue the satellites found, and keep every result for the Acquisition page
    QMutexLocker lock(&acqMutex_);
    // The replay was moved meanwhile: the results are of the old place, and a search of the new one is due
    if (era != searchEra_) {
        searchNow_ = true;
        return;
    }
    if (!out.error.isEmpty()) {
        log(QStringLiteral("Acquisition: %1").arg(out.error));
        return;
    }
    double sum = 0;
    int cnt = 0;
    for (AcqResult& r : out.results) {
        if (r.acquired) {
            r.startSample = out.startSample;
            newlyAcquired_.push_back(r);
            sum += r.doppler;
            ++cnt;
        }
        acqBySat_[r.prn] = std::move(r);
    }
    // The mean Doppler of the GPS satellites found: mostly the receiver clock's frequency error, which they share
    if (!galileo && cnt > 0) {
        commonDoppler_ = sum / cnt;
        haveCommonDoppler_ = true;
    }
    // The Doppler bins and search sizes, for the Acquisition page (only the GPS search lists its bins here)
    if (!out.binFreqs.empty()) {
        gpsBins_ = out.binFreqs;
        acqSamplesPerCode_ = out.samplesPerCode;
        acqNonCoherent_ = out.nonCoherent;
        acqFftSize_ = out.fftSize;
        acqFftInternal_ = out.fftInternalSize;
    }
    acqStartSample_ = out.startSample;
    acqElapsed_ = out.elapsedSec;
    // The time of the first two searches goes to the log
    if (acqCycles_ < 2)
        log(QStringLiteral("%1 search took %2 s").arg(galileo ? "Galileo" : "GPS").arg(out.elapsedSec, 0, 'f', 2));
    ++acqCycles_;
    acqDirty_ = true;
}

// ---------------------------------------------------------------------------
// Recorder thread: the sample ring is its queue, so a slow disk never holds up the radio
// ---------------------------------------------------------------------------
void LiveEngine::recorderLoop()
{
    // Up to 2^18 samples (1 MiB) per write
    const int chunk = 1 << 18;
    std::vector<int16_t> buf(size_t(chunk) * 2);
    qint64 pos = 0;
    while (true) {
        const qint64 head = ring_->head();
        const qint64 oldest = ring_->oldest();
        // Samples that left the ring before they were written are skipped and counted
        if (pos < oldest) {
            recordDropped_.fetch_add(oldest - pos);
            pos = oldest;
        }
        // Caught up: end once the run is stopping or the input has ended, else wait 10 ms for more
        if (pos >= head) {
            if (stop_.load() || input_->finished()) break;
            QThread::msleep(10);
            continue;
        }
        // 4 bytes per sample: int16 I and Q, as the ring holds them
        const int n = ring_->readRaw(pos, int(std::min<qint64>(chunk, head - pos)), buf.data());
        if (n <= 0) continue;
        const qint64 bytes = qint64(n) * 4;
        if (recordFile_.write(reinterpret_cast<const char*>(buf.data()), bytes) != bytes) {
            log(QStringLiteral("Recording stopped: %1").arg(recordFile_.errorString()));
            return;
        }
        recordedBytes_.fetch_add(bytes);
        pos += n;
    }
}

// ---------------------------------------------------------------------------
// Pipeline thread
// ---------------------------------------------------------------------------
void LiveEngine::pipeline()
{
    QElapsedTimer tick;
    tick.start();
    qint64 lastPublish = 0;
    QString reason;
    while (!stop_.load()) {
        // A replay first goes where it was asked to, and pauses or plays on
        if (replay_) steerReplay();
        // New channels, then every channel towards the newest sample, by a slice of signal at a time
        const qint64 head = src_->numSamples();
        const bool ended = input_->finished();
        adoptAcquisitions();
        const bool behind = advanceChannels(head);
        // The input ended: by its failure, or (replay, GPSSim) at the end of its data. The channels first track
        // what is left.
        if (ended && !behind) {
            const QString why = input_->failure();
            reason = why.isEmpty() ? QStringLiteral("End of recording") : why;
            break;
        }
        // A replay told to wait at the end of its recording pauses there once every channel has got there. Only as
        // it gets there playing: paused at the end already, it is left alone, so that a Play asked for at this very
        // moment (paused_ false again) is still there for steerReplay() to find at the next pass.
        if (replay_ && holdAtEnd_ && !behind && head >= replay_->totalSamples() && !replay_->isPaused()) {
            replay_->setPaused(true);
            paused_ = true;
            log(QStringLiteral("End of the recording: paused there. Move the position back, play it again from the start, or stop"));
        }
        // After a move of the replay the receiver has arrived once it has channels and they have got to the new
        // place: worth a snapshot at once
        if (arriving_ && !behind && !channels_.empty()) {
            arriving_ = false;
            showSoon_ = true;
        }
        // Publish once per update period, and what a move of the replay did as soon as no channel is short of the
        // newest sample (a tenth of a second after the last snapshot at the earliest), so that the display follows a
        // move at once and not at the next update. A paused replay is published only while something still changes
        // (its channels catching up after a move, a search that ended), so that the display holds still. Between
        // updates, wait 5 ms for more samples, unless a channel has more to track already.
        const qint64 since = tick.elapsed() - lastPublish;
        const bool due = since >= updateMs_.load() || (showSoon_ && !behind && since >= kAfterMoveMs);
        if (due && (!replay_ || !replay_->isPaused() || displayState(head) != shown_)) {
            lastPublish = tick.elapsed();
            if (!behind) showSoon_ = false;
            publish(head, false);
        } else if (!behind) {
            QThread::msleep(5);
        }
    }
    // The last snapshot of the run (its status says it is no longer running), then the reason it ended
    publish(src_->numSamples(), true);
    if (reason.isEmpty()) reason = QStringLiteral("Stopped");
    log(QStringLiteral("Live finished: %1").arg(reason));
    running_ = false;
    emit finished(reason);
}

void LiveEngine::adoptAcquisitions()
{
    // Take the whole queue at once, so the lock is held only for a swap
    std::vector<AcqResult> found;
    {
        QMutexLocker lock(&acqMutex_);
        if (newlyAcquired_.empty()) return;
        found.swap(newlyAcquired_);
    }
    const bool cpx = src_->isComplex();
    for (const AcqResult& r : found) {
        // Skip a satellite that already has a channel, or whose constellation has all its channels
        const bool already = std::any_of(channels_.begin(), channels_.end(),
                                         [&r](const std::unique_ptr<Channel>& c) { return c->prn == r.prn; });
        if (already) continue;
        int used = 0;
        for (const auto& c : channels_) used += isGalileo(c->prn) == isGalileo(r.prn) && isGlonass(c->prn) == isGlonass(r.prn) ? 1 : 0;
        if (used >= s_.numChannels) continue;
        // Tracking starts at the code epoch the search found
        const qint64 startSample = r.startSample + r.codePhase;
        if (startSample < src_->oldestSample()) {                   // the data scrolled out while searching
            log(QStringLiteral("%1 was found too late to follow up: the search took longer than the %2 s sample buffer")
                    .arg(satName(r.prn)).arg(s_.live.ringSeconds));
            continue;
        }

        // The lowest free slot number (there is always one among size + 1)
        std::vector<char> taken(channels_.size() + 1, 0);
        for (const auto& c : channels_)
            if (size_t(c->slot) < taken.size()) taken[size_t(c->slot)] = 1;
        auto ch = std::make_unique<Channel>();
        ch->slot = int(std::find(taken.begin(), taken.end(), 0) - taken.begin());
        ch->prn = r.prn;
        ch->startSample = startSample;
        ch->data = std::make_unique<TrackingChannel>();
        ch->data->channel = ch->slot;
        ch->tracker = std::make_unique<ChannelTracker>(s_, r, startSample, cpx, *ch->data);
        ch->judgedTo = startSample;
        // A replayed channel can be taken back as far as its start
        if (replay_) ch->states.push_back(ch->tracker->state());
        log(QStringLiteral("Channel %1: tracking %2, Doppler %3 Hz, metric %4")
                .arg(ch->slot).arg(satName(r.prn)).arg(r.doppler, 0, 'f', 1).arg(r.metric, 0, 'f', 1));
        channels_.push_back(std::move(ch));
    }
    // Keep the channels in slot order, and tell the searches which satellites now have one
    std::sort(channels_.begin(), channels_.end(),
              [](const std::unique_ptr<Channel>& a, const std::unique_ptr<Channel>& b) { return a->slot < b->slot; });
    QMutexLocker lock(&acqMutex_);
    trackedSats_.clear();
    for (const auto& c : channels_) trackedSats_.append(c->prn);
}

bool LiveEngine::advanceChannels(qint64 head)
{
    if (channels_.empty()) return false;
    // One task per channel on the engine's own pool; each steps its channel one code period at a time until the
    // next period would need samples beyond head, or beyond a slice of signal from where the channel was.
    // blockingMap returns when every channel has got that far.
    std::vector<Channel*> list;
    list.reserve(channels_.size());
    for (const auto& c : channels_) list.push_back(c.get());
    const qint64 oldest = src_->oldestSample();
    const qint64 slice = qint64(kSliceSec * s_.samplingFreq);
    const bool keepStates = replay_ != nullptr;
    QtConcurrent::blockingMap(&pool_, list, [this, head, oldest, slice, keepStates](Channel* const& c) {
        c->behind = false;
        if (c->tracker->nextSample() < oldest) {
            c->outOfBuffer = true;                 // processing fell too far behind the radio
            return;
        }
        const qint64 was = c->tracker->nextSample();
        const qint64 upTo = std::min(head, was + slice);
        // Code periods between two kept states: kStateEverySec of signal
        const long long every = std::max(1, int(kStateEverySec * 1000.0) / c->data->periodMs);
        while (!stop_.load(std::memory_order_relaxed) && c->tracker->step(*src_, upTo))
            if (keepStates && c->tracker->epoch() % every == 0) c->states.push_back(c->tracker->state());
        // Short of the newest sample, and getting on: a channel that cannot step is not worth another pass at once
        c->behind = upTo < head && c->tracker->nextSample() > was;
    });
    return std::any_of(list.begin(), list.end(), [](const Channel* c) { return c->behind; });
}

// Drops channels that no longer follow a signal, and limits the history of the others
void LiveEngine::updateChannels(qint64 head)
{
    // Called once per update period, so each call adds about one period to a weak channel's time
    const double period = updateMs_.load() * 1e-3;
    for (auto& cp : channels_) {
        Channel& c = *cp;
        TrackingChannel& t = *c.data;
        const int n = int(t.IP.size());
        const int perSec = 1000 / t.periodMs;
        // Though no more than the signal the channel tracked since the last call: a paused replay brings none, and a
        // channel must not be lost for the time the replay stood still
        const qint64 at = c.tracker->nextSample();
        const double dt = std::clamp(double(at - c.judgedTo) / s_.samplingFreq, 0.0, period);
        c.judgedTo = at;
        // After the first 2 s: weak while the mean C/N0 or phase lock indicator over the last second is too low
        if (n > 2 * perSec) {
            double cn0 = 0, pli = 0;
            for (int i = n - perSec; i < n; ++i) { cn0 += t.cn0[size_t(i)]; pli += t.pli[size_t(i)]; }
            const bool weak = cn0 / perSec < kWeakCn0 || pli / perSec < pvt::kLivePhaseLock;
            c.weakSec = weak ? c.weakSec + dt : 0.0;
        }
        if (c.weakSec >= kLostAfterSec) {
            log(QStringLiteral("Channel %1: lost %2").arg(c.slot).arg(satName(c.prn)));
            c.remove = true;
        }
        if (c.outOfBuffer) {
            log(QStringLiteral("Channel %1: %2 fell behind the sample buffer").arg(c.slot).arg(satName(c.prn)));
            c.remove = true;
        }
        // Keep windowSeconds of history, trimmed once 10 s more have gathered rather than at every update. The loop
        // states from before the history kept go with it: the channel cannot be taken back that far any more.
        const int keep = s_.live.windowSeconds * perSec;
        if (n > keep + 10 * perSec) {
            t.trimFront(n - keep);
            c.trimmed += n - keep;
            const auto kept = std::find_if(c.states.begin(), c.states.end(),
                                           [&c](const ChannelTracker::State& st) { return st.epoch >= c.trimmed; });
            c.states.erase(c.states.begin(), kept);
        }
    }
    // Remove the channels marked here or by publish(), and tell the searches. Those of a replay are kept aside: moved
    // back to before one was dropped, the replay has it again.
    bool gone = false;
    for (auto it = channels_.begin(); it != channels_.end();) {
        if (!(*it)->remove) {
            ++it;
            continue;
        }
        if (replay_) {
            (*it)->droppedAt = (*it)->tracker->nextSample();
            retired_.push_back(std::move(*it));
        }
        it = channels_.erase(it);
        gone = true;
    }
    if (gone) {
        searchNow_ = true;                     // it may be back already, or be replaced by another satellite
        QMutexLocker lock(&acqMutex_);
        trackedSats_.clear();
        for (const auto& c : channels_) trackedSats_.append(c->prn);
    }
    // A channel dropped longer ago than any history reaches back (the window and the 10 s that gather before a
    // trim) cannot come back
    const qint64 reach = qint64((s_.live.windowSeconds + 10) * s_.samplingFreq);
    retired_.erase(std::remove_if(retired_.begin(), retired_.end(),
                                  [head, reach](const std::unique_ptr<Channel>& c) { return c->droppedAt + reach < head; }),
                   retired_.end());
}

// ---------------------------------------------------------------------------
// Pipeline thread: pausing and moving a replay
// ---------------------------------------------------------------------------
void LiveEngine::steerReplay()
{
    // ---- pause and play. Played on from the end of its recording, a replay that waits there starts again.
    const bool paused = paused_.load();
    if (replay_->isPaused() != paused) {
        if (!paused && holdAtEnd_ && replay_->position() >= replay_->totalSamples()) moveTo(0);
        replay_->setPaused(paused);
        log(QStringLiteral("Replay %1 %2 s").arg(paused ? "paused at" : "playing on from")
                .arg(double(replay_->position()) / s_.samplingFreq, 0, 'f', 1));
    }
    // ---- then the newest move asked for since the last pass. After the pause, so that a replay paused and moved in
    // one go stands exactly at the place asked for, and a move asked for with Play at the end is the one made.
    qint64 target = -1;
    {
        QMutexLocker lock(&seekMutex_);
        if (seekPending_) {
            seekPending_ = false;
            target = seekTarget_;
            seeksDone_ = seeksAsked_;
        }
    }
    if (target >= 0) moveTo(target);
}

void LiveEngine::moveTo(qint64 target)
{
    const double fs = s_.samplingFreq;
    target = std::clamp<qint64>(target, 0, replay_->totalSamples());
    // From now until the channels are there the receiver is on its way; what the move did is shown as soon as can be
    arriving_ = true;
    showSoon_ = true;
    // Has anything tracked beyond the new place, or been dropped beyond it? Then the receiver has to go back. It can
    // take along the channels that were tracking at the new place; with none of those, going back would leave it
    // with nothing, so it starts again with a run-up instead.
    bool beyond = false;
    int there = 0;
    qint64 slowest = src_->numSamples();
    for (const auto& c : channels_) {
        beyond = beyond || c->tracker->nextSample() > target;
        there += c->startSample <= target ? 1 : 0;
        slowest = std::min(slowest, c->tracker->nextSample());
    }
    for (const auto& c : retired_) {
        const bool was = c->startSample <= target && c->droppedAt > target;
        beyond = beyond || was;
        there += was ? 1 : 0;
    }

    if (beyond && there > 0 && canRewind(target)) {
        rewindTo(target);
        log(QStringLiteral("Replay moved back to %1 s: %2 channels taken back").arg(double(target) / fs, 0, 'f', 1).arg(channels_.size()));
    } else if (!beyond && !channels_.empty() && target - slowest <= qint64(kTrackThroughSec * fs)) {
        // Forwards, or back to a place the channels have not reached yet: they track on to it. Only the limit of
        // the visible samples moves; a search in progress stays good, as its satellites catch up like the rest.
        replay_->seek(target);
        lastTickNs_ = 0;
        log(QStringLiteral("Replay moved to %1 s: the channels track on to it").arg(double(target) / fs, 0, 'f', 1));
    } else {
        // Too far to track through or to go back over, or there are no channels to keep
        restartAt(target);
        log(QStringLiteral("Replay moved to %1 s: starting again from %2 s")
                .arg(double(target) / fs, 0, 'f', 1)
                .arg(double(std::max<qint64>(0, target - qint64(kRunUpSec * fs))) / fs, 0, 'f', 1));
    }
}

bool LiveEngine::canRewind(qint64 target) const
{
    const qint64 runUp = target - qint64(kRunUpSec * s_.samplingFreq);
    const auto can = [target, runUp](const Channel& c) {
        // A loop state from the new place or before
        if (c.states.empty() || c.states.front().pos > target) return false;
        // And the history from the run-up on: all of it if nothing was trimmed yet
        return c.trimmed == 0 || c.data->blockStart.empty() || c.data->blockStart.front() <= runUp;
    };
    // Only the channels that were tracking at the new place matter: those that started later go, and those that
    // have not reached it yet stay as they are
    for (const auto& c : channels_)
        if (c->startSample <= target && c->tracker->nextSample() > target && !can(*c)) return false;
    for (const auto& c : retired_)
        if (c->startSample <= target && c->droppedAt > target && !can(*c)) return false;
    return true;
}

void LiveEngine::rewindTo(qint64 target)
{
    // Takes one channel back to its last loop state at or before the new place (canRewind() saw that it has one);
    // advanceChannels() then tracks the rest again, half a second of signal at most
    const auto back = [target](Channel& c) {
        auto it = std::upper_bound(c.states.begin(), c.states.end(), target,
                                   [](qint64 t, const ChannelTracker::State& st) { return t < st.pos; });
        --it;
        c.tracker->restore(*it, int(it->epoch - c.trimmed));
        c.states.erase(it + 1, c.states.end());
        c.judgedTo = it->pos;
        c.weakSec = 0;
        c.outOfBuffer = c.remove = c.behind = false;
    };
    // ---- the channels there are: those that started after the new place go, those beyond it go back
    channels_.erase(std::remove_if(channels_.begin(), channels_.end(),
                                   [target](const std::unique_ptr<Channel>& c) { return c->startSample > target; }),
                    channels_.end());
    for (auto& c : channels_)
        if (c->tracker->nextSample() > target) back(*c);
    // ---- the channels dropped since: one dropped beyond the new place was tracking there, and comes back
    for (auto it = retired_.begin(); it != retired_.end();) {
        Channel& c = **it;
        if (c.startSample <= target && c.droppedAt <= target) {     // dropped before the new place: stays dropped
            ++it;
            continue;
        }
        if (c.startSample <= target) {
            back(c);
            // Its satellite may have been found again just before it was dropped, and its slot given away since
            channels_.erase(std::remove_if(channels_.begin(), channels_.end(),
                                           [&c](const std::unique_ptr<Channel>& o) { return o->prn == c.prn; }),
                            channels_.end());
            std::vector<char> taken(channels_.size() + 1, 0);
            for (const auto& o : channels_)
                if (size_t(o->slot) < taken.size()) taken[size_t(o->slot)] = 1;
            if (size_t(c.slot) >= taken.size() || taken[size_t(c.slot)]) {
                c.slot = int(std::find(taken.begin(), taken.end(), 0) - taken.begin());
                c.data->channel = c.slot;
            }
            channels_.push_back(std::move(*it));
        }
        it = retired_.erase(it);                                    // back in use, or not yet started at the new place
    }
    std::sort(channels_.begin(), channels_.end(),
              [](const std::unique_ptr<Channel>& a, const std::unique_ptr<Channel>& b) { return a->slot < b->slot; });
    // ---- the rest of the receiver follows. The channels kept their history, so the solver goes on from its grid.
    redirectSearches(-1);
    solver_.moveTo(double(target), -1.0, s_, pvt_);
    replay_->seek(target);
    lastTickNs_ = 0;                           // the rate measurement starts anew: the position jumped
}

void LiveEngine::restartAt(qint64 target)
{
    // New channels from a run-up before the new place: the next round of searches looks there instead of at the
    // newest samples, and the channels it starts then track up to the new place
    const qint64 from = std::max<qint64>(0, target - qint64(kRunUpSec * s_.samplingFreq));
    channels_.clear();
    retired_.clear();
    redirectSearches(from);
    solver_.moveTo(double(target), double(from), s_, pvt_);
    replay_->seek(target);
    lastTickNs_ = 0;
}

void LiveEngine::redirectSearches(qint64 from)
{
    QMutexLocker lock(&acqMutex_);
    // Whatever a search found or is finding belongs to the old place: the new era tells it so
    ++searchEra_;
    const bool queued = !newlyAcquired_.empty();
    newlyAcquired_.clear();
    trackedSats_.clear();
    for (const auto& c : channels_) trackedSats_.append(c->prn);
    searchFrom_ = from;
    searchCancel_ = true;
    // Satellites found but not yet given a channel are looked for again, and so is everything after a restart. A
    // search still running asks for the next one itself when it sees the new era.
    if (queued || from >= 0) searchNow_ = true;
}

quint64 LiveEngine::displayState(qint64 head)
{
    // The values a snapshot depends on, mixed into one number (FNV-1a over 64-bit words)
    quint64 h = 1469598103934665603ull;
    const auto mix = [&h](quint64 v) { h = (h ^ v) * 1099511628211ull; };
    mix(quint64(head));
    mix(quint64(channels_.size()));
    for (const auto& c : channels_) {
        mix(quint64(c->prn));
        mix(quint64(c->tracker->nextSample()));
    }
    mix(quint64(seeksDone_));
    mix(arriving_ ? 1 : 0);
    mix(replay_ && replay_->isPaused() ? 1 : 0);
    // Search results not shown yet count as a change
    QMutexLocker lock(&acqMutex_);
    mix(quint64(acqCycles_));
    mix(acqDirty_ ? 1 : 0);
    return h;
}

void LiveEngine::measureLevel(qint64 head, LiveStatus& st)
{
    // The newest 20 ms, or what the ring holds if less
    const int n = int(std::min<qint64>(head - src_->oldestSample(), qint64(s_.samplingFreq * 0.02)));
    if (n <= 0) return;
    std::vector<float> a(static_cast<size_t>(n)), b(static_cast<size_t>(n));
    const int got = src_->read(head - n, n, a.data(), b.data());
    if (got <= 0) return;
    // Without the DC offset, which says nothing about the signal: a HackRF's alone looks like a sound level
    double meanA = 0, meanB = 0;
    for (int i = 0; i < got; ++i) {
        meanA += a[size_t(i)];
        meanB += b[size_t(i)];
    }
    meanA /= got;
    meanB /= got;
    // Power of I and Q about their means; a sample counts as clipped when I or Q reaches 32000 of the 32767 counts
    double p = 0;
    int clip = 0;
    for (int i = 0; i < got; ++i) {
        const double x = a[size_t(i)] - meanA, y = b[size_t(i)] - meanB;
        p += x * x + y * y;
        if (std::fabs(a[size_t(i)]) >= 32000.0f || std::fabs(b[size_t(i)]) >= 32000.0f) ++clip;
    }
    // RMS in counts, and in dB relative to full scale (32768); -120 dBFS for no signal at all
    st.levelRms = std::sqrt(p / got);
    st.levelDbfs = st.levelRms > 0 ? 20.0 * std::log10(st.levelRms / 32768.0) : -120.0;
    // Satellites sit below the noise, so it has to span a few steps of the converter: about 4 per rail
    // (an RMS of 4 * sqrt(2) steps of I and Q together, against 2^(bits - 1) steps to full scale: -27 dBFS at 8 bits)
    st.lowDbfs = input_ ? 20.0 * std::log10(4.0 * std::sqrt(2.0) / double(1 << (input_->info().bits - 1))) : -65.0;
    st.clipPercent = 100.0 * clip / got;
}

void LiveEngine::publish(qint64 head, bool last)
{
    updateChannels(head);

    // ---- a copy of the tracking window, on which everything below works
    LiveSnapshot snap;
    snap.samplingFreq = s_.samplingFreq;
    snap.ifFreq = s_.ifFreq;
    snap.trk.reserve(channels_.size());
    for (const auto& c : channels_) {
        snap.trk.push_back(*c->data);
        snap.trk.back().summarise(s_);
        snap.trk.back().status = QStringLiteral("Tracking");
    }

    // ---- navigation data
    // Every channel's window decoded in parallel on the engine's pool; the data common to all satellites is merged
    // into what earlier updates found, as the rolling window no longer holds it all
    std::vector<int> idx(snap.trk.size());
    for (size_t i = 0; i < idx.size(); ++i) idx[i] = int(i);
    snap.nav.assign(snap.trk.size(), NavChannel());
    QtConcurrent::blockingMap(&pool_, idx, [&](const int& i) { snap.nav[size_t(i)] = nav::decodeChannel(snap.trk[size_t(i)], s_); });
    GlobalNavData fresh;
    nav::collectGlobal(snap.nav, fresh);
    nav::mergeGlobal(fresh, gnav_);

    // ---- one status row per channel (snap.trk[i] is channels_[i])
    snap.channels.resize(snap.trk.size());
    double commonSum = 0;
    int commonCnt = 0;
    for (size_t i = 0; i < snap.trk.size(); ++i) {
        const TrackingChannel& t = snap.trk[i];
        NavChannel& n = snap.nav[i];
        LiveChannelStatus& cs = snap.channels[i];
        cs.channel = t.channel;
        cs.prn = t.prn;
        cs.ageSec = double(channels_[i]->tracker->nextSample() - channels_[i]->startSample) / s_.samplingFreq;
        cs.atSec = double(channels_[i]->tracker->nextSample()) / s_.samplingFreq;
        if (t.numMs > 0) {
            cs.cn0 = t.cn0.back();
            cs.doppler = t.carrFreq.back() - s_.carrierIf(t.prn);
            cs.pli = t.pli.back();
        }
        // A satellite picked up again does not have to wait a whole frame for its orbit
        // (a fresh, consistent ephemeris goes into the cache; a channel that knows the time but has no complete
        // ephemeris of its own takes the cached one)
        if (n.eph.complete() && n.eph.consistent()) {
            ephCache_[t.prn] = n.eph;
        } else if (n.timingValid) {
            const auto it = ephCache_.find(t.prn);
            if (it != ephCache_.end()) {
                n.eph = it->second;
                cs.cachedEphemeris = true;
            }
        }
        cs.ephemeris = n.eph.complete();
        // GPS counts words: 10 make a subframe. Galileo words and GLONASS strings count one each.
        cs.subframes = n.parityOkWords / (isGalileo(t.prn) || isGlonass(t.prn) ? 1 : 10);
        // The furthest stage the channel has reached; the first 1.5 s are the loops' pull-in
        if (cs.ageSec < 1.5) cs.state = QStringLiteral("Pull-in");
        else if (!n.bitSyncOk) cs.state = QStringLiteral("Bit sync");
        else if (!n.timingValid) cs.state = QStringLiteral("Finding frame");
        else if (!n.eph.complete()) cs.state = QStringLiteral("Collecting orbit");
        else cs.state = QStringLiteral("Ready");

        // Decoded data passing its check is what proves a channel follows the right signal
        // (verifiedMs holds tracking indices, of periodMs each; the channel is removed at the next update)
        const double lastOk = n.verifiedMs.empty() ? -1.0 : n.verifiedMs.back();
        const double unverified = (t.numMs - 1 - lastOk) * t.periodMs * 1e-3;
        if (cs.ageSec > kUnverifiedSec && unverified > kUnverifiedSec) {
            log(QStringLiteral("Channel %1: dropping %2, no verified data for %3 s").arg(t.channel).arg(satName(t.prn)).arg(unverified, 0, 'f', 0));
            channels_[i]->remove = true;
        }
        // GPS channels with bit sync contribute to the Doppler they all share
        if (!isGalileo(t.prn) && !isGlonass(t.prn) && t.numMs > 0 && n.bitSyncOk) {
            commonSum += cs.doppler;
            ++commonCnt;
        }
    }

    // ---- position
    // The solver adds the epochs that became available and keeps historySeconds of fixes (one per navSolPeriodMs)
    const double nav0 = std::max(1, s_.navSolPeriodMs) * 1e-3;
    solver_.update(snap.trk, snap.nav, gnav_, s_, int(s_.live.historySeconds / nav0), pvt_);
    if (ttff_ < 0 && pvt_.nValid > 0) {
        ttff_ = double(head) / s_.samplingFreq;
        log(QStringLiteral("First fix after %1 s of signal").arg(ttff_, 0, 'f', 1));
    }

    // ---- status
    LiveStatus& st = snap.status;
    st.running = !last;
    st.source = input_->info().description;
    st.sampleRate = s_.samplingFreq;
    st.centerFreq = input_->info().centerFreq;
    st.gainDb = input_->info().gainDb;
    st.samples = head;
    st.streamSec = double(head) / s_.samplingFreq;
    st.overflows = input_->overflows();
    st.lostSamples = input_->lostSamples();
    // How far the slowest channel is behind the newest sample, in ms and as a share of the ring
    qint64 slowest = head;
    for (const auto& c : channels_) slowest = std::min(slowest, c->tracker->nextSample());
    st.lagMs = double(head - slowest) / s_.samplingFreq * 1000.0;
    st.bufferUsed = ring_ ? double(head - slowest) / double(ring_->capacity()) : 0.0;
    measureLevel(head, st);
    if (!ring_) st.levelDbfs = 0;                  // a recording has no absolute scale
    st.channels = int(channels_.size());
    st.usable = int(pvt_.usableChannels.size());
    st.haveFix = pvt_.nValid > 0;
    st.ttffSec = ttff_;
    st.recordFile = recordFile_.isOpen() ? recordFile_.fileName() : QString();
    st.recordedBytes = recordedBytes_.load();
    // A replay: where it is in its recording, and which move this snapshot follows
    if (replay_) {
        st.replay = true;
        st.paused = replay_->isPaused();
        st.atEnd = head >= replay_->totalSamples();
        st.totalSec = double(replay_->totalSamples()) / s_.samplingFreq;
        st.seeksDone = seeksDone_;
        st.arriving = arriving_;
    }

    // The rate samples really arrive at: samples since the last update over the time since then, smoothed
    // (each update weighs 0.2)
    // Not across a move of the replay, which is no arrival of samples (moveTo() sets lastTickNs_ to 0)
    const qint64 t = rateClock_.nsecsElapsed();
    if (lastTickNs_ > 0 && t > lastTickNs_) {
        const double rate = double(head - lastHead_) / (double(t - lastTickNs_) * 1e-9);
        measuredRate_ = measuredRate_ > 0 ? 0.8 * measuredRate_ + 0.2 * rate : rate;
    }
    lastTickNs_ = t;
    lastHead_ = head;
    st.measuredRate = measuredRate_;

    // ---- the Doppler all satellites share gives the Galileo search a starting point
    // Under the same lock, the search counters, and the search results when they changed since the last snapshot
    {
        QMutexLocker lock(&acqMutex_);
        if (commonCnt > 0) {
            commonDoppler_ = commonSum / commonCnt;
            haveCommonDoppler_ = true;
        }
        st.acqCycles = acqCycles_;
        st.lastAcqSec = acqElapsed_;
        if (acqDirty_) {
            acqDirty_ = false;
            snap.hasAcq = true;
            snap.acq.binFreqs = gpsBins_;
            snap.acq.samplesPerCode = acqSamplesPerCode_;
            snap.acq.nonCoherent = acqNonCoherent_;
            snap.acq.fftSize = acqFftSize_;
            snap.acq.fftInternalSize = acqFftInternal_;
            snap.acq.startSample = acqStartSample_;
            snap.acq.elapsedSec = acqElapsed_;
            snap.acq.results.reserve(acqBySat_.size());
            for (const auto& kv : acqBySat_) snap.acq.results.push_back(kv.second);
        }
    }

    // ---- hand-off: the snapshot replaces any not taken yet, and snapshotReady() goes out after the lock is released
    snap.gnav = gnav_;
    snap.pvt = pvt_;
    snap.stage = pvt_.nValid > 0 ? Receiver::StageSolved
                 : !snap.nav.empty() ? Receiver::StageDecoded
                 : st.acqCycles > 0 ? Receiver::StageAcquired : Receiver::StageNone;
    {
        QMutexLocker lock(&snapMutex_);
        const bool keepAcq = haveLatest_ && latest_.hasAcq && !snap.hasAcq;
        if (keepAcq) {                  // the display has not taken the previous one yet
            snap.acq = std::move(latest_.acq);
            snap.hasAcq = true;
        }
        latest_ = std::move(snap);
        haveLatest_ = true;
    }
    // What this snapshot shows, for the pipeline to tell when a paused replay has something new (updateChannels()
    // above may have dropped channels, so it is taken now)
    shown_ = displayState(head);
    emit snapshotReady();
}

} // namespace gnss
