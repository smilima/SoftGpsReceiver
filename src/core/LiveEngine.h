/// @file LiveEngine.h
/// @brief The real-time receiver: acquisition, tracking, decoding and position on samples as they arrive.
///
/// LiveEngine runs the receiver's algorithms on a live stream: a radio, the GPSSim simulator, or a recording replayed
/// at its real rate (see LiveInput.h). MainWindow and the command-line program (gnss_cli) each own one. They
/// call start() and stop(), and on snapshotReady() take the newest LiveSnapshot with takeSnapshot() and pass it to
/// Receiver::applyLiveSnapshot(), after which the pages show it like the results of a recording.
///
/// Threads, all started by start() and joined by stop():
/// - input: the LiveInput's own thread writes the radio's samples into the LiveRing that the SignalSource reads.
/// - acquisition (acquisitionLoop(), low priority): searches for satellites without a channel, at the start, every
///   LiveSettings::acqIntervalSec and as soon as a channel is dropped, and queues what it finds.
/// - pipeline (pipeline(), high priority): turns queued acquisitions into channels, advances every channel to the
///   newest sample on the engine's own thread pool, and once per update period decodes the rolling window, extends
///   the position solution and publishes a snapshot.
/// - recorder (recorderLoop(), only when recording): copies the ring to a file.
///
/// Snapshot hand-off: publish() builds a LiveSnapshot that shares nothing with the running engine, moves it into
/// latest_ under snapMutex_ and emits snapshotReady(); takeSnapshot() moves it out under the same mutex. The
/// pipeline and acquisition threads exchange search requests and results under acqMutex_. While a run lasts, the
/// thread that called start() keeps one processor to itself (CoreReservation), so the window stays responsive.
///
/// A replayed recording can also be paused and moved to another place while it runs (setPaused(), seek()), which a
/// radio cannot. The pipeline thread carries both out between two passes of its loop, so that the channels, the
/// searches and the position solution go to the new place together with the replay: see seek().
#pragma once

#include "Acquisition.h"
#include "CoreReservation.h"
#include "LiveInput.h"
#include "NavMessage.h"
#include "Pvt.h"
#include "Settings.h"
#include "SignalSource.h"
#include "Tracking.h"

#include <QElapsedTimer>
#include <QFile>
#include <QMutex>
#include <QObject>
#include <QString>
#include <QThreadPool>
#include <QVector>
#include <atomic>
#include <map>
#include <memory>
#include <vector>

class QThread;

namespace gnss {

/// The state of one tracking channel at the time of a snapshot: one row of the Live page's channel table.
/// Built by LiveEngine::publish() on the pipeline thread.
struct LiveChannelStatus
{
    int channel = 0;             ///< channel number (the slot it was given when it started)
    int prn = 0;                 ///< satellite id: GPS PRN, or a Galileo or GLONASS id (see Constants.h)
    QString state;               ///< "Pull-in", "Bit sync", "Finding frame", "Collecting orbit" or "Ready"
    double cn0 = 0;              ///< dB-Hz, newest C/N0 estimate
    double doppler = 0;          ///< Hz, newest carrier frequency minus the satellite's nominal IF
    double pli = 0;              ///< newest phase lock indicator (TrackingChannel::pli)
    double ageSec = 0;           ///< seconds of signal tracked since the channel started
    double atSec = 0;            ///< stream time the channel has tracked to (s): its next sample over the sample rate
    int subframes = 0;           ///< GPS subframes or Galileo words that passed their check (GLONASS: strings)
    bool ephemeris = false;      ///< a complete ephemeris is available, decoded or from the cache
    bool cachedEphemeris = false;   ///< the ephemeris comes from the cache, decoded by an earlier channel
};

/// The state of the radio and of the receiver as a whole at the time of a snapshot: the Live page shows it, the
/// command-line program prints it. Built by LiveEngine::publish() on the pipeline thread.
struct LiveStatus
{
    bool running = false;        ///< false in the last snapshot of a run
    QString source;              ///< the input's one-line description (LiveInputInfo::description)
    QString message;             ///< not filled by LiveEngine
    /// The input's sample rate (Hz), tuned frequency (Hz; 0 for a replay) and gain (dB), from LiveInputInfo
    ///@{
    double sampleRate = 0, centerFreq = 0, gainDb = 0;
    ///@}
    /// seconds of signal received; for a replay, its position in the recording, which pausing holds and seek() moves
    double streamSec = 0;
    double measuredRate = 0;     ///< samples per second actually arriving (smoothed from one update to the next)
    qint64 samples = 0;          ///< samples received since the start; for a replay, its position in samples
    /// Overflows the device reported, and samples lost on the way (replaced by zeros)
    ///@{
    qint64 overflows = 0, lostSamples = 0;
    ///@}
    double lagMs = 0;            ///< how far the slowest channel is behind the newest sample
    double bufferUsed = 0;       ///< the same as a fraction of the sample buffer (0..1); 0 for a replay
    double levelRms = 0;         ///< sample RMS in ADC counts, without the DC offset (on the samples' int16 scale)
    /// dBFS, levelRms relative to 32768. Only for a radio (or the GPSSim stream); 0 for a replay, whose samples have no
    /// absolute scale
    double levelDbfs = 0;
    double lowDbfs = -65.0;      ///< dBFS: below this the noise spans too few steps of the radio's converter
    double clipPercent = 0;      ///< % of the newest 20 ms of samples with I or Q at +/-32000 counts or beyond
    int acqCycles = 0;           ///< searches completed (each GPS, Galileo or GLONASS search counts one)
    double lastAcqSec = 0;       ///< seconds the last GPS or Galileo search took
    /// Channels tracking, and channels the position solution can use (PvtOutput::usableChannels)
    ///@{
    int channels = 0, usable = 0;
    ///@}
    bool haveFix = false;        ///< at least one valid position so far
    double ttffSec = -1;         ///< stream time of the first fix
    QString recordFile;          ///< path of the recording; empty when not recording
    qint64 recordedBytes = 0;    ///< bytes written to the recording
    bool replay = false;         ///< the input replays a recording, which can be paused and moved (LiveEngine::seek())
    bool paused = false;         ///< replay: paused where it is
    bool atEnd = false;          ///< replay: at the end of the recording
    double totalSec = 0;         ///< replay: length of the recording (s); 0 for a stream
    /// replay: number of the last LiveEngine::seek() this snapshot follows; with it equal to the newest number the
    /// caller got, the snapshot shows the place asked for and not one from before the move
    int seeksDone = 0;
    /// replay: the receiver is still on its way to the place it was last moved to: it has no channels yet, or they
    /// are tracking up to it and lagMs says how far they have to go
    bool arriving = false;
};

/// A consistent view of the receiver, handed to the display. Nothing in it is shared with the running engine.
///
/// LiveEngine::publish() builds one on the pipeline thread once per update period; the GUI (or command-line)
/// thread moves it out with LiveEngine::takeSnapshot() and passes it to Receiver::applyLiveSnapshot(). A snapshot
/// not taken before the next is published is replaced, except for its acquisition results, which are carried over.
struct LiveSnapshot
{
    /// Sample rate and IF (Hz) the receiver runs with
    ///@{
    double samplingFreq = 0, ifFreq = 0;
    ///@}
    bool hasAcq = false;         ///< acquisition results are large: only present when they changed
    AcquisitionOutput acq;       ///< newest search result of every satellite searched; valid when hasAcq
    std::vector<TrackingChannel> trk;          ///< copy of every channel's tracking window (the last windowSeconds)
    std::vector<NavChannel> nav;               ///< navigation data decoded from trk, one per channel
    GlobalNavData gnav;          ///< data common to all satellites, merged over the whole run
    PvtOutput pvt;               ///< the position solutions of the run (the last historySeconds)
    std::vector<LiveChannelStatus> channels;   ///< one row per channel, in the order of trk
    LiveStatus status;           ///< the radio and the receiver as a whole
    /// A Receiver::Stage: StageSolved once there is a fix, else StageDecoded once there are channels, else
    /// StageAcquired after a search, else StageNone
    int stage = 0;
};

/// The real-time receiver. Three kinds of thread cooperate:
/// - input: receives samples (LiveInput)
/// - acquisition: repeatedly searches for satellites without a channel
/// - pipeline: advances every channel to the newest sample and, once per update period, decodes the rolling window
///   of tracking data, extends the position solution and publishes a snapshot
///
/// When recording, a fourth thread copies the sample ring to disk.
///
/// Channels start from an acquisition result and end when they lose the signal or stop producing verified data, so the
/// receiver follows the sky as satellites rise and set.
///
/// Who touches what:
/// - The controlling thread (MainWindow's GUI thread, or the command-line program's main thread) calls start(),
///   stop(), release(), setUpdatePeriod(), isRunning(), takeSnapshot() and, for a replay, setHoldAtEnd(),
///   setPaused() and seek(). Apart from the atomics, start(), stop() and release() change members only while no
///   worker thread runs: start() before it creates them, stop() after joining them.
/// - s_, src_, input_, replay_, holdAtEnd_ and ring_ are set by start() before the threads start, and only read
///   until they are joined.
/// - The pipeline thread alone uses channels_, retired_, gnav_, pvt_, solver_, ephCache_, ttff_, seeksDone_,
///   arriving_, showSoon_, shown_ and the rate measurement (lastHead_, lastTickNs_, rateClock_, measuredRate_); the threads of pool_ step
///   the channels for it.
/// - The acquisition thread and the pipeline share trackedSats_ to acqDirty_ under acqMutex_.
/// - The pipeline and the controlling thread share latest_ and haveLatest_ under snapMutex_, and the move asked for
///   (seekPending_, seekTarget_, seeksAsked_) under seekMutex_.
/// - The recorder thread alone writes recordFile_; the pipeline reads its name and recordedBytes_.
/// - Atomics: stop_ (controlling thread to all workers), searchCancel_ (the cancel flag of a search: set by stop()
///   and by a move of the replay), running_, searchNow_ (pipeline to acquisition), updateMs_ (controlling thread to
///   pipeline), paused_ (controlling thread to pipeline, and back at the end of a recording), recordedBytes_ and
///   recordDropped_ (recorder).
class LiveEngine : public QObject
{
    Q_OBJECT
public:
    /// Creates an idle engine.
    explicit LiveEngine(QObject* parent = nullptr);
    /// Stops a run in progress, joining every thread.
    ~LiveEngine() override;

    /// Starts a live run: opens the input chosen in settings.live.source, creates the sample ring for it, opens the
    /// recording if one is wanted, starts the input, reserves a processor for the calling thread and starts the
    /// pipeline, acquisition and (when recording) recorder threads.
    ///
    /// 'source' is switched to the live stream (or to paced reading of the open file) and is read by the
    /// engine until stop(). Any thread may read it at the same time.
    /// @param settings receiver settings; the engine keeps a copy, adapted to the input (sample rate, IF, format,
    ///        a tracking window of at least 36 s, GPS only below 4 MS/s)
    /// @param source the receiver's sample source; not owned, must outlive the run. For a radio or GPSSim it is
    ///        attached to the new ring (which closes the file it had open); for a replay it must hold the recording.
    /// @param error receives the reason when the run cannot start; may be null
    /// @return false if a run is in progress, or the input could not be opened or started
    /// @note Call from the controlling thread. After a run that ended by itself, call stop() first: start() refuses
    ///       only while running, and the threads of the ended run are joined by stop().
    bool start(const ReceiverSettings& settings, SignalSource* source, QString* error);
    /// Ends the run: sets the stop flag and joins the pipeline and acquisition threads (the pipeline publishes a last
    /// snapshot and emits finished() as it ends), stops the input, joins the recorder once it has written what the ring
    /// still holds, then destroys the input, closes the recording and frees the reserved processor. The sample ring and
    /// the results stay until release() or the next start(). Safe to call when no run is in progress, and more than
    /// once.
    /// @note Blocks until the threads end; a search in progress is cancelled through the stop flag.
    void stop();
    /// Stops, and frees the sample buffer and everything kept from the last run, which otherwise stay until the next
    /// start(). The SignalSource holds the ring too, until it is closed. MainWindow calls it when it closes the stream
    /// or recording.
    void release();
    /// Returns whether a run is in progress: from a successful start() until the pipeline ends or stop() returns.
    bool isRunning() const { return running_.load(); }
    /// How often the position is solved and a snapshot published (Settings > Live, Update every). Takes effect at
    /// once, also while running; start() sets it from the settings.
    /// @param ms update period in milliseconds; values below 50 become 50
    /// @note Any thread: the period is atomic.
    void setUpdatePeriod(int ms) { updateMs_.store(ms < 50 ? 50 : ms); }

    /// Returns whether the run in progress replays a recording, which can be paused and moved. False for a radio or
    /// GPSSim's stream, and once stop() has returned.
    /// @note Controlling thread.
    bool isReplay() const { return replay_ != nullptr; }
    /// Returns the length of the recording being replayed, in seconds; 0 when the run is not a replay.
    /// @note Controlling thread.
    double replayLength() const;
    /// Chooses what a replay does at the end of its recording: end the run with "End of recording" (the default, and
    /// what the command-line program wants), or pause there with the run still going, so that the replay can be
    /// moved back or played again from the start. Applies to the runs started after the call.
    /// @param hold true to pause at the end
    /// @note Controlling thread, while no run is in progress.
    void setHoldAtEnd(bool hold) { holdAtEnd_ = hold; }
    /// Pauses a replay where it is, or lets it play on. Paused, no more of the recording arrives: the channels stop at
    /// the newest sample, the searches wait, and snapshots come only when something still changes (channels catching
    /// up after a move, a search that ends), so the display holds still. Playing on from the end of the recording
    /// starts it again from the beginning. Ignored unless the run is a replay.
    /// @param paused true to pause, false to play
    /// @note Controlling thread. The pipeline thread acts on it at its next pass, within a few milliseconds.
    void setPaused(bool paused);
    /// Returns whether the replay is paused: by setPaused(), or by reaching the end of the recording when told to
    /// pause there (setHoldAtEnd()). False when the run is not a replay.
    /// @note Controlling thread.
    bool isPaused() const { return replay_ != nullptr && paused_.load(); }
    /// Moves a replay to another place in its recording, forwards or backwards, playing or paused. The pipeline
    /// thread carries it out at its next pass, in the way that keeps most of what the receiver knows:
    /// - forwards by up to a minute: the channels track on through to the new place, faster than real time, so
    ///   nothing is lost;
    /// - backwards within the tracking history, less the run-up below, to a place where a channel was tracking:
    ///   every channel goes back to the loop state it had there (one is kept every half second) and tracks the rest
    ///   again, which gives the same results as the first time. Channels that started later go, and channels dropped
    ///   since come back;
    /// - anywhere else: the receiver starts again 36 s before the new place (a whole GPS frame) and tracks up to it,
    ///   so that it arrives with channels that have their bit and frame timing, and the fixes begin at once where
    ///   the satellites' orbits are remembered from before.
    ///
    /// In every case the orbits already decoded are kept, the position solutions before the new place stay and those
    /// from it on are dropped, and a search in progress is cancelled, as it looked at the old place. While the
    /// channels catch up, snapshots keep coming, and one more comes as soon as they have arrived, so the display
    /// follows the move. Ignored unless the run is a replay.
    /// When several moves are asked for before the pipeline gets to them, only the newest is made.
    /// @param seconds the new position, in seconds from the start of the recording; brought into its length
    /// @return the number of this move, counted from 1 in each run: LiveStatus::seeksDone reaches it once a snapshot
    ///         follows the move. 0 when the run is not a replay.
    /// @note Controlling thread.
    int seek(double seconds);

    /// Latest snapshot, if there is a new one: moves it into 'out' and leaves none behind, so each is taken once.
    /// @param out receives the snapshot, replacing what it held
    /// @return false, leaving 'out' alone, if nothing was published since the last call
    /// @note Any thread; holds snapMutex_ only for the move. MainWindow calls it on the GUI thread on snapshotReady().
    bool takeSnapshot(LiveSnapshot& out);

signals:
    /// Emitted on the pipeline thread each time publish() leaves a new snapshot: once per update period, and once
    /// more as the run ends. MainWindow connects with a queued connection and calls takeSnapshot() on the GUI thread;
    /// when two emissions arrive before the first is handled, takeSnapshot() returns false for the second. The
    /// command-line program queues it to its main thread as well (the engine is the lambda's context object).
    void snapshotReady();
    /// Progress and diagnostics for the log: channels starting and ending, search times, recording, the end of a run.
    /// Emitted from whichever thread has something to report: the controlling thread in start(), the acquisition,
    /// pipeline and recorder threads while running. MainWindow shows them in its log, and the command-line program
    /// prints them, both on their main thread (queued connections).
    /// @param text one message, without a line end
    void logMessage(const QString& text);
    /// Emitted once on the pipeline thread as a run ends, after the last snapshot: stop() was called ("Stopped"), the
    /// replayed recording or the stream ended ("End of recording"), or the input failed (its failure()). MainWindow
    /// then calls stop() to join the threads and leaves live mode; the command-line program quits its event loop.
    /// @param reason why the run ended, for the user
    void finished(const QString& reason);

private:
    // One tracking channel; defined in LiveEngine.cpp
    struct Channel;
    /// Resets everything kept from a run: channels, acquisition results, navigation data, the solver, the ephemeris
    /// cache, the counters and the latest snapshot. Called by start() and release(), while no worker thread runs.
    void clearState();
    /// Pipeline thread: adopts new acquisitions and advances the channels in a loop, publishing a snapshot once per
    /// update period, until stop() or the end of the input; then publishes a last snapshot and emits finished().
    void pipeline();
    /// Acquisition thread: once 0.2 s of samples are there, runs the GPS, Galileo and GLONASS searches the settings
    /// ask for, at the start, every LiveSettings::acqIntervalSec and whenever the pipeline asks (searchNow_), until
    /// stop() or the end of the input.
    void acquisitionLoop();
    /// Searches the samples from 0.2 s before the newest for the GPS or Galileo satellites that have no channel, and
    /// queues those found. Does nothing when the constellation's channels are all taken or every satellite has one.
    /// Results are dropped, and a new search asked for, if the replay was moved while the search ran.
    /// Acquisition thread.
    /// @param galileo true for the Galileo E1 search, false for GPS L1 C/A
    /// @param from first sample to search, for the run-up of a moved replay; negative for 0.2 s before the newest
    /// @param era searchEra_ when the round of searches began
    void searchFor(bool galileo, qint64 from, int era);
    /// Searches the samples from 0.2 s before the newest for GLONASS satellites, and queues those found that have no
    /// channel. Results are dropped as in searchFor(). Acquisition thread.
    /// @param from first sample to search, for the run-up of a moved replay; negative for 0.2 s before the newest
    /// @param era searchEra_ when the round of searches began
    void searchGlonass(qint64 from, int era);
    /// Recorder thread: copies the ring to recordFile_ until, after stop() or the end of the input, it has caught up
    /// with the newest sample, or until a write fails. The ring is its queue; samples that scroll out before they are
    /// written are counted in recordDropped_.
    void recorderLoop();
    /// Turns the queued acquisition results into tracking channels, each in the lowest free slot, unless the
    /// satellite already has one, its constellation's channels are all taken, or its samples have scrolled out of
    /// the ring. Pipeline thread.
    void adoptAcquisitions();
    /// Advances every channel towards 'head', the channels in parallel on pool_, each by half a second of signal at
    /// most, so that a channel with far to go (after a replay was moved, or when processing fell behind) leaves the
    /// loop free to publish, stop or move again in between. A channel whose next sample has scrolled out of the ring
    /// is marked to be dropped. For a replay each channel also keeps its loop state every half second of signal.
    /// Pipeline thread.
    /// @param head index of the newest sample available plus one (SignalSource::numSamples())
    /// @return true if a channel stopped short of 'head': call again without waiting
    bool advanceChannels(qint64 head);
    /// Drops channels that no longer follow a signal, fell behind the ring or were marked by publish(), asks for a
    /// new search when one is dropped, and trims the tracking history of the others to the window. In a replay the
    /// dropped channels are kept aside for as long as the replay could be moved back to before they were dropped.
    /// Pipeline thread.
    /// @param head index of the newest sample available plus one
    void updateChannels(qint64 head);
    /// Builds a snapshot and hands it over: drops lost channels (updateChannels()), decodes the tracking windows,
    /// updates the ephemeris cache and the channel states, extends the position solution, fills the status, and
    /// emits snapshotReady(). Pipeline thread.
    /// @param head index of the newest sample available plus one
    /// @param last true for the last snapshot of a run (its status says it is no longer running)
    void publish(qint64 head, bool last);
    /// Carries out what was asked of a replay since the last pass: pause or play, then the newest move (moveTo()).
    /// Pipeline thread, replay only.
    void steerReplay();
    /// Moves the replay and the receiver to another place in the recording, in the way seek() describes: by letting
    /// the channels track on, by taking them back (rewindTo()), or by starting again before it (restartAt()).
    /// Pipeline thread, replay only.
    /// @param target the new position, a sample index
    void moveTo(qint64 target);
    /// Returns whether every channel that was tracking at 'target' can go back to it: it has a loop state from
    /// before, and still holds its history from the run-up on (or from its start).
    /// Pipeline thread.
    /// @param target the new position, a sample index before the newest sample
    bool canRewind(qint64 target) const;
    /// Takes the receiver back to 'target' with its channels: those that started later go, those beyond it return to
    /// their last loop state before it, and those dropped beyond it come back. Needs canRewind(). Pipeline thread.
    /// @param target the new position, a sample index
    void rewindTo(qint64 target);
    /// Starts the receiver again for a new place: drops every channel and has the next round of searches look
    /// kRunUpSec before 'target', from where the new channels track up to it. Pipeline thread.
    /// @param target the new position, a sample index
    void restartAt(qint64 target);
    /// Makes the searches follow a move of the replay: results queued or still being computed are dropped (they are
    /// of the old place), a search in progress is cancelled, the satellites with a channel are listed anew and, with
    /// 'from' given, the next round of searches starts there. Pipeline thread.
    /// @param from first sample of the next round of searches; negative for the newest samples, as usual
    void redirectSearches(qint64 from);
    /// Returns a number that changes whenever a snapshot would show something new: more samples, a channel that
    /// tracked on, another set of channels, a move or a pause. While a replay is paused the pipeline publishes only
    /// when it differs from that of the last snapshot. Pipeline thread.
    /// @param head index of the newest sample available plus one
    quint64 displayState(qint64 head);
    /// Measures the signal level over the newest 20 ms: RMS without the DC offset, dBFS, the level below which the
    /// converter has too few steps, and the share of clipped samples. Pipeline thread.
    /// @param head index of the newest sample available plus one
    /// @param st the status whose level fields are filled
    void measureLevel(qint64 head, LiveStatus& st);
    /// Emits logMessage(t) from the calling thread.
    /// @param t the message
    void log(const QString& t) { emit logMessage(t); }

    ReceiverSettings s_;                ///< the settings of the run, adapted to the input by start(); read-only after
    SignalSource* src_ = nullptr;       ///< the sample source read by every thread (not owned)
    std::unique_ptr<LiveInput> input_;  ///< the input of the run; created by start(), destroyed by stop()
    /// input_ when it replays a recording, which can be paused and moved; null for a radio or GPSSim, and after stop()
    ReplayInput* replay_ = nullptr;
    bool holdAtEnd_ = false;            ///< a replay pauses at the end of its recording instead of ending the run
    std::shared_ptr<LiveRing> ring_;    ///< the sample ring of a radio or GPSSim (null for a replay); shared with src_
    std::atomic<bool> stop_{false};     ///< set by stop(): every worker thread ends
    /// Cancels the search in progress: set by stop() and, under acqMutex_, by a move of the replay; cleared under
    /// acqMutex_ by the acquisition thread as it begins a round of searches
    std::atomic<bool> searchCancel_{false};
    std::atomic<bool> running_{false};  ///< a run is in progress; cleared by the pipeline as it ends, and by stop()
    /// Search again at once: set by the pipeline when a channel is dropped or the replay starts again elsewhere, and
    /// by a search whose results a move made worthless
    std::atomic<bool> searchNow_{false};
    /// The replay is to be paused: set by setPaused(), and by the pipeline when a replay that waits at the end of its
    /// recording gets there playing. The pipeline makes the input follow it (steerReplay()).
    std::atomic<bool> paused_{false};
    std::atomic<int> updateMs_{1000};                  ///< update period; the GUI thread may change it while running
    QThread* pipelineThread_ = nullptr; ///< runs pipeline()
    QThread* acqThread_ = nullptr;      ///< runs acquisitionLoop()
    QThread* recordThread_ = nullptr;   ///< runs recorderLoop() when recording; null otherwise
    /// Channels must keep up with the stream whatever else runs. An acquisition fills the global pool for
    /// seconds at a time, so the real-time work has threads of its own: advanceChannels() and the decoding in
    /// publish() run on this pool.
    QThreadPool pool_;
    /// While running, every other thread keeps off one processor, left to the thread that called start() (the GUI):
    /// tracking and acquisition together would otherwise fill every one and leave the window unresponsive
    CoreReservation reservedCore_;

    std::vector<std::unique_ptr<Channel>> channels_;   ///< the tracking channels, sorted by slot; pipeline thread only
    /// Replay only: channels dropped not long ago, which come back when the replay is moved to before they were
    /// dropped. Pipeline thread only.
    std::vector<std::unique_ptr<Channel>> retired_;

    QMutex seekMutex_;                  ///< guards the three members below, from seek() to the pipeline
    bool seekPending_ = false;          ///< a move is waiting for the pipeline
    qint64 seekTarget_ = 0;             ///< where to: a sample index
    int seeksAsked_ = 0;                ///< moves asked for in this run: the number seek() returned last
    int seeksDone_ = 0;                 ///< number of the last move carried out; pipeline thread only
    /// The replay was moved and the receiver is still on its way there: it has no channels yet, or they have not
    /// tracked up to the new place. Pipeline thread only.
    bool arriving_ = false;
    /// Publish as soon as no channel is short of the newest sample, without waiting for the update period: set by a
    /// move of the replay and by the receiver's arrival at the new place. Pipeline thread only.
    bool showSoon_ = false;
    quint64 shown_ = 0;                 ///< displayState() of the last snapshot; pipeline thread only

    QMutex acqMutex_;                                  ///< guards the members up to acqDirty_
    QVector<int> trackedSats_;          ///< satellites that have a channel; set by the pipeline, read by the searches
    /// Counts the moves of the replay that made earlier searches worthless: a search keeps its results only if this
    /// is still what it was when its round began
    int searchEra_ = 0;
    /// First sample of the next round of searches, set when the replay starts again elsewhere so that the new
    /// channels have a run-up to the new place; -1 for the newest samples, as usual
    qint64 searchFrom_ = -1;
    double commonDoppler_ = 0;          ///< Hz, the Doppler all GPS satellites share: a hint for the Galileo search
    bool haveCommonDoppler_ = false;    ///< commonDoppler_ is known
    std::vector<AcqResult> newlyAcquired_;   ///< satellites found by a search, waiting for adoptAcquisitions()
    std::map<int, AcqResult> acqBySat_;      ///< newest search result of every satellite searched, by satellite id
    std::vector<double> gpsBins_;       ///< Hz, the Doppler bins of the last search that lists them (the GPS one)
    /// The search's samples per code period, non-coherent sums and FFT sizes, from the same search as gpsBins_,
    /// for the Acquisition page
    ///@{
    int acqSamplesPerCode_ = 0, acqNonCoherent_ = 0, acqFftSize_ = 0, acqFftInternal_ = 0;
    ///@}
    qint64 acqStartSample_ = 0;         ///< first sample of the data the last GPS or Galileo search read
    double acqElapsed_ = 0;             ///< seconds the last GPS or Galileo search took
    int acqCycles_ = 0;                 ///< searches completed since start()
    bool acqDirty_ = false;             ///< the results changed since the last snapshot took them

    GlobalNavData gnav_;                ///< data common to all satellites, merged over the run; pipeline thread only
    PvtOutput pvt_;                     ///< the position solutions of the run; pipeline thread only
    pvt::LiveSolver solver_;            ///< adds the new epochs at every update, keeping the receiver clock continuous
    /// Last complete and consistent ephemeris of every satellite, by satellite id, so that one picked up again does
    /// not have to wait a whole frame for its orbit. Pipeline thread only.
    std::map<int, Ephemeris> ephCache_;
    double ttff_ = -1;                  ///< stream seconds at the first fix; -1 before
    qint64 lastHead_ = 0;               ///< samples received at the last publish(), for the measured rate
    qint64 lastTickNs_ = 0;             ///< rateClock_ time of the last publish() (ns); 0 before the first
    QElapsedTimer rateClock_;           ///< clock for the measured rate, started by clearState()
    double measuredRate_ = 0;           ///< samples per second arriving, smoothed

    QMutex snapMutex_;                  ///< guards latest_ and haveLatest_, from publish() to takeSnapshot()
    LiveSnapshot latest_;               ///< the newest snapshot, until takeSnapshot() moves it out
    bool haveLatest_ = false;           ///< latest_ holds a snapshot not taken yet

    QFile recordFile_;                  ///< the recording: opened by start(), written by the recorder, closed by stop()
    std::atomic<qint64> recordedBytes_{0};   ///< bytes written to the recording
    std::atomic<qint64> recordDropped_{0};   ///< samples that left the ring unwritten (counted, not yet reported)
};

} // namespace gnss
