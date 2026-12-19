/// @file Receiver.h
/// @brief The batch pipeline: owns the open recording and the results of every stage, and runs the stages.
///
/// A recording goes through four stages, each building on the one before:
/// 1. Acquisition (Acquisition::run): searches every satellite of the selected systems in a block of the signal.
/// 2. Tracking (Tracking::trackChannel): follows the strongest acquired satellites through the whole recording, one
///    channel per thread-pool job.
/// 3. Navigation (nav::decodeChannel, nav::collectGlobal): bit or page synchronisation, decoding, ephemeris, and the
///    data common to all satellites (almanac, ionosphere, UTC), one channel per thread-pool job.
/// 4. Position solution (pvt::solve): pseudoranges, position, velocity and statistics.
///
/// Threading. In the GUI, MainWindow::startRun() calls invalidateFrom(), then starts a QThread (QThread::create) that
/// calls one of runAcquisition(), runTracking(), runNavigation() or runPvt(); each run function first runs the stages
/// before its own that are not complete. The Receiver object itself lives in the GUI thread. Its signals are emitted
/// from the worker thread, and from thread-pool threads for progress, and MainWindow connects them with
/// Qt::QueuedConnection. The hand-off of results works by stage: the GUI reads a stage's members only once
/// stageCompleted() has raised its readable stage (readableStage() in GuiUtil.h), and a run writes only the members
/// of its own and later stages, which the GUI has stopped reading. The GUI thread may call cancel() at any time.
/// The command-line program (main_cli.cpp) calls the run functions directly on its main thread.
///
/// In live mode no stage runs here: LiveEngine processes the stream and the GUI thread copies each of its snapshots
/// in with applyLiveSnapshot(), so the pages read live results from the same members.
#pragma once

#include "Acquisition.h"
#include "NavMessage.h"
#include "Pvt.h"
#include "Settings.h"
#include "SignalSource.h"
#include "Tracking.h"

#include <QElapsedTimer>
#include <QMetaType>
#include <QMutex>
#include <QObject>
#include <QString>
#include <algorithm>
#include <array>
#include <atomic>
#include <vector>

namespace gnss {

struct LiveSnapshot;

/// How far a run of the stages has got, for a progress display.
///
/// Emitted by Receiver::progressChanged(); MainWindow::onProgress() shows it as two progress bars with their texts.
struct RunProgress
{
    int step = 0;                 ///< stage of the run being worked on, counted from 1
    int steps = 0;                ///< stages the run goes through
    QString stage;                ///< name of that stage (Receiver::stageName())
    int stagePercent = 0;         ///< Progress of that stage, 0 to 100
    int overallPercent = 0;       ///< share of the run's estimated time already spent (0 to 100, never decreasing)
    QString detail;               ///< what is being worked on right now
    double elapsedSec = 0;        ///< Seconds since the run started
    double remainingSec = -1;     ///< estimate for the rest of the run (s); negative while unknown
};

/// Owns the signal source and all processing results, and runs the pipeline stages.
///
/// Stages are intended to run on a worker thread; signals are emitted from that thread (connections to GUI objects
/// become queued automatically). See the file description for the thread hand-offs. One Receiver exists per window
/// (MainWindow::rx_) or per command-line run; the pages read its public members directly.
class Receiver : public QObject
{
    Q_OBJECT
public:
    /// Pipeline stages, in order. A Receiver at stage k has valid results for every stage up to k.
    ///
    /// - StageNone (0): nothing computed.
    /// - StageAcquired: acq holds the acquisition results.
    /// - StageTracked: trk holds the tracking channels.
    /// - StageDecoded: nav and gnav hold the decoded navigation data.
    /// - StageSolved: pvt holds the position solution.
    enum Stage { StageNone = 0, StageAcquired, StageTracked, StageDecoded, StageSolved };
    Q_ENUM(Stage)

    /// Creates a receiver with default settings and no file; registers RunProgress for queued signals.
    /// @param parent Qt parent, or null.
    explicit Receiver(QObject* parent = nullptr);

    /// Settings every stage reads. Changed only while no stage runs: by the settings dialog, openFile() (from the
    /// file name), applyLiveSnapshot() and the command-line options. MainWindow loads and saves them with QSettings.
    ReceiverSettings settings;
    /// The open recording; in live mode LiveEngine switches it to the live sample ring (or to paced reading).
    SignalSource source;
    QString liveDescription;       ///< what is streaming, while results come from a radio; empty otherwise

    AcquisitionOutput acq;         ///< Acquisition results (stage StageAcquired)
    std::vector<TrackingChannel> trk;   ///< One tracking channel per satellite tracked (stage StageTracked)
    std::vector<NavChannel> nav;   ///< Decoded navigation data, same indices as trk (stage StageDecoded)
    GlobalNavData gnav;            ///< Almanac, ionosphere, UTC and other data common to all satellites (StageDecoded)
    PvtOutput pvt;                 ///< Position solution (stage StageSolved)

    /// Returns the last stage whose results are complete.
    /// @return A Stage value; StageNone when nothing is complete.
    int stage() const { return stage_; }
    /// Forces the given stage and all later ones to be recomputed by the next run.
    /// @param stage First stage to recompute (a Stage value); stages before it stay valid.
    /// @note Call only while no stage is running.
    void invalidateFrom(int stage) { stage_ = std::max(0, std::min(stage_, stage - 1)); }
    /// Returns how long the last run of a stage took (s of wall-clock time), 0 if it has not run.
    /// @param s Stage, clamped to 0..4.
    /// @return Seconds; 0 if the stage has not run.
    double stageSeconds(int s) const { return stageTime_[std::clamp(s, 0, 4)]; }

    /// Opens a recording: clears all results, takes the sampling rate, IF and format from the file name when it holds
    /// them (ReceiverSettings::parseFileName()), and selects GLONASS only when the name contains "glonass" (any
    /// other name turns a GLONASS-only selection back to GPS + Galileo).
    /// @param path  Recording to open.
    /// @param error Receives the reason when the file cannot be opened.
    /// @return True when the file is open.
    bool openFile(const QString& path, QString* error);
    /// Opens settings.fileName again after a format/skip change, clearing all results.
    /// @param error Receives the reason when the file cannot be opened.
    /// @return False when no file was open or it cannot be opened.
    bool reopen(QString* error);
    /// Closes the recording: lets go of the samples and all results, and forgets the file name.
    void closeFile();
    /// Clears all results and stage times; the stage goes back to StageNone. The file stays open.
    void resetResults();
    /// Replaces the results with what the live engine has so far (GUI thread).
    ///
    /// Moves the snapshot's tracking, navigation and position results in (its acquisition results only when it has
    /// some), takes over the stream's sampling rate and IF, and sets the stage it has reached.
    /// @param snap Snapshot taken from LiveEngine::takeSnapshot(); left moved-from.
    void applyLiveSnapshot(LiveSnapshot&& snap);

    /// Runs acquisition on the open recording.
    ///
    /// Logs the search parameters, runs Acquisition::run() (whose jobs use the thread pool) on the block at
    /// settings.acqStartMs, and clears the results of every later stage.
    /// @return True on success; false with no file open, on cancellation or when the search fails.
    bool runAcquisition();
    /// Runs tracking, after acquisition if that is not complete.
    ///
    /// Tracks the strongest acquired satellites, up to settings.numChannels per constellation, each channel in its own
    /// thread-pool job, while this thread reports progress every 100 ms with an estimate of the time left.
    /// @return True on success; false when an earlier stage failed, nothing was acquired or the run was cancelled.
    bool runTracking();
    /// Runs the navigation stage: bit sync, decoding, ephemeris; after the earlier stages if needed.
    ///
    /// Decodes every channel in its own thread-pool job (nav::decodeChannel()), then collects the almanac, ionosphere
    /// and UTC parameters (nav::collectGlobal()) and logs a summary per channel.
    /// @return True on success; false when an earlier stage failed.
    bool runNavigation();
    /// Runs the position solution, after the earlier stages if needed.
    ///
    /// Calls pvt::solve() on the calling thread and logs its messages and a summary of the mean position.
    /// @return True on success; false when an earlier stage failed or no position could be solved.
    bool runPvt();
    /// Runs every stage from acquisition, discarding all earlier results.
    /// @return True when all four stages succeeded.
    bool runAll();

    /// Asks the running stage to stop; safe from any thread.
    /// @note Acquisition and tracking check the flag and stop early; decoding and the position solution run to the
    ///       end. The flag stays set until runAcquisition() or runTracking() clears it at their start.
    void cancel() { cancel_ = true; }
    /// Tells whether a stop was requested.
    /// @return True when cancel() was called since the flag was last cleared: by runAcquisition() and runTracking()
    ///         as they start, and by MainWindow::startRun() before every run.
    bool isCancelled() const { return cancel_.load(); }
    /// Clears the cancel flag.
    void clearCancel() { cancel_ = false; }

    /// Returns the length of the open recording (s), 0 when the sampling rate is not set.
    /// @return Seconds of signal in the file after the skipped bytes.
    double fileDurationSec() const;
    /// Returns the index in trk of the channel tracking satellite prn, or -1.
    /// @param prn Satellite id (see Constants.h).
    /// @return Channel index, or -1 when no channel tracks it.
    int channelOfPrn(int prn) const;
    /// Returns the display name of a stage ("Acquisition", "Tracking", ...); empty for StageNone.
    /// @param stage A Stage value.
    /// @return The name; empty for StageNone or an unknown value.
    static QString stageName(int stage);

signals:
    /// One line for the log window. Emitted from the thread running the stage (the worker thread in the GUI, the main
    /// thread in the command-line program). MainWindow::onLog() appends it; the command-line program prints it.
    /// @param text The line, without a line break.
    void logMessage(const QString& text);
    /// Progress of the current run. Emitted from the worker thread and from thread-pool threads (acquisition and
    /// decoding report from their jobs): connect with a queued connection. Reports that arrive late are dropped,
    /// so each stage's percentage only grows. MainWindow::onProgress() updates the progress bars.
    /// @param progress Where the run has got and the estimated time left.
    void progressChanged(const gnss::RunProgress& progress);
    /// A stage has finished and its results may be read: stage() now equals the stage. Emitted from the thread
    /// running the stage, after its last progress report; also with StageDecoded when the position solution fails.
    /// MainWindow::onStageCompleted() raises the readable stage and refreshes the pages that show it.
    /// @param stage The stage completed, a Stage value.
    void stageCompleted(int stage);

private:
    class RunScope;
    /// Emits logMessage().
    /// @param t The line to log.
    void log(const QString& t);
    /// Starts the progress of a stage: its timer, its time estimate and the estimate of the stages after it.
    /// @param stage  The stage starting.
    /// @param detail First detail text to report.
    void beginStage(int stage, const QString& detail);
    /// Reports progress of a stage: builds a RunProgress with the time left and emits progressChanged().
    ///
    /// Any thread may call it. A report for a stage other than the current one, or with a lower percentage than
    /// already reported, is ignored.
    /// @param stage        The stage reporting.
    /// @param percent      Progress of the stage, clamped to 0..100.
    /// @param detail       What is being worked on.
    /// @param stageLeftSec The caller's own estimate of the time the stage still needs; negative to extrapolate its
    ///                     rate.
    void report(int stage, int percent, const QString& detail, double stageLeftSec = -1);
    /// Returns how long a stage should take (s), used until it has run long enough to measure; negative: no idea.
    /// @param stage The stage.
    /// @return Seconds, or a negative value when there is no estimate (acquisition).
    double estimateSeconds(int stage) const;
    /// Returns the number of GPS, Galileo and GLONASS channels the tracking stage will have.
    /// @return Channel counts indexed 0 GPS, 1 Galileo, 2 GLONASS.
    std::array<int, 3> expectedChannels() const;

    std::atomic<bool> cancel_{false};     ///< Set by cancel(); read by the stages and passed to the workers
    int stage_ = StageNone;               ///< Last completed stage
    double stageTime_[5] = {0, 0, 0, 0, 0};   ///< Wall-clock seconds of the last run of each stage, by Stage

    // Progress of a run. report() is called from worker threads, so all of this is guarded by progressMutex_.
    QMutex progressMutex_;                ///< Guards the progress members below
    /// First of the stages the current run goes through
    int planFrom_ = 0, planTo_ = 0;       ///< Last of the stages the current run goes through (0: no run)
    /// Time since the run started
    QElapsedTimer runTimer_, stageTimer_; ///< Time since the current stage started
    /// Stage being reported
    int curStage_ = 0, curPercent_ = 0, lastOverall_ = 0;   ///< Last overall percentage (which never goes back)
    /// @var curPercent_
    /// Last percentage reported for curStage_.
    double curEstimate_ = -1;             ///< seconds the current stage should take (negative: unknown)
    double laterEstimate_ = 0;            ///< seconds the stages after it should take
};

} // namespace gnss

// Lets RunProgress travel through queued signal connections (registered at run time in Receiver's constructor)
Q_DECLARE_METATYPE(gnss::RunProgress)
