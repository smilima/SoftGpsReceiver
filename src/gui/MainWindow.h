/// @file MainWindow.h
/// @brief Main window of the GUI program: menus, toolbar, page tabs, processing log and status bar.
///
/// gui::MainWindow is created by main() and lives as long as the program. It owns the batch receiver
/// (gnss::Receiver), whose stages it runs on a worker QThread, and the real-time receiver (gnss::LiveEngine). Every
/// tab of MainWindow.ui holds one page (a PageBase subclass) in a scroll area of its own. MainWindow attaches the
/// receiver to every page and tells the pages when to refresh; it also enables the actions to suit what is running,
/// shows the progress of a batch run, locks the pages' plots while a live run updates them, plays, pauses and
/// moves a recording that is replayed live, and saves the settings and the window layout when it closes.

#pragma once

#include "Theme.h"
#include "core/LiveEngine.h"
#include "core/Receiver.h"

#include <QElapsedTimer>
#include <QList>
#include <QMainWindow>

#include <array>

class QAction;
class QLabel;
class QProgressBar;
class QThread;

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

namespace gui {

class PageBase;

/// The main window: owns both receivers, wires every action and page, and decides when the pages refresh.
///
/// The widgets come from MainWindow.ui: the menus and the toolbar (Open, Close, Settings, Run all, 1 Acquire, 2 Track,
/// 3 Decode, 4 Solve, Live, Stop), the tab widget `pages` with one page per tab, the live panel above it (shown only
/// in live mode: Freeze Pages for a radio, or Play, Pause and the position for a replayed recording, then Stop and
/// Refresh every), the processing log in the dock `logDock` and the status bar. The GNSS menu's ticks choose the
/// systems searched for (onSystemChosen()), and View > Theme the light or the dark theme (chooseTheme()). A label at the
/// right end of the toolbar says what the receiver is doing.
///
/// **Batch run** (a whole recording, stage by stage). A Run action calls startRun(), which invalidates the stages to
/// compute and starts a worker QThread that calls Receiver::runAcquisition(), runTracking(), runNavigation() or
/// runPvt() (each runs the earlier stages it still needs). From that thread the receiver emits
/// Receiver::progressChanged (to onProgress(), which fills the progress panel) and Receiver::stageCompleted (to
/// onStageCompleted(), which refreshes the pages of that stage). When the thread ends, onRunFinished() tidies up.
///
/// **Live run** (samples processed as they arrive). startLive() starts the LiveEngine on the receiver's signal
/// source. At every update the engine emits LiveEngine::snapshotReady; onLiveSnapshot() takes the snapshot, copies
/// it into the receiver with Receiver::applyLiveSnapshot() and refreshes the page on view. stopLive() stops the
/// engine; its LiveEngine::finished signal (also sent when a stream ends by itself) reaches onLiveFinished(), which
/// shows the final snapshot and calls leaveLive().
///
/// **Replay** (a live run on the open recording). The live panel then works like a player: Pause stops the recording
/// where it is and unlocks the plots, as Freeze Pages does for a radio, but without missing anything; Play goes on.
/// The position slider, its two step buttons and the keyboard move the replay anywhere in the recording, playing or
/// paused (onPositionChosen() -> LiveEngine::seek()), and the pages follow as the receiver gets there. At the end of
/// the recording the replay pauses rather than ends, so that it can be moved back; Stop ends the run.
///
/// **Readable stage.** The pages read the receiver's results directly. The GUI-thread global readableStage() (see
/// GuiUtil.h) says up to which stage they may: startRun() lowers it below the first stage the worker will rewrite,
/// and onStageCompleted() raises it as each stage completes, so a page never reads results the worker thread is
/// writing. In live mode the results are only replaced in the GUI thread, by onLiveSnapshot().
///
/// @note All member functions run in the GUI thread. The signals of the receiver and of the live engine come from
/// their own threads and are connected with Qt::QueuedConnection.
class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    /// Builds the window: wraps every page in a scroll area, attaches the receiver to the pages, sets the action
    /// icons, builds the progress panel of the status bar, connects every action, page and receiver signal, and
    /// restores the saved receiver settings, window geometry and dock layout.
    /// @param parent Parent widget; nullptr for the top-level window.
    explicit MainWindow(QWidget* parent = nullptr);
    /// Deletes the Designer form. Settings are saved in closeEvent(), not here.
    ~MainWindow() override;

    /// Opens a recorded sample file for batch processing (or for a later real-time replay).
    ///
    /// The receiver reads the sampling and IF frequencies and the sample format from the file name when it holds
    /// them (Receiver::openFile()). The path is remembered for the next start, the window title names the file and
    /// every page is cleared. A file that cannot be opened is reported in a message box.
    /// @param path Path of the sample file.
    /// @return true if the file was opened; false while a batch or live run goes on, or if opening failed.
    bool openFile(const QString& path);
    /// Opens the recording to show at start-up.
    ///
    /// Tries, in order: the file named on the command line; the last recording opened (QSettings key `lastFile`), if
    /// it still exists; otherwise the smallest `.bin` file larger than 10 MB in the working directory, then in the
    /// program's directory and up to four directories above it. When the user closed the recording before quitting
    /// (`lastFile` saved empty) nothing is searched for. If nothing is opened, the log says how to open a file.
    /// @param commandLinePath Path given on the command line; empty if none.
    void openInitialFile(const QString& commandLinePath);
    /// Runs the whole pipeline synchronously and saves a PNG of every page and sub-tab into 'dir' (command line
    /// option `--screenshots <dir>`).
    ///
    /// The batch run takes the same threaded path as Run all, including the page refreshes after each stage; an
    /// event loop waits for it to finish. With liveSeconds > 0 it instead replays the open recording (or, with usrp,
    /// receives from the USRP) in live mode for that long, captures the pages as they stand, giving each page
    /// 1.2 s to receive a fresh snapshot, and stops the live run at the end. The pictures show the whole window and are
    /// named after the tab and sub-tab with a running number, e.g. `05_Tracking_Channel_detail.png`.
    /// @param dir Folder for the pictures; created if it does not exist.
    /// @param liveSeconds Seconds of live mode before capturing; 0 for a batch run of all four stages.
    /// @param usrp With liveSeconds > 0: take the samples from the USRP instead of replaying the recording.
    /// @note Returns at once when no recording is open and usrp is false. With liveSeconds > 0 it sets the live source
    /// in the receiver settings (Replay or Usrp), which closeEvent() would save; main() ends a screenshot run without
    /// closing the window, so the saved settings keep their live source.
    void captureScreenshots(const QString& dir, int liveSeconds = 0, bool usrp = false);
    /// Finds the start page of the code reference, the HTML documentation Doxygen generates from the comments in
    /// the code (`docs/reference/html/index.html`, kept in git; rebuilt by the CMake target `docs`).
    ///
    /// Looks in the program's directory and up to four directories above it, which finds the copy in a project
    /// folder that holds the build folder, wherever the project was moved, then in the source folder the program was
    /// built from (GNSS_SOURCE_DIR, set by CMake), which finds it for a build folder kept anywhere else.
    /// @return Absolute path of index.html; empty if it is in none of those places.
    static QString referenceIndex();

    /// Applies a theme to the program and to this window, with its dialogs and pop-out windows, and ticks it in
    /// View > Theme. closeEvent() saves it for the next start.
    /// @param choice Light, dark, or as the system has it.
    void chooseTheme(Theme::Choice choice);

protected:
    /// Shuts down before the window closes: stops a live run, cancels a batch run and waits for its worker thread,
    /// closes the plots' windows of their own (putting the plots back), then saves the window geometry, the dock and
    /// toolbar layout and the receiver settings (QSettings).
    /// @param e The close event; always accepted.
    void closeEvent(QCloseEvent* e) override;

private slots:
    /// Asks for a recording in a file dialog (starting in the folder last used) and opens it with openFile().
    /// Triggered by File > Open; also called by startRun() and startLive() when they need a recording.
    void onOpen();
    /// Closes the recording or the live stream: frees the live engine's buffers and the receiver's samples and
    /// results, empties every page and saves an empty `lastFile`, so the next start opens nothing.
    /// Triggered by File > Close. Ignored while a batch or live run goes on.
    void closeRecording();
    /// Shows the settings dialog (File > Settings, or Settings on the Live page) and, on OK, applies the result with
    /// applySettings(). Ignored while a batch or live run goes on.
    void onSettings();
    /// Shows the About box (Help > About).
    void onAbout();
    /// Opens the code reference (see referenceIndex()) in the web browser (Help > Code reference). Says in a message
    /// box where it looked if the reference is not found, or if no browser opens it.
    void onCodeReference();
    /// Appends a line with the time of day (hh:mm:ss.zzz) to the processing log.
    /// Connected (queued) to the log messages of the receiver and of the live engine; also called directly.
    /// @param text The message.
    void onLog(const QString& text);
    /// Shows the progress of a batch run in the status bar: the overall bar with the step, the elapsed time and the
    /// estimated time left, and the bar, name and current activity of the stage being worked on.
    /// Connected (queued) to Receiver::progressChanged, which comes from the worker thread and the thread pool.
    /// @param progress The receiver's report. Ignored when no run is going on (a late report of a finished run).
    void onProgress(const gnss::RunProgress& progress);
    /// Makes the results of a stage that has just completed readable, refreshes the pages that show that stage and
    /// the Overview. Connected (queued) to Receiver::stageCompleted, emitted from the worker thread.
    /// @param stage The Receiver::Stage that completed.
    void onStageCompleted(int stage);
    /// Tidies up after a batch run; connected to the worker thread's QThread::finished.
    ///
    /// Deletes the thread, replaces the progress panel by the status line with the run's duration (or "Stopped
    /// after"), makes readable whatever the run completed, and refreshes the Overview and the stage 4 pages: they
    /// explain a missing position solution only once no worker runs (workerRunning()).
    void onRunFinished();
    /// Selects a satellite on every page that has a satellite selector (Acquisition, Tracking, Bit sync, Navigation
    /// message, Satellites) and shows the Tracking page if tracking results are readable, else the Acquisition page.
    /// Connected to prnSelected of the Overview and Live pages.
    /// @param prn Satellite id: GPS PRN, 100 + Galileo SVID, or a GLONASS id (see core/Constants.h).
    void selectPrnEverywhere(int prn);
    /// Starts a live run from the source chosen in Settings > Live (the Live action, or Start on the Live page).
    ///
    /// For a replay, asks for a recording if none is open. Clears the results, starts the LiveEngine on the
    /// receiver's signal source and enters live mode: plots locked unless frozen (a replay: unless paused), and they
    /// keep a view the user zoomed to, Refresh every set from the settings, the Live page shown. A replay starts
    /// playing from the beginning of the recording, with the position slider spanning its length. If the engine
    /// cannot start, says why in a message box (for the USRP with a hint to try a replay). Ignored while a batch or
    /// live run goes on.
    void startLive();
    /// Stops the live run (the Stop action, the Stop Live button, Stop on the Live page).
    /// Returns once the engine's threads have ended; onLiveFinished() follows through the queued finished signal.
    void stopLive();
    /// Takes the newest snapshot from the live engine and shows it; connected (queued) to LiveEngine::snapshotReady.
    ///
    /// The Live page's status always follows. While the pages are frozen the rest of the snapshot is dropped, except
    /// its acquisition results, which are kept in pendingAcq_ because a snapshot carries them only when they changed.
    /// Otherwise the snapshot replaces the receiver's results, its stage becomes the readable stage and the page on
    /// view is refreshed. The last snapshot of a run (status not running) is always shown in full. A replay is never
    /// frozen: its snapshots are always shown, and move the position slider (showReplayStatus()); paused, it sends
    /// one only when something changed.
    void onLiveSnapshot();
    /// Ends live mode once the engine has finished, after stopLive() or by itself (end of the recording, a failed
    /// stream). Connected (queued) to LiveEngine::finished. Shows the final snapshot and the reason.
    /// @param reason Why the run ended, as text for the user.
    void onLiveFinished(const QString& reason);
    /// Pauses the replay, or plays it on (the Play and Pause buttons of the live panel). Paused, the recording stops
    /// where it is and the plots are unlocked; playing, they follow the receiver again and are locked. Playing
    /// on from the end of the recording starts it again from the beginning (LiveEngine::setPaused()).
    /// Ignored unless a replay is running.
    /// @param paused True to pause, false to play.
    void setReplayPaused(bool paused);
    /// Moves the replay to the position chosen with the slider: by dragging it, clicking on it, the keyboard or the
    /// step buttons. Connected to the slider's valueChanged, which the program's own updates of the slider do not
    /// emit (showReplayStatus() blocks it). The receiver goes there at once, also while the slider is still being
    /// dragged, and the pages follow as it arrives (LiveEngine::seek()). Ignored unless a replay is running.
    /// @param ms The new position, in milliseconds from the start of the recording.
    void onPositionChosen(int ms);

private:
    /// Starts a batch run of the stages up to targetStage on a new worker thread (the Run actions).
    ///
    /// Opens a recording first if none is open. The first stage to compute is Acquisition when fromScratch is set;
    /// otherwise it is the first stage without readable results, or the target itself if that comes earlier (the
    /// target is then computed again). That stage and every later one are invalidated and stop being readable, the
    /// pages are refreshed (emptied), the progress panel replaces the status line and the thread starts.
    /// Ignored while a batch or live run goes on.
    /// @param targetStage The last Receiver::Stage to compute (StageAcquired to StageSolved).
    /// @param fromScratch true to recompute from acquisition (Run all, 1 Acquire); false to keep the readable
    /// results of earlier stages (2 Track, 3 Decode, 4 Solve).
    void startRun(int targetStage, bool fromScratch);
    /// Refreshes every page that shows the given stage (PageBase::stage()), or every page, with a wait cursor.
    /// @param stage A Receiver::Stage, or a negative number for all pages.
    void refreshPages(int stage);
    /// Enables the menu and toolbar actions to suit the state: nothing that changes the receiver while a batch or live
    /// run goes on, the batch stages only with a recording open (not a live stream), Stop only while something runs
    /// and the exports only with a position solution. Ticks the GNSS menu's items to match the settings and enables
    /// them only while nothing runs. Also updates the page access (updatePageAccess()).
    void updateActions();
    /// Refreshes only the pages in view, and shows how long that took in the status bar: the page on the current tab,
    /// and the page of each plot open in a window of its own (PopOutWindow). In live mode only these follow the
    /// snapshots; another page is refreshed when its tab is chosen.
    void refreshVisiblePage();
    /// Leaves live mode: plots auto-scale again on refill, the Live page's Start and Settings buttons work again
    /// (Stop does not), Freeze Pages is released, the current page is refreshed and the actions and page access are
    /// updated (the plots are unlocked).
    void leaveLive();
    /// Shows the live panel only in live mode, with the controls of the run: Freeze Pages for a radio, or Play,
    /// Pause, the step buttons and the position for a replay, whose Play and Pause are enabled to suit its state.
    /// Names the Freeze Pages and Stop buttons, and locks the pages' plots while a live run updates them, that is in
    /// live mode unless frozen or, for a replay, paused. Connected to the Freeze Pages button's toggled signal.
    void updatePageAccess();
    /// Sets up what the form does not say: the icons, the state at the right end of the toolbar and the tab bars.
    void setUpWindow();
    /// One item of View > Theme.
    struct ThemeItem
    {
        QAction* item;             ///< The menu item.
        Theme::Choice choice;      ///< What it chooses.
        const char* name;          ///< Its name in the settings, under "window/theme".
    };
    /// Returns the items of View > Theme.
    std::array<ThemeItem, 3> themeItems() const;
    /// Shows at the right end of the toolbar what the receiver is doing: no recording, ready, processing, live, playing,
    /// paused or pages frozen.
    /// @param paused true while a replayed recording is paused.
    /// @param frozen true while Freeze Pages holds the pages of a live run.
    void showRunState(bool paused, bool frozen);
    /// Shows where a replay is, from the status of a snapshot: moves the position slider there, unless the user
    /// holds it or the snapshot is from before the last move asked for (it would pull the slider back to the old
    /// place), writes the position label, and follows a pause the engine made itself at the end of the recording.
    /// @param status Status of the snapshot; its replay fields are used.
    void showReplayStatus(const gnss::LiveStatus& status);
    /// Writes the position label of the live panel from the slider: the position and the length of the recording
    /// and, while the receiver is still tracking up to a position it was moved to, how far it has to go.
    void showPosition();
    /// Opens a topic of the compiled help file SoftGpsReceiver.chm, next to the program, in the Windows HTML Help
    /// viewer (hh.exe). Warns in a message box if the file is missing or the viewer cannot be started. Each item of
    /// the Help menu for a page of the help file calls it with its page, which the constructor keeps as the item's
    /// data.
    /// @param topic Page inside the help file, e.g. "index.html".
    void openHelp(const QString& topic);
    /// Takes new receiver settings: saves them at once and clears the results, which no longer match them.
    ///
    /// If the sample format or the bytes to skip changed for an open recording, the file is opened again (they change
    /// how it is read). Logs the change, refreshes every page and updates the actions (and so the GNSS menu).
    /// Called by onSettings() and onSystemChosen(), never while a batch or live run goes on.
    /// @param ns The new settings.
    /// @param change What changed, for the log, which adds " - results cleared".
    void applySettings(const gnss::ReceiverSettings& ns, const QString& change);
    /// Applies a click on an item of the GNSS menu (GPS L1 C/A, Galileo E1, GLONASS L1OF), which ticks or unticks it.
    ///
    /// The ticks map onto ReceiverSettings::constellations: GPS, Galileo or both, or GLONASS alone, since a GLONASS
    /// recording is centred on its own band. So ticking GLONASS unticks GPS and Galileo, and ticking either of those
    /// unticks GLONASS. Unticking the last system is refused (it is ticked again and the log says why). A choice that
    /// differs from the settings goes through applySettings(). Ignored while a batch or live run goes on, when the
    /// items are disabled anyway.
    /// @param item The item clicked, already ticked or unticked by the click.
    void onSystemChosen(QAction* item);
    /// Returns the page on a tab. Each page sits in a scroll area of its own (see the constructor), so the tab's
    /// widget is the scroll area and the page is inside it.
    /// @param tab Index of the tab in `pages`.
    /// @return The page widget, or nullptr if there is no such tab.
    QWidget* pageAt(int tab) const;
    /// Shows the tab for a page: makes the tab that holds it the current one.
    /// @param page One of the pages of MainWindow.ui (not its scroll area).
    void showPage(QWidget* page);

    Ui::MainWindow* ui;                     ///< Widgets of MainWindow.ui; owned, deleted in the destructor.
    /// The batch receiver: settings, signal source and every result the pages show. Its stages run on worker_; in
    /// live mode it holds the latest snapshot.
    gnss::Receiver rx_;
    /// The real-time receiver. While running it reads rx_.source from its own threads; being declared after rx_, it
    /// is destroyed (and its threads stopped) first.
    gnss::LiveEngine live_;
    gnss::AcquisitionOutput pendingAcq_;    ///< Live acquisition results that arrived while the pages were frozen
    bool havePendingAcq_ = false;           ///< pendingAcq_ holds results not yet shown.
    QString liveReason_;                    ///< Why the last live run ended (set by onLiveFinished(); not read).
    /// The live run replays the open recording: the live panel shows the player's controls instead of Freeze Pages.
    /// Set by startLive(), cleared by leaveLive(); kept here because the engine forgets its input as soon as it stops.
    bool replayMode_ = false;
    int lastSeek_ = 0;                      ///< Number LiveEngine::seek() gave the last move asked for; 0 before any.
    /// How far the receiver still had to track to the place it was moved to, in the last snapshot (s); 0 once there.
    double replayLagSec_ = 0;
    QThread* worker_ = nullptr;             ///< Thread of the batch run going on; nullptr when none runs.
    QElapsedTimer runTimer_;                ///< Started with a batch run, for its duration in the status line.
    int runTarget_ = 0;                     ///< The stage (Receiver::Stage) the batch run in progress is to reach.
    QLabel* runState_ = nullptr;            ///< What the receiver is doing, on the toolbar (showRunState()).
    QLabel* stageLabel_ = nullptr;          ///< Status line while nothing runs (and the live display refresh time)
    /// Progress panel of the status bar, shown instead of stageLabel_ while a batch run goes on: the whole run on one
    /// row, the stage being worked on and what it is doing on the other.
    QWidget* progressPanel_ = nullptr;
    QProgressBar* overallBar_ = nullptr;    ///< Share of the whole run done (percent).
    QProgressBar* stageBar_ = nullptr;      ///< Share of the current stage done (percent).
    QLabel* overallText_ = nullptr;         ///< Step n of m, stage name, elapsed and estimated remaining time.
    QLabel* stageCaption_ = nullptr;        ///< Name of the stage being worked on, left of stageBar_.
    QLabel* stageText_ = nullptr;           ///< What the stage is doing right now (also its tooltip).
    QList<PageBase*> pages_;                ///< Every page, in tab order.
};

} // namespace gui
