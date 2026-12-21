/// @file MainWindow.cpp
/// @brief Implementation of MainWindow: wiring of actions and pages, batch runs on a worker thread, live mode.
///
/// The constructor wraps every page in a scroll area, builds the progress panel of the status bar, connects the
/// actions, the pages and the signals of both receivers, and restores the settings and the window layout. The rest
/// follows the two ways of processing:
/// - batch run: startRun() -> worker thread (Receiver::run...) -> onProgress() and onStageCompleted() as it goes ->
///   onRunFinished();
/// - live run: startLive() -> onLiveSnapshot() at every update -> stopLive() or the end of the stream ->
///   onLiveFinished() -> leaveLive(). A replayed recording can be paused and moved meanwhile: setReplayPaused(),
///   onPositionChosen(), showReplayStatus().
///
/// captureScreenshots() drives either from the command line (--screenshots). See MainWindow.h for the threading rules.

#include "MainWindow.h"
#include "ui_MainWindow.h"

#include "AcquisitionPage.h"
#include "BitSyncPage.h"
#include "CaCodePage.h"
#include "EphemerisPage.h"
#include "GlobePage.h"
#include "GuiUtil.h"
#include "Icons.h"
#include "LivePage.h"
#include "MeasurementsPage.h"
#include "NavMessagePage.h"
#include "OverviewPage.h"
#include "PlotWidget.h"
#include "PopOutWindow.h"
#include "PositionPage.h"
#include "RawSignalPage.h"
#include "SatellitesPage.h"
#include "SettingsDialog.h"
#include "TrackingPage.h"

#include <QActionGroup>
#include <QApplication>
#include <QCloseEvent>
#include <QCoreApplication>
#include <QDesktopServices>
#include <QDateTime>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFileDialog>
#include <QFileInfo>
#include <QGridLayout>
#include <QLabel>
#include <QMessageBox>
#include <QProcess>
#include <QProgressBar>
#include <QProxyStyle>
#include <QScreen>
#include <QScrollArea>
#include <QSettings>
#include <QStyle>
#include <QStyleHints>
#include <QTabBar>
#include <QThread>
#include <QTimer>
#include <QUrl>

#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>

using namespace gnss;

namespace gui {

namespace {

/// Formats a duration for the status bar as m:ss, or h:mm:ss from one hour on: 75.4 -> "1:15", 3725 -> "1:02:05".
/// @param sec Duration in seconds; rounded to the nearest second, negative values show as "0:00".
/// @return The text.
QString formatDuration(double sec)
{
    const int t = std::max(0, int(sec + 0.5));
    // Minutes within the hour and two-digit seconds; from one hour on the hours go in front and the minutes get a
    // leading zero ("2:05" -> "02:05")
    const QString ms = QStringLiteral("%1:%2").arg(t / 60 % 60).arg(t % 60, 2, 10, QLatin1Char('0'));
    return t >= 3600 ? QStringLiteral("%1:%2").arg(t / 3600).arg(ms.rightJustified(5, QLatin1Char('0'))) : ms;
}

/// Formats a position in a recording to a tenth of a second: 12.34 -> "12.3 s", or with minutes for a recording of a
/// minute or more, 75.42 -> "1:15.4".
/// @param sec Position in seconds; negative values show as 0.
/// @param minutes True to write minutes and seconds, as the length of the recording asks for.
/// @return The text.
QString formatPosition(double sec, bool minutes)
{
    const int tenths = std::max(0, int(std::lround(sec * 10.0)));
    if (!minutes) return QStringLiteral("%1.%2 s").arg(tenths / 10).arg(tenths % 10);
    return QStringLiteral("%1:%2.%3").arg(tenths / 600).arg(tenths / 10 % 60, 2, 10, QLatin1Char('0')).arg(tenths % 10);
}

/// Style of the position slider: a click on its groove takes the handle there, as on a player's time bar, where the
/// platform styles would only move it a page towards the click.
class JumpSliderStyle : public QProxyStyle
{
public:
    /// Creates the style on top of a Fusion style of its own, as the application's is; by default a proxy takes the
    /// system's.
    JumpSliderStyle() : QProxyStyle(QStringLiteral("Fusion")) {}
    /// Answers the style hint that decides which mouse buttons set a slider to the place clicked; everything else is
    /// left to the application's style.
    /// @param hint The hint asked for.
    /// @param option, widget, returnData As QStyle::styleHint().
    /// @return The left and middle buttons for SH_Slider_AbsoluteSetButtons, else the base style's answer.
    int styleHint(StyleHint hint, const QStyleOption* option = nullptr, const QWidget* widget = nullptr,
                  QStyleHintReturn* returnData = nullptr) const override
    {
        if (hint == SH_Slider_AbsoluteSetButtons) return Qt::LeftButton | Qt::MiddleButton;
        return QProxyStyle::styleHint(hint, option, widget, returnData);
    }
};

} // namespace

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent), ui(new Ui::MainWindow)
{
    ui->setupUi(this);
    // ---- Page tabs
    // Each page scrolls inside its tab. Otherwise the window could get no smaller than the tallest page, with the
    // toolbar, the log and the status bar around it: more than a laptop screen has. The scroll bars stay usable while a
    // live run switches the page itself off.
    // Each tab's page is taken out and put back at the same index inside a new scroll area; the scroll area is named
    // after the page ("overviewPageArea", ...) and owned by the tab widget once inserted.
    const int firstTab = ui->pages->currentIndex();
    for (int i = 0; i < ui->pages->count(); ++i) {
        QWidget* page = ui->pages->widget(i);
        const QString title = ui->pages->tabText(i);
        ui->pages->removeTab(i);
        // Resizable: the page grows with the window, and scroll bars appear only below its minimum size
        auto* area = new QScrollArea;
        area->setObjectName(page->objectName() + QStringLiteral("Area"));
        area->setFrameShape(QFrame::NoFrame);
        area->setWidgetResizable(true);
        area->setWidget(page);
        page->setAutoFillBackground(false);              // setWidget() turns it on: the tab draws the background
        area->viewport()->setAutoFillBackground(false);
        page->show();                                    // the tabs had hidden every page but the first
        ui->pages->insertTab(i, area, title);
    }
    ui->pages->setCurrentIndex(firstTab);
    // Every page, in tab order. Each gets the receiver whose results it shows; setReceiver() also records the texts
    // of the form, which clearContents() puts back.
    pages_ = {ui->overviewPage, ui->livePage, ui->rawSignalPage, ui->caCodePage, ui->acquisitionPage, ui->trackingPage,
              ui->bitSyncPage, ui->navMessagePage, ui->ephemerisPage, ui->satellitesPage, ui->measurementsPage,
              ui->positionPage, ui->globePage};
    for (PageBase* p : pages_) p->setReceiver(&rx_);

    setUpWindow();
    // A click on the slider's groove goes to that place. The style belongs to the slider, which does not own it itself.
    auto* jump = new JumpSliderStyle;
    jump->setParent(ui->positionSlider);
    ui->positionSlider->setStyle(jump);
    // View menu: show or hide the processing log and the toolbar
    ui->menuView->addAction(ui->logDock->toggleViewAction());
    ui->menuView->addAction(ui->toolBar->toggleViewAction());

    // View > Theme: the choice saved by closeEvent() is applied before anything is measured or shown. A choice acts at
    // once, and "Same as the system" also follows the system from then on.
    auto* themes = new QActionGroup(this);
    const QString saved = QSettings().value("window/theme").toString();
    Theme::Choice wanted = Theme::Choice::System;
    for (const auto& [item, choice, name] : themeItems()) {
        themes->addAction(item);
        connect(item, &QAction::triggered, this, [this, c = choice] { chooseTheme(c); });
        if (saved == QLatin1String(name)) wanted = choice;
    }
    chooseTheme(wanted);
    connect(QGuiApplication::styleHints(), &QStyleHints::colorSchemeChanged, this, [this] {
        if (Theme::choice() == Theme::Choice::System) chooseTheme(Theme::Choice::System);
    });

    // ---- Status bar: a line of text while nothing runs, which stretches over the bar's width
    stageLabel_ = new QLabel(tr("Ready"));
    ui->statusbar->addWidget(stageLabel_, 1);

    // Progress of a run: "Overall" over the stage being worked on, each with a line of text beside it
    progressPanel_ = new QWidget;
    auto* grid = new QGridLayout(progressPanel_);
    grid->setContentsMargins(0, 2, 0, 2);
    grid->setHorizontalSpacing(8);
    grid->setVerticalSpacing(2);
    // A bar of fixed size (220 px wide, one line of text high) with the percentage in its middle
    const auto makeBar = [this] {
        auto* bar = new QProgressBar;
        bar->setRange(0, 100);
        bar->setFixedSize(220, fontMetrics().height() + 6);
        bar->setAlignment(Qt::AlignCenter);
        return bar;
    };
    // A line of text beside a bar
    const auto makeText = [] {
        auto* text = new QLabel;
        text->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);   // long text must not widen the window
        return text;
    };
    // Both captions as wide as the widest of "Overall" and the stage names, so the bars stay in place as the
    // caption of the second row changes from stage to stage
    auto* overallCaption = new QLabel(tr("Overall"));
    stageCaption_ = new QLabel;
    int captionWidth = fontMetrics().horizontalAdvance(overallCaption->text());
    for (int s = Receiver::StageAcquired; s <= Receiver::StageSolved; ++s)
        captionWidth = std::max(captionWidth, fontMetrics().horizontalAdvance(Receiver::stageName(s)));
    overallCaption->setMinimumWidth(captionWidth + 4);
    stageCaption_->setMinimumWidth(captionWidth + 4);
    overallBar_ = makeBar();
    stageBar_ = makeBar();
    overallText_ = makeText();
    stageText_ = makeText();
    // Row 0: the whole run; row 1: the stage being worked on. Column 2, the text, takes the spare width.
    grid->addWidget(overallCaption, 0, 0);
    grid->addWidget(overallBar_, 0, 1);
    grid->addWidget(overallText_, 0, 2);
    grid->addWidget(stageCaption_, 1, 0);
    grid->addWidget(stageBar_, 1, 1);
    grid->addWidget(stageText_, 1, 2);
    grid->setColumnStretch(2, 1);
    // The status bar makes room for the smallest height its widgets accept, which would cut off the second row
    progressPanel_->setMinimumHeight(progressPanel_->sizeHint().height());
    progressPanel_->setVisible(false);                 // shown by startRun() in place of stageLabel_
    ui->statusbar->addWidget(progressPanel_, 1);

    // ---- Actions. Run all and 1 Acquire start from scratch; 2 Track, 3 Decode and 4 Solve keep what is readable.
    connect(ui->actionOpen, &QAction::triggered, this, &MainWindow::onOpen);
    connect(ui->actionClose, &QAction::triggered, this, &MainWindow::closeRecording);
    connect(ui->actionSettings, &QAction::triggered, this, &MainWindow::onSettings);
    connect(ui->actionRunAll, &QAction::triggered, this, [this] { startRun(Receiver::StageSolved, true); });
    connect(ui->actionAcquire, &QAction::triggered, this, [this] { startRun(Receiver::StageAcquired, true); });
    connect(ui->actionTrack, &QAction::triggered, this, [this] { startRun(Receiver::StageTracked, false); });
    connect(ui->actionDecode, &QAction::triggered, this, [this] { startRun(Receiver::StageDecoded, false); });
    connect(ui->actionSolve, &QAction::triggered, this, [this] { startRun(Receiver::StageSolved, false); });
    connect(ui->actionStartLive, &QAction::triggered, this, &MainWindow::startLive);
    // Stop ends a live run, or asks a batch run to stop: the stage checks the cancel flag and returns early, and
    // onRunFinished() follows when the worker thread ends
    connect(ui->actionStop, &QAction::triggered, this, [this] {
        if (liveMode()) {
            stopLive();
            return;
        }
        rx_.cancel();
        onLog(tr("Stop requested"));
    });
    // ---- The Live page's buttons and the live panel above the tabs (Freeze Pages or the player's controls, Stop,
    // Refresh every)
    connect(ui->livePage, &LivePage::startRequested, this, &MainWindow::startLive);
    connect(ui->livePage, &LivePage::stopRequested, this, &MainWindow::stopLive);
    connect(ui->stopLiveButton, &QPushButton::clicked, this, &MainWindow::stopLive);
    // The player of a replayed recording: Play and Pause, and the position, which the slider holds in ms. The step
    // buttons move the slider by its single step (1 s), so they go through valueChanged like every other move.
    connect(ui->playButton, &QPushButton::clicked, this, [this] { setReplayPaused(false); });
    connect(ui->pauseButton, &QPushButton::clicked, this, [this] { setReplayPaused(true); });
    connect(ui->positionSlider, &QSlider::valueChanged, this, &MainWindow::onPositionChosen);
    connect(ui->stepBackButton, &QToolButton::clicked, this, [this] {
        ui->positionSlider->setValue(ui->positionSlider->value() - ui->positionSlider->singleStep());
    });
    connect(ui->stepForwardButton, &QToolButton::clicked, this, [this] {
        ui->positionSlider->setValue(ui->positionSlider->value() + ui->positionSlider->singleStep());
    });
    // Refresh every (ms) takes effect at once: the engine reads the period at each pass of its pipeline loop
    connect(ui->refreshSpin, &QSpinBox::valueChanged, this, [this](int ms) {
        rx_.settings.live.updateMs = ms;      // saved with the other settings when the window closes
        live_.setUpdatePeriod(ms);
    });
    connect(ui->livePage, &LivePage::settingsRequested, this, &MainWindow::onSettings);
    connect(ui->livePage, &LivePage::prnSelected, this, &MainWindow::selectPrnEverywhere);
    connect(ui->freezeButton, &QPushButton::toggled, this, &MainWindow::updatePageAccess);
    // In live mode only the page on view follows the snapshots, so a page is brought up to date when its tab is
    // chosen (not while the pages are frozen)
    connect(ui->pages, &QTabWidget::currentChanged, this, [this] {
        if (liveMode() && !ui->freezeButton->isChecked()) refreshVisiblePage();
    });
    // ---- Live engine: its signals come from its own threads (snapshotReady and finished from the pipeline thread)
    connect(&live_, &LiveEngine::logMessage, this, &MainWindow::onLog, Qt::QueuedConnection);
    connect(&live_, &LiveEngine::snapshotReady, this, &MainWindow::onLiveSnapshot, Qt::QueuedConnection);
    connect(&live_, &LiveEngine::finished, this, &MainWindow::onLiveFinished, Qt::QueuedConnection);
    // ---- Exports (handled by the Position page), help, and a satellite chosen on the Overview
    connect(ui->actionExportCsv, &QAction::triggered, ui->positionPage, &PositionPage::exportCsv);
    connect(ui->actionExportKml, &QAction::triggered, ui->positionPage, &PositionPage::exportKml);
    connect(ui->actionAbout, &QAction::triggered, this, &MainWindow::onAbout);
    connect(ui->actionCodeReference, &QAction::triggered, this, &MainWindow::onCodeReference);
    // GNSS menu: triggered comes only from the user, not from updateActions() setting the ticks
    for (QAction* a : {ui->actionUseGps, ui->actionUseGalileo, ui->actionUseGlonass})
        connect(a, &QAction::triggered, this, [this, a] { onSystemChosen(a); });
    // Every page of the help file has an item in the Help menu, which opens it there. The page is kept as the
    // action's data, where test_gui checks that none of the help file's contents is missing from the menu.
    const std::pair<QAction*, const char*> helpPages[] = {
        {ui->actionAlgorithms, "how-it-works.html"},    {ui->actionSetupGuide, "index.html"},
        {ui->actionHelpHardware, "hardware.html"},      {ui->actionHelpSdrOptions, "sdr-options.html"},
        {ui->actionHelpConnect, "connect.html"},        {ui->actionHelpLiveSettings, "settings.html"},
        {ui->actionHelpTroubleshooting, "troubleshooting.html"}};
    for (const auto& entry : helpPages) {
        QAction* item = entry.first;
        item->setData(QString::fromLatin1(entry.second));
        connect(item, &QAction::triggered, this, [this, item] { openHelp(item->data().toString()); });
    }
    connect(ui->overviewPage, &OverviewPage::prnSelected, this, &MainWindow::selectPrnEverywhere);

    // ---- Batch receiver: signals mostly from the worker thread and the thread pool, so queued to the GUI thread
    connect(&rx_, &Receiver::logMessage, this, &MainWindow::onLog, Qt::QueuedConnection);
    connect(&rx_, &Receiver::progressChanged, this, &MainWindow::onProgress, Qt::QueuedConnection);
    connect(&rx_, &Receiver::stageCompleted, this, &MainWindow::onStageCompleted, Qt::QueuedConnection);

    // ---- Saved receiver settings and window layout (written by closeEvent()). On the first start the window takes
    // the form's size (1600 x 1000 in MainWindow.ui) cut to 90 % of the screen's free area, and the log dock about
    // six lines of text.
    QSettings qs;
    rx_.settings.load(qs);
    if (!restoreGeometry(qs.value("window/geometry").toByteArray()))
        resize(size().boundedTo(screen()->availableGeometry().size() * 0.9));   // first start: form size, if it fits
    if (!restoreState(qs.value("window/state").toByteArray()))
        resizeDocks({ui->logDock}, {fontMetrics().lineSpacing() * 6}, Qt::Vertical);   // the pages get the room
    // Nothing is open yet: actions to match, and every page in its empty state
    updateActions();
    refreshPages(-1);
}

MainWindow::~MainWindow()
{
    delete ui;
}

void MainWindow::setUpWindow()
{
    using icons::Glyph;
    const std::pair<QAction*, Glyph> actions[] = {
        {ui->actionOpen, Glyph::Open},     {ui->actionClose, Glyph::Close},     {ui->actionSettings, Glyph::Settings},
        {ui->actionRunAll, Glyph::Play},   {ui->actionAcquire, Glyph::Search},  {ui->actionTrack, Glyph::Track},
        {ui->actionDecode, Glyph::Decode}, {ui->actionSolve, Glyph::Position},  {ui->actionStartLive, Glyph::Live},
        {ui->actionStop, Glyph::Stop},     {ui->actionAbout, Glyph::About}};
    for (const auto& [action, glyph] : actions) action->setIcon(icons::icon(glyph));
    // The style sheet fills Live in green and Stop in red while they can be pressed, so there the icon is white; a
    // menu would show it white on its own surface, so it does without
    const std::tuple<QAction*, const char*, Glyph> filled[] = {{ui->actionStartLive, "liveTool", Glyph::Live},
                                                               {ui->actionStop, "stopTool", Glyph::Stop}};
    for (const auto& [action, name, glyph] : filled) {
        action->setIcon(icons::icon(glyph, Qt::white));
        action->setIconVisibleInMenu(false);
        ui->toolBar->widgetForAction(action)->setObjectName(QLatin1String(name));
    }
    ui->toolBar->setIconSize(QSize(20, 20));
    // The live panel: Freeze Pages, or the player's controls. The step buttons show only their icon; their text is
    // for screen readers.
    ui->freezeButton->setIcon(icons::icon(Glyph::Freeze, Qt::white));
    ui->playButton->setIcon(icons::icon(Glyph::Play));
    ui->pauseButton->setIcon(icons::icon(Glyph::Pause));
    ui->stopLiveButton->setIcon(icons::icon(Glyph::Stop, Qt::white));
    ui->stepBackButton->setIcon(icons::icon(Glyph::Back));
    ui->stepForwardButton->setIcon(icons::icon(Glyph::Forward));

    // What the receiver is doing, in words, at the right end of the toolbar
    auto* gap = new QWidget(ui->toolBar);
    gap->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    ui->toolBar->addWidget(gap);
    runState_ = new QLabel(ui->toolBar);
    runState_->setObjectName(QStringLiteral("runState"));
    runState_->setAccessibleName(tr("State of the receiver"));
    ui->toolBar->addWidget(runState_);

    // The mouse chooses a tab without giving it the focus; the keyboard still reaches it
    for (QTabWidget* tabs : findChildren<QTabWidget*>()) {
        tabs->tabBar()->setFocusPolicy(Qt::TabFocus);
        tabs->tabBar()->setDrawBase(false);
    }
    ui->centralwidget->setFocus();           // else the tabs, first in the tab order, would start with it
}

std::array<MainWindow::ThemeItem, 3> MainWindow::themeItems() const
{
    return {{{ui->actionThemeSystem, Theme::Choice::System, "system"},
             {ui->actionThemeLight, Theme::Choice::Light, "light"},
             {ui->actionThemeDark, Theme::Choice::Dark, "dark"}}};
}

void MainWindow::chooseTheme(Theme::Choice choice)
{
    for (const ThemeItem& t : themeItems())
        if (t.choice == choice) t.item->setChecked(true);
    Theme::choose(choice);
    setStyleSheet(Theme::current().styleSheet());
}

void MainWindow::showRunState(bool paused, bool frozen)
{
    // The words, and the name by which the style sheet colours them
    const auto show = [this](const QString& text, const char* state) {
        runState_->setText(text);
        if (runState_->property("state").toString() == QLatin1String(state)) return;
        runState_->setProperty("state", QLatin1String(state));
        runState_->style()->unpolish(runState_);         // a changed property has to be asked for
        runState_->style()->polish(runState_);
    };
    if (worker_) show(tr("Processing"), "busy");
    else if (paused) show(tr("Paused"), "held");
    else if (frozen) show(tr("Pages frozen"), "held");
    else if (liveMode()) show(replayMode_ ? tr("Playing") : tr("Live"), "live");
    else show(rx_.source.isOpen() ? tr("Ready") : tr("No recording"), "ready");
}

void MainWindow::openInitialFile(const QString& commandLinePath)
{
    // 1. The file named on the command line
    if (!commandLinePath.isEmpty() && openFile(commandLinePath)) return;
    // 2. The last recording opened, if it is still there
    QSettings qs;
    const QString last = qs.value("lastFile").toString();
    if (!last.isEmpty() && QFileInfo::exists(last) && openFile(last)) return;
    // 3. Look for a recording next to (or a few levels above) the executable and in the working directory
    // (the program's directory and up to four above it). The search is skipped if the user closed the recording.
    QStringList dirs{QDir::currentPath()};
    QDir d(QCoreApplication::applicationDirPath());
    for (int i = 0; i < 5; ++i) {
        dirs << d.absolutePath();
        if (!d.cdUp()) break;
    }
    if (qs.contains("lastFile") && last.isEmpty()) dirs.clear();    // closed by the user: stay empty
    // The first directory that has one gives its smallest .bin file over 10 MiB (QDir::Size lists the largest first,
    // Reversed the smallest). Both name patterns feed one list, so a name holding fs and IF is not preferred to any
    // other .bin file. Only that file is tried, whether or not it opens.
    for (const QString& dir : dirs) {
        const QFileInfoList files = QDir(dir).entryInfoList({"*fs*if*.bin", "*.bin"}, QDir::Files, QDir::Size | QDir::Reversed);
        for (const QFileInfo& f : files)
            if (f.size() > 10 * 1024 * 1024) {
                openFile(f.absoluteFilePath());
                return;
            }
    }
    // Nothing found: tell the user how to open one
    onLog(tr("Use File > Open to load a recording. Sampling and IF frequencies are read from file names such as "
             "\"...-fs38_192-if9_55.bin\" (MHz)."));
}

bool MainWindow::openFile(const QString& path)
{
    // The receiver's source and results must not change under a batch or live run
    if (worker_ || liveMode()) return false;
    QString err;
    if (!rx_.openFile(path, &err)) {
        QMessageBox::warning(this, tr("Open recording"), err);
        return false;
    }
    // Receiver::openFile() dropped every result: no stage is readable, and every page is refreshed (emptied)
    setReadableStage(Receiver::StageNone);
    QSettings().setValue("lastFile", path);
    setWindowTitle(tr("Software GPS Receiver - %1").arg(QFileInfo(path).fileName()));
    stageLabel_->setText(tr("Opened %1 - press F5 (Run all) to process").arg(QFileInfo(path).fileName()));
    refreshPages(-1);
    updateActions();
    return true;
}

void MainWindow::onOpen()
{
    // Start in the folder of the last file chosen here, else in that of the recording named in the settings
    QSettings qs;
    const QString dir = qs.value("lastDir", QFileInfo(rx_.settings.fileName).absolutePath()).toString();
    const QString fn = QFileDialog::getOpenFileName(this, tr("Open recorded IF samples"), dir,
                                                    tr("Sample files (*.bin *.dat *.raw *.bb *.int8 *.iq);;All files (*)"));
    if (fn.isEmpty()) return;
    qs.setValue("lastDir", QFileInfo(fn).absolutePath());
    openFile(fn);
}

void MainWindow::closeRecording()
{
    if (worker_ || liveMode()) return;
    // Name for the log, taken before the source forgets it
    const QString name = rx_.source.isLive() ? tr("the live stream") : QFileInfo(rx_.source.path()).fileName();
    // Free the memory: the live engine's sample buffer and kept state, the receiver's samples and results
    live_.release();
    rx_.closeFile();
    pendingAcq_ = AcquisitionOutput();
    havePendingAcq_ = false;
    setReadableStage(Receiver::StageNone);
    // Back to the empty form: plots, tables and the texts pages rewrote (PageBase::clearContents())
    for (PageBase* p : pages_) p->clearContents();
    // Saved empty (not removed): openInitialFile() then opens nothing at the next start
    QSettings().setValue("lastFile", QString());
    setWindowTitle(tr("Software GPS Receiver"));
    stageLabel_->setText(tr("Ready"));
    onLog(tr("Closed %1: results, plots and sample buffers cleared").arg(name));
    refreshPages(-1);
    updateActions();
}

void MainWindow::onSettings()
{
    if (worker_ || liveMode()) return;
    SettingsDialog dlg(rx_.settings, this);
    if (dlg.exec() != QDialog::Accepted) return;
    applySettings(dlg.settings(), tr("Settings changed: %1").arg(dlg.settings().summary()));
}

void MainWindow::onSystemChosen(QAction* item)
{
    if (worker_ || liveMode()) return;
    bool gps = ui->actionUseGps->isChecked();
    bool galileo = ui->actionUseGalileo->isChecked();
    bool glonass = ui->actionUseGlonass->isChecked();
    // A GLONASS recording is centred on its own band, near 1602 MHz, so GLONASS is searched for alone: ticking it
    // clears GPS and Galileo, and ticking either of those clears GLONASS
    if (item->isChecked()) {
        if (item == ui->actionUseGlonass) gps = galileo = false;
        else glonass = false;
    }
    Constellations chosen;
    QString name;
    if (glonass) {
        chosen = Constellations::GlonassOnly;
        name = tr("GLONASS only");
    } else if (gps && galileo) {
        chosen = Constellations::GpsGalileo;
        name = tr("GPS and Galileo");
    } else if (gps) {
        chosen = Constellations::GpsOnly;
        name = tr("GPS only");
    } else if (galileo) {
        chosen = Constellations::GalileoOnly;
        name = tr("Galileo only");
    } else {
        // The last system was unticked: one must stay, so updateActions() ticks it again
        onLog(tr("At least one system must be searched for: %1 stays on").arg(item->text().remove(QLatin1Char('&'))));
        updateActions();
        return;
    }
    if (chosen == rx_.settings.constellations) {
        updateActions();
        return;
    }
    ReceiverSettings ns = rx_.settings;
    ns.constellations = chosen;
    applySettings(ns, tr("Searching for %1").arg(name));
}

void MainWindow::applySettings(const ReceiverSettings& ns, const QString& change)
{
    // The sample format and the bytes skipped at the start change how the recording is read, so it is opened again.
    // A live stream left open by a radio run is not a file and is never reopened.
    const bool reopen = rx_.source.isOpen() && !rx_.source.isLive() && (ns.format != rx_.settings.format || ns.skipBytes != rx_.settings.skipBytes);
    rx_.settings = ns;
    QSettings qs;
    rx_.settings.save(qs);
    // Either way the results no longer match the settings and are dropped (reopen() drops them too)
    if (reopen) {
        QString err;
        if (!rx_.reopen(&err)) QMessageBox::warning(this, tr("Settings"), err);
    } else {
        rx_.resetResults();
    }
    setReadableStage(Receiver::StageNone);
    onLog(tr("%1 - results cleared").arg(change));
    refreshPages(-1);
    updateActions();
}

void MainWindow::startRun(int target, bool fromScratch)
{
    if (worker_ || liveMode()) return;
    // No recording yet: ask for one, and give up if none was chosen
    if (!rx_.source.isOpen()) {
        onOpen();
        if (!rx_.source.isOpen()) return;
    }
    // first stage that must be (re)computed
    // (the stage after the last readable one, or the target itself when the user asks for an earlier stage again)
    int from = fromScratch ? int(Receiver::StageAcquired) : std::min(target, readableStage() + 1);
    from = std::max(from, int(Receiver::StageAcquired));
    // The worker will rewrite the results of 'from' and later stages: the receiver forgets them and the pages stop
    // reading them before the thread starts. The pages are refreshed so they no longer show them either.
    rx_.invalidateFrom(from);
    setReadableStage(from - 1);
    refreshPages(-1);
    setWorkerRunning(true);
    // A Stop pressed during an earlier run's decoding or solving, which do not look at the flag, must not stop this one
    rx_.clearCancel();
    runTarget_ = target;
    // The worker calls the run function of the target stage; it runs the earlier stages it still lacks first. Its
    // signals (progress, stage completed, log) reach this window queued; QThread::finished ends the run here.
    worker_ = QThread::create([this, target] {
        switch (target) {
        case Receiver::StageAcquired: rx_.runAcquisition(); break;
        case Receiver::StageTracked: rx_.runTracking(); break;
        case Receiver::StageDecoded: rx_.runNavigation(); break;
        default: rx_.runPvt(); break;
        }
    });
    connect(worker_, &QThread::finished, this, &MainWindow::onRunFinished);
    // The progress panel replaces the status line until onRunFinished()
    overallBar_->setValue(0);
    stageBar_->setValue(0);
    stageCaption_->setText(Receiver::stageName(from));
    overallText_->setText(tr("Starting..."));
    stageText_->clear();
    stageLabel_->setVisible(false);
    progressPanel_->setVisible(true);
    runTimer_.start();
    updateActions();                  // worker_ is set: only Stop of the processing actions stays enabled
    worker_->start();
}

void MainWindow::onRunFinished()
{
    // The thread has ended; its object goes once control is back in the event loop
    worker_->deleteLater();
    worker_ = nullptr;
    setWorkerRunning(false);
    progressPanel_->setVisible(false);
    stageLabel_->setVisible(true);
    // onStageCompleted() has normally raised the readable stage already; in any case whatever stage the receiver
    // reached is readable now that no thread writes to it
    if (rx_.stage() > readableStage()) setReadableStage(rx_.stage());
    const QString took = formatDuration(runTimer_.elapsed() / 1000.0);
    // Stopped only if the run ended short of its target: decoding and solving do not look at the flag
    const bool stopped = rx_.isCancelled() && rx_.stage() < runTarget_;
    stageLabel_->setText(stopped ? tr("Stopped after %1").arg(took)
                                 : tr("Finished (stage %1 of 4) in %2").arg(readableStage()).arg(took));
    // The Overview and the stage 4 pages tell why no position was solved only once no worker runs (they test
    // workerRunning()), so they are refreshed again now
    ui->overviewPage->refresh();
    refreshPages(Receiver::StageSolved);
    updateActions();
}

void MainWindow::onStageCompleted(int stage)
{
    // This stage's results are final: the later stages of the run only read them. The Overview (a stage 0 page) sums
    // up every stage, so it is refreshed as well.
    if (stage > readableStage()) setReadableStage(stage);
    refreshPages(stage);
    ui->overviewPage->refresh();
}

void MainWindow::startLive()
{
    if (worker_ || liveMode()) return;
    live_.stop();                     // threads of a run that ended by itself
    // A replay needs a recording: ask for one if none is open, or if the source is still a radio's stream
    if (rx_.settings.live.source == LiveSourceKind::Replay && (!rx_.source.isOpen() || rx_.source.isLive())) {
        onOpen();
        if (!rx_.source.isOpen() || rx_.source.isLive()) return;
    }
    // Start from nothing: the snapshots will fill the results in again
    rx_.resetResults();
    setReadableStage(Receiver::StageNone);
    ui->livePage->clearContents();
    // The engine switches rx_.source to the live stream (or to paced reading of the recording) and reads it from its
    // own threads until stopped. A replay waits at the end of its recording, to be moved back or stopped from here.
    QString err;
    live_.setHoldAtEnd(true);
    if (!live_.start(rx_.settings, &rx_.source, &err)) {
        ui->livePage->setMessage(tr("Could not start"));
        onLog(err);
        if (rx_.settings.live.source == LiveSourceKind::Usrp)
            err += tr("\n\nTo try live mode without a radio, open a recording and set Live source to "
                      "\"Replay the open recording in real time\" in Settings > Live.");
        QMessageBox::warning(this, tr("Live"), err);
        updateActions();
        return;
    }
    // Live mode: plots locked (updateActions() -> updatePageAccess()), and they keep a view the user zoomed to
    setLiveMode(true);
    PlotWidget::setKeepUserView(true);
    // A replay gets the player's controls: the slider spans the recording in ms and starts at its beginning. Blocked,
    // as setting it up is no move of the replay.
    replayMode_ = live_.isReplay();
    lastSeek_ = 0;
    replayLagSec_ = 0;
    if (replayMode_) {
        const QSignalBlocker block(ui->positionSlider);
        ui->positionSlider->setRange(0, int(std::min(live_.replayLength() * 1000.0, 2.0e9)));
        ui->positionSlider->setValue(0);
        // Room for the longest text the label shows for this recording, so that the slider beside it keeps its
        // length when the label says how far the receiver has to go (at most a minute, see LiveEngine::seek())
        const QString length = formatPosition(live_.replayLength(), live_.replayLength() >= 60.0);
        ui->positionLabel->setMinimumWidth(ui->positionLabel->fontMetrics().horizontalAdvance(
            tr("%1 of %2").arg(length, length) + tr(" - tracking up to it, %1 to go").arg(formatPosition(60.0, false))));
        showPosition();
    }
    // Refresh every shows the period from the settings; blocked so that this does not echo back to the engine
    {
        const QSignalBlocker block(ui->refreshSpin);
        ui->refreshSpin->setValue(rx_.settings.live.updateMs);
    }
    // What the Overview shows in place of the file name; empty for a replay (the recording's name is shown) and for
    // the HackRF and the Signal Hound
    rx_.liveDescription = rx_.settings.live.source == LiveSourceKind::GpsSim ? tr("Live stream from GPSSim at %1").arg(rx_.settings.live.tcpHost)
                          : rx_.settings.live.source == LiveSourceKind::Usrp ? tr("Live stream from %1").arg(rx_.settings.live.deviceArgs)
                                                                           : QString();
    ui->livePage->setRunning(true);
    ui->livePage->setMessage(tr("Starting..."));
    showPage(ui->livePage);
    stageLabel_->setText(tr("Live"));
    // Every page shows the (empty) results once; from here on only the page on view follows the snapshots
    refreshPages(-1);
    updateActions();
}

void MainWindow::stopLive()
{
    if (!liveMode()) return;
    // Blocks until the engine's threads have ended; the pipeline thread publishes its final snapshot and emits
    // finished on the way out
    live_.stop();                     // onLiveFinished follows with the final snapshot
}

void MainWindow::onLiveSnapshot()
{
    // Several snapshotReady signals may be queued: the first call takes the newest snapshot, later ones find none
    LiveSnapshot snap;
    if (!live_.takeSnapshot(snap)) return;
    const LiveStatus status = snap.status;
    // The last snapshot of a run is always shown, and a replay is paused instead of frozen
    const bool frozen = ui->freezeButton->isChecked() && status.running && !status.replay;
    // The Live page's state line and signal history follow the stream even while frozen
    ui->livePage->setStatus(status, snap.channels, frozen);
    if (status.replay && replayMode_) showReplayStatus(status);
    if (frozen) {
        // A snapshot carries acquisition results only when they changed: keep the newest for when the pages follow
        // again, and drop the rest
        if (snap.hasAcq) {
            pendingAcq_ = std::move(snap.acq);
            havePendingAcq_ = true;
        }
        return;
    }
    // Acquisition results held back while frozen go in with this snapshot, unless it brings newer ones
    if (havePendingAcq_ && !snap.hasAcq) {
        snap.acq = std::move(pendingAcq_);
        snap.hasAcq = true;
    }
    havePendingAcq_ = false;
    // The snapshot replaces the receiver's results here in the GUI thread, so the pages may read up to its stage
    const int stage = snap.stage;
    rx_.applyLiveSnapshot(std::move(snap));
    setReadableStage(stage);
    refreshVisiblePage();
}

void MainWindow::refreshVisiblePage()
{
    // Timed: the status bar shows how long the page took to refresh
    QElapsedTimer t;
    t.start();
    auto* current = qobject_cast<PageBase*>(pageAt(ui->pages->currentIndex()));
    if (current) current->refresh();
    // So are the pages of plots open in windows of their own, which are in view as well: each page once
    QList<PageBase*> done{current};
    for (PopOutWindow* w : findChildren<PopOutWindow*>(Qt::FindDirectChildrenOnly)) {
        PageBase* p = w->page();
        if (p && !done.contains(p)) {
            done << p;
            p->refresh();
        }
    }
    stageLabel_->setText(tr("Live - display refresh %1 ms").arg(t.elapsed()));
}

void MainWindow::onLiveFinished(const QString& reason)
{
    liveReason_ = reason;
    // Join the engine's threads (needed when the run ended by itself; after stopLive() there is nothing left to join)
    live_.stop();
    onLiveSnapshot();                 // whatever arrived last
    leaveLive();
    // Set after leaveLive(), whose page refresh writes the refresh time into the status line
    ui->livePage->setMessage(tr("Stopped: %1").arg(reason));
    stageLabel_->setText(tr("Live stopped: %1").arg(reason));
}

void MainWindow::setReplayPaused(bool paused)
{
    if (!liveMode() || !replayMode_) return;
    // The engine's log says where: it pauses a moment after the last position shown here
    live_.setPaused(paused);
    // Play and Pause change places, and the plots are locked or unlocked
    updatePageAccess();
}

void MainWindow::onPositionChosen(int ms)
{
    if (!liveMode() || !replayMode_) return;
    // The engine makes only the newest move asked for, so every step of a drag can go to it as it comes
    lastSeek_ = live_.seek(ms / 1000.0);
    showPosition();
}

void MainWindow::showReplayStatus(const LiveStatus& status)
{
    // The slider follows the replay; blocked, so that this is not taken for a move
    if (!ui->positionSlider->isSliderDown() && status.seeksDone == lastSeek_) {
        const QSignalBlocker block(ui->positionSlider);
        ui->positionSlider->setValue(int(std::min(std::round(status.streamSec * 1000.0), 2.0e9)));
    }
    // How far the receiver still has to track to the place it was moved to. A snapshot from before the last move
    // asked for says nothing about that, and lag at other times is a channel just started, not a move.
    replayLagSec_ = status.arriving && status.seeksDone == lastSeek_ ? status.lagMs / 1000.0 : 0.0;
    showPosition();
    // At the end of the recording the engine pauses by itself: the buttons and the pages follow
    if (ui->playButton->isEnabled() != live_.isPaused()) updatePageAccess();
}

void MainWindow::showPosition()
{
    const double total = ui->positionSlider->maximum() / 1000.0;
    const bool minutes = total >= 60.0;
    QString text = tr("%1 of %2").arg(formatPosition(ui->positionSlider->value() / 1000.0, minutes),
                                      formatPosition(total, minutes));
    // After a move further than the channels track in a moment, they are on their way to the new place
    if (replayLagSec_ >= 0.2) text += tr(" - tracking up to it, %1 to go").arg(formatPosition(replayLagSec_, false));
    ui->positionLabel->setText(text);
}

void MainWindow::leaveLive()
{
    setLiveMode(false);
    // The player goes back to how a new window has it: no recording to span, nothing to say
    replayMode_ = false;
    {
        const QSignalBlocker block(ui->positionSlider);
        ui->positionSlider->setRange(0, 0);
    }
    ui->positionLabel->clear();
    ui->positionLabel->setMinimumWidth(0);
    PlotWidget::setKeepUserView(false);
    ui->livePage->setRunning(false);
    // Unchecking emits toggled -> updatePageAccess(): with live mode off it hides the panel and enables the pages
    ui->freezeButton->setChecked(false);
    // The page on view, once more with live mode off
    refreshVisiblePage();
    updateActions();
}

void MainWindow::refreshPages(int stage)
{
    // Stage 0 pages (Overview, Live, Raw signal, C/A codes) are refreshed only when every page is
    QApplication::setOverrideCursor(Qt::WaitCursor);
    for (PageBase* p : pages_)
        if (stage < 0 || p->stage() == stage) p->refresh();
    QApplication::restoreOverrideCursor();
}

void MainWindow::updateActions()
{
    // busy: a batch run or a live run owns the receiver, so nothing may change its source, settings or results
    const bool live = liveMode();
    const bool busy = worker_ != nullptr || live;
    const bool open = rx_.source.isOpen() && !rx_.source.isLive();   // the batch stages need a whole recording
    ui->actionOpen->setEnabled(!busy);
    ui->actionClose->setEnabled(!busy && rx_.source.isOpen());      // also closes a stream left by a radio run
    ui->actionSettings->setEnabled(!busy);
    ui->actionStartLive->setEnabled(!busy);
    ui->actionRunAll->setEnabled(!busy && open);
    ui->actionAcquire->setEnabled(!busy && open);
    ui->actionTrack->setEnabled(!busy && open);
    ui->actionDecode->setEnabled(!busy && open);
    ui->actionSolve->setEnabled(!busy && open);
    ui->actionStop->setEnabled(busy);
    // The GNSS menu ticks the systems the settings search for, which may change only while nothing runs. Opening a
    // recording can change them (Receiver::openFile() gives one named "glonass" GLONASS only), so they are read back
    // here every time.
    ui->actionUseGps->setChecked(rx_.settings.useGps());
    ui->actionUseGalileo->setChecked(rx_.settings.useGalileo());
    ui->actionUseGlonass->setChecked(rx_.settings.useGlonass());
    for (QAction* a : {ui->actionUseGps, ui->actionUseGalileo, ui->actionUseGlonass}) a->setEnabled(!busy);
    // The Position page exports the solutions; only when they are complete and nothing replaces them
    const bool solved = !busy && readableStage() >= Receiver::StageSolved;
    ui->actionExportCsv->setEnabled(solved);
    ui->actionExportKml->setEnabled(solved);
    updatePageAccess();
}

// While a live run updates the pages, their plots are locked: each refresh draws them afresh, so they cannot be
// examined closely. What the pages show can still be chosen (satellite, channel, time), and a plot opened in its own
// window. The Freeze Pages button above the tabs, there only during a live run, holds the pages still and unlocks the
// plots (green: following the receiver, red: frozen); Stop Live beside it ends the run and Refresh every sets how
// often the pages and the position update.
// A replayed recording has no Freeze Pages: it can be paused instead, which stops the recording itself, so nothing
// is missed while the pages are used. Its panel is a player: Play, Pause, Stop, and the position with its slider.
void MainWindow::updatePageAccess()
{
    const bool live = liveMode();
    const bool replay = live && replayMode_;
    const bool paused = replay && live_.isPaused();
    const bool frozen = !replay && ui->freezeButton->isChecked();
    ui->freezePanel->setVisible(live);
    ui->freezeButton->setVisible(!replay);
    for (QWidget* w : {static_cast<QWidget*>(ui->playButton), static_cast<QWidget*>(ui->pauseButton),
                       static_cast<QWidget*>(ui->stepBackButton), static_cast<QWidget*>(ui->positionSlider),
                       static_cast<QWidget*>(ui->stepForwardButton), static_cast<QWidget*>(ui->positionLabel)})
        w->setVisible(replay);
    // Of Play and Pause, the one that would change nothing is off
    ui->playButton->setEnabled(paused);
    ui->pauseButton->setEnabled(replay && !paused);
    // Stop is one of the player's three buttons; beside Freeze Pages it is Stop Live
    ui->stopLiveButton->setText(replay ? tr("Stop") : tr("Stop Live"));
    // The theme's style sheet colours the button green, and red while checked (frozen)
    ui->freezeButton->setText(frozen ? tr("Pages Freezed") : tr("Freeze Pages"));
    for (PageBase* p : pages_) p->setPlotsLocked(live && !frozen && !paused);
    showRunState(paused, live && frozen);
}

void MainWindow::onLog(const QString& text)
{
    // Each line starts with the time of day, to the millisecond; the log is plain text
    ui->logView->appendPlainText(QStringLiteral("[%1] %2").arg(QDateTime::currentDateTime().toString("hh:mm:ss.zzz"), text));
}

void MainWindow::onProgress(const RunProgress& p)
{
    if (!worker_) return;                  // queued from a run that has already finished
    overallBar_->setValue(p.overallPercent);
    stageBar_->setValue(p.stagePercent);
    stageCaption_->setText(p.stage);
    // Row 1: "Step 2 of 4: Tracking  -  elapsed 0:12, about 1:05 left"; the receiver gives a negative remaining time
    // until it can estimate one. Row 2: what the stage is doing, in full in the tooltip as the label may cut it off.
    const QString left = p.remainingSec >= 0 ? tr("about %1 left").arg(formatDuration(p.remainingSec)) : tr("estimating the time left");
    overallText_->setText(tr("Step %1 of %2: %3  -  elapsed %4, %5")
                              .arg(p.step).arg(p.steps).arg(p.stage, formatDuration(p.elapsedSec), left));
    stageText_->setText(p.detail);
    stageText_->setToolTip(p.detail);
}

void MainWindow::selectPrnEverywhere(int prn)
{
    ui->acquisitionPage->selectPrn(prn);
    ui->trackingPage->selectPrn(prn);
    ui->bitSyncPage->selectPrn(prn);
    ui->navMessagePage->selectPrn(prn);
    ui->satellitesPage->selectPrn(prn);
    ui->globePage->selectPrn(prn);
    // Tracking shows the most about one satellite; before tracking results exist, Acquisition does
    showPage(readableStage() >= Receiver::StageTracked ? static_cast<QWidget*>(ui->trackingPage)
                                                        : static_cast<QWidget*>(ui->acquisitionPage));
}

QWidget* MainWindow::pageAt(int tab) const
{
    // widget() is nullptr for an index out of range, and the cast of nullptr is nullptr
    auto* area = qobject_cast<QScrollArea*>(ui->pages->widget(tab));
    return area ? area->widget() : nullptr;
}

void MainWindow::showPage(QWidget* page)
{
    for (int i = 0; i < ui->pages->count(); ++i)
        if (pageAt(i) == page) ui->pages->setCurrentIndex(i);
}

void MainWindow::captureScreenshots(const QString& dir, int liveSeconds, bool usrp)
{
    if (!rx_.source.isOpen() && !usrp) return;
    QDir().mkpath(dir);
    if (liveSeconds > 0) {
        // Live: run for liveSeconds while a local event loop delivers the snapshots to this window
        rx_.settings.live.source = usrp ? LiveSourceKind::Usrp : LiveSourceKind::Replay;
        startLive();
        QEventLoop loop;
        QTimer::singleShot(liveSeconds * 1000, &loop, &QEventLoop::quit);
        loop.exec();
    } else {
        // Same threaded path as "Run all", including the per-stage page refreshes
        startRun(Receiver::StageSolved, true);
        // A local event loop runs until the worker ends; onRunFinished() was connected first, so it has run by then
        if (worker_ && !worker_->isFinished()) {
            QEventLoop loop;
            connect(worker_, &QThread::finished, &loop, &QEventLoop::quit);
            loop.exec();
        }
    }
    QCoreApplication::processEvents();
    // A tab title as part of a file name: "Bit sync && data bits" -> "Bit_sync__data_bits", "C/A codes" -> "C-A_codes"
    auto safe = [](QString s) { return s.replace('&', "").replace('/', '-').replace(' ', '_'); };
    // Every tab, and every sub-tab of a page that has a tab widget of its own; events are processed after each
    // switch so that the page shows (and, in live mode, refreshes) before it is grabbed
    int shot = 0;
    for (int i = 0; i < ui->pages->count(); ++i) {
        ui->pages->setCurrentIndex(i);
        QCoreApplication::processEvents();
        QWidget* page = pageAt(i);
        QTabWidget* sub = page->findChild<QTabWidget*>();
        const int nSub = sub ? sub->count() : 1;
        for (int k = 0; k < nSub; ++k) {
            if (sub) sub->setCurrentIndex(k);
            QCoreApplication::processEvents();
            QString name = QStringLiteral("%1_%2").arg(++shot, 2, 10, QLatin1Char('0')).arg(safe(ui->pages->tabText(i)));
            if (sub) name += QLatin1Char('_') + safe(sub->tabText(k));
            if (liveSeconds > 0) {                 // let a fresh snapshot reach this page
                QEventLoop loop;
                QTimer::singleShot(1200, &loop, &QEventLoop::quit);
                loop.exec();
            }
            // The whole window, with toolbar, log and status bar, as it stands
            grab().save(QDir(dir).filePath(name + QStringLiteral(".png")));
        }
        if (sub) sub->setCurrentIndex(0);
    }
    ui->pages->setCurrentIndex(0);
    // End the live run; processing events delivers the queued finished signal to onLiveFinished()
    if (liveSeconds > 0) {
        stopLive();
        QCoreApplication::processEvents();
    }
}

void MainWindow::openHelp(const QString& topic)
{
    // hh.exe opens a page inside a .chm with the syntax "file.chm::/page.html". It runs as a process of its own.
    const QString chm = QDir::toNativeSeparators(QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("SoftGpsReceiver.chm")));
    if (!QFileInfo::exists(chm) || !QProcess::startDetached(QStringLiteral("hh.exe"), {chm + QStringLiteral("::/") + topic}))
        QMessageBox::warning(this, tr("Help"), tr("Could not open %1. Building it needs Microsoft HTML Help Workshop.").arg(chm));
}

QString MainWindow::referenceIndex()
{
    const QString page = QStringLiteral("docs/reference/html/index.html");
    // The program's directory and up to four above it, as for a recording (openInitialFile())
    QStringList dirs;
    QDir d(QCoreApplication::applicationDirPath());
    for (int i = 0; i < 5; ++i) {
        dirs << d.absolutePath();
        if (!d.cdUp()) break;
    }
#ifdef GNSS_SOURCE_DIR
    dirs << QStringLiteral(GNSS_SOURCE_DIR);
#endif
    for (const QString& dir : dirs) {
        const QFileInfo index(QDir(dir).filePath(page));
        if (index.isFile()) return index.absoluteFilePath();
    }
    return {};
}

void MainWindow::onCodeReference()
{
    const QString index = referenceIndex();
    if (index.isEmpty()) {
        QString where = tr("the program's folder and the four folders above it");
#ifdef GNSS_SOURCE_DIR
        where += tr(", and the source folder it was built from (%1)")
                     .arg(QDir::toNativeSeparators(QStringLiteral(GNSS_SOURCE_DIR)));
#endif
        QMessageBox::warning(this, tr("Code reference"),
                             tr("The code reference, docs\\reference\\html\\index.html, was not found in %1. It is "
                                "built from the code with: cmake --build <build folder> --target docs").arg(where));
        return;
    }
    if (!QDesktopServices::openUrl(QUrl::fromLocalFile(index)))
        QMessageBox::warning(this, tr("Code reference"),
                             tr("Could not open %1 in the web browser.").arg(QDir::toNativeSeparators(index)));
}

void MainWindow::onAbout()
{
    // Rich text; %1 is the Qt version the program was compiled with
    QMessageBox::about(this, tr("About Software GPS Receiver"),
                       tr("<h3>Software GPS Receiver</h3>"
                          "<p>A GPS L1 C/A and Galileo E1 receiver for recorded IF samples or a live USRP, built to expose every "
                          "step of the signal processing: raw signal statistics, C/A code generation, FFT-based "
                          "acquisition, FLL-assisted PLL / DLL tracking, bit synchronisation, LNAV decoding with "
                          "parity, ephemeris/almanac/health, satellite orbits, pseudoranges and least-squares "
                          "position, velocity and time.</p>"
                          "<p>Reference: IS-GPS-200; Galileo OS SIS ICD Issue 2.1; K. Borre et al., <i>A Software-Defined GPS and Galileo Receiver</i>; "
                          "E. D. Kaplan, <i>Understanding GPS</i>.</p>"
                          "<p>Built with Qt %1.</p>").arg(QT_VERSION_STR));
}

void MainWindow::closeEvent(QCloseEvent* e)
{
    // No thread may use the receiver after this: the live engine's threads are joined, and a batch run is told to
    // stop and waited for (the window stays until its stage notices the cancel flag)
    live_.stop();
    if (worker_) {
        rx_.cancel();
        worker_->wait();
    }
    // Plots open in windows of their own go back to their pages, and the windows close with this one
    for (PopOutWindow* w : findChildren<PopOutWindow*>(Qt::FindDirectChildrenOnly)) w->close();
    // Restored by the constructor at the next start; the settings include Refresh every (live.updateMs)
    QSettings qs;
    qs.setValue("window/geometry", saveGeometry());
    qs.setValue("window/state", saveState());
    for (const auto& [item, choice, name] : themeItems())
        if (item->isChecked()) qs.setValue("window/theme", QLatin1String(name));
    rx_.settings.save(qs);
    e->accept();
}

} // namespace gui
