/// @file test_gui.cpp
/// @brief test_gui: tests that drive the real widgets of the GUI (MainWindow, its pages and LivePage).
///
/// Tests that drive the real widgets. With QT_QPA_PLATFORM=offscreen they need no display. The program is built from
/// this file and the GUI sources when CMake runs with -DGNSS_BUILD_TESTS=ON (and the GUI on); CTest runs it without
/// arguments, with QT_QPA_PLATFORM=offscreen.
///
///     test_gui                                   how Galileo satellites are shown, from made-up results; that the
///                                                window fits a small screen; that live mode keeps a processor free;
///                                                the player of a replayed recording, on a made-up signal
///     test_gui <file.bin>                        also File > Close recording: after processing a recording and after
///                                                replaying it live, the window must match a freshly started one. The
///                                                file needs a fix within 800 MB, so about 16 MS/s of int8 samples at
///                                                most
///     test_gui <file.bin> <uhd.dll> <iq.bin>     also the same after a stream, with tests/fake_uhd and a file for it
///
/// Tests that always run:
/// - testGalileoLabels(): Galileo and GPS satellites with the same number are told apart in names, chart axes, the
///   Live and Acquisition tables, the sky plot and the Navigation page's wording (no recording needed).
/// - testWindowFits(): the main window can shrink to a 1280 x 720 screen, and every page scrolls inside its tab.
/// - testHelpMenu(): every page of the help file has an item in the Help menu, and every item opens one; Help > Code
///   reference finds the documentation generated from the code.
/// - testGnssMenu(): the GNSS menu's ticks choose the systems searched for, with GLONASS on its own.
/// - testPopOut(): every plot opens in a window of its own and goes back to the same place when it closes.
/// - testPlotLock(): a locked plot can be read, clicked, copied and popped out, but its view does not change.
/// - testLiveChoices(): the satellite, the channel, the time and the subframe chosen on a page stay chosen while a
///   live run refreshes it.
/// - testPlotRedraw(): a plot is drawn again after every kind of change, though repaints copy a kept image.
/// - testGlobe(): the Globe page's globe: the continents, the view to scale and the right way round, turning and
///   zooming with the mouse, clicks on satellites, the receiver, redrawing, speed, and the page's place.
/// - testThemes(): the colours of the light and the dark theme, the choices in View > Theme, and the choice saved.
/// - testPositionTime(): the Position page's date and time in the chosen time zone, the GPS week offered, chosen,
///   remembered or settled by the recording, and the plots' time axes.
/// - testCoreReservation(): CoreReservation keeps the other threads off one processor and releases it (Windows only).
/// - testPlayer(): the live panel of a replayed recording, on a made-up GPS signal: Play, Pause and Stop in place of
///   Freeze Pages, the plots locked while it plays, a channel chosen meanwhile, the position moved with the step
///   buttons, the slider, a click on it and the keyboard, the pause at the end of the recording, and a fresh window
///   after closing.
///
/// With a recording (main() first copies at most its first 800 MiB into a temporary directory, as the tests move the
/// file about):
/// - testBatch(): processes the recording, closes it, and checks that the window is as fresh, the memory and the file
///   are released, a second run gives identical fixes, and settings changed with nothing open bring nothing back. On
///   the way, the Tracking page draws only the tabs in view, and a channel chosen on its Correlator shape tab is
///   computed at once.
/// - testNextStart(): a program started after a close opens nothing, while a first start still finds a recording.
/// - testReplay(): replays the recording live until a fix; checks the locked plots, a satellite and a time chosen
///   while it plays, the disabled GNSS menu, Pause and Play, the fix kept when the position is moved back and forward,
///   a plot in a window of its own following the run, Stop, the reserved processor, and closing after the run.
/// - testStream(): with uhd.dll (the fake_uhd build) and iq.bin, streams from the stand-in USRP, checks Freeze
///   Pages, which a radio has in place of the player, and closes after it.
///
/// Inputs: `<file.bin>` a recording whose name gives its sampling frequency and IF (ReceiverSettings::parseFileName())
/// and which gives a fix within its first 800 MiB, also when replayed in real time (within 90 s); `<uhd.dll>` the
/// stand-in driver built from tests/fake_uhd (a real uhd.dll would look for a radio); `<iq.bin>` interleaved int16
/// I/Q, which the stand-in streams as 4.774 MS/s: it needs more than 8 s of samples (about 153 MB).
///
/// Environment: QT_QPA_PLATFORM=offscreen to run without a display. Set TEST_GUI_SHOTS to a directory to save
/// pictures: galileo_live.png and galileo_acquisition.png of the Galileo pages, globe.png of a globe with two
/// satellites, player_playing.png and player_paused.png of a replay with its player, and `closed_<page>.png` of
/// five tabs after a recording is closed. The tests keep their QSettings in a temporary directory, away from the
/// installed program's settings. Set TEST_GUI_ONLY to a comma-separated list of the names main() gives the tests, such
/// as "globe,player", to run only those; "recording" stands for everything done with a recording, and "batch", "replay"
/// and "stream" for its three parts, which do not depend on each other. testPlayer() writes its signal, 80 MB, into a
/// temporary directory of its own.
///
/// Output and passing: one line per check, "ok" or "FAILED" and what was checked, then the number of failures. The
/// tests pass when no check fails: the exit code is then 0; it is 1 if any check failed and 2 if the recording could
/// not be copied. The memory and processor checks use Win32 calls (psapi, CPU Sets): elsewhere privateMb() and the
/// CPU Set counts read 0.

#include "AcquisitionPage.h"
#include "DataTable.h"
#include "GlobeWidget.h"
#include "GuiUtil.h"
#include "LivePage.h"
#include "MainWindow.h"
#include "NavMessagePage.h"
#include "PlotWidget.h"
#include "PopOutWindow.h"
#include "PositionPage.h"
#include "SatellitesPage.h"
#include "SkyPlotWidget.h"
#include "Theme.h"
#include "ThemeStyle.h"
#include "TrackingPage.h"
#include "synth_gps.h"
#include "core/Constants.h"
#include "core/CoreReservation.h"
#include "core/Geodesy.h"

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QGroupBox>
#include <QKeyEvent>
#include <QLabel>
#include <QLineF>
#include <QMenu>
#include <QMouseEvent>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSet>
#include <QSettings>
#include <QBoxLayout>
#include <QGridLayout>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QThread>
#include <QTimeZone>
#include <QTimer>
#include <QToolButton>
#include <QWheelEvent>

#include <cmath>
#include <cstdio>
#include <functional>

#ifdef Q_OS_WIN
#include <windows.h>
#include <psapi.h>
#endif

using namespace gnss;
using namespace gui;

namespace {

/// Number of checks that failed so far; main() returns 1 if it is not 0.
int failures = 0;

/// Prints the outcome of one check and counts a failure.
/// @param ok whether the check passed
/// @param what what was checked, printed after "ok" or "FAILED"
void check(bool ok, const QString& what)
{
    std::printf("%s  %s\n", ok ? "ok    " : "FAILED", qPrintable(what));
    std::fflush(stdout);
    failures += ok ? 0 : 1;
}

/// Tells whether every plot of a page is locked, as during a live run, or every one unlocked, and the page usable
/// either way.
/// @param page the page
/// @param locked the state to check for
/// @return true if every PlotWidget on the page is in that state and the page is enabled
bool plotsAre(const QWidget* page, bool locked)
{
    const QList<PlotWidget*> plots = page->findChildren<PlotWidget*>();
    bool all = page->isEnabled() && !plots.isEmpty();
    for (const PlotWidget* p : plots) all = all && p->isLocked() == locked && p->isEnabled();
    return all;
}

/// Prints a heading for the group of checks that follows.
/// @param text the heading
void note(const QString& text)
{
    std::printf("\n%s\n", qPrintable(text));
    std::fflush(stdout);
}

/// Returns the private memory of this process (its commit charge, PROCESS_MEMORY_COUNTERS_EX::PrivateUsage), in MiB.
///
/// Used to check that closing a recording or a stream gives back what processing took.
/// @return the private bytes / 1048576 on Windows; 0 elsewhere
double privateMb()
{
#ifdef Q_OS_WIN
    PROCESS_MEMORY_COUNTERS_EX m{};
    GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&m), sizeof(m));
    return double(m.PrivateUsage) / 1048576.0;
#else
    return 0;
#endif
}

/// Processors the threads of the process keep to unless they chose their own (0: all of them).
///
/// Counts the process's default CPU Sets, which CoreReservation::reserve() narrows to all processors but one.
/// @return the number of CPU Sets in the process default; 0 when there is none (or not on Windows)
int defaultCpuSets()
{
#ifdef Q_OS_WIN
    // With no buffer the call only reports the number of entries it would return
    ULONG n = 0;
    GetProcessDefaultCpuSets(GetCurrentProcess(), nullptr, 0, &n);
    return int(n);
#else
    return 0;
#endif
}

/// Processors the calling thread chose for itself (0: none, it follows the process).
///
/// CoreReservation::reserve() gives the reserving thread every processor, which overrides the process default.
/// @return the number of CPU Sets selected for the calling thread; 0 when it has none (or not on Windows)
int ownCpuSets()
{
#ifdef Q_OS_WIN
    ULONG n = 0;
    GetThreadSelectedCpuSets(GetCurrentThread(), nullptr, 0, &n);
    return int(n);
#else
    return 0;
#endif
}

/// Whether a processor is reserved for the calling thread.
///
/// Every thread but this one (the GUI's) keeps off one processor, which this one may still use.
/// @return true if the process default holds all processors but one and the calling thread selected all of them
/// @note Takes QThread::idealThreadCount() as the number of processors.
bool guiCoreReserved()
{
    const int n = QThread::idealThreadCount();
    return defaultCpuSets() == n - 1 && ownCpuSets() == n;
}

/// Whether no processor is reserved: neither the process nor the calling thread restricts where threads run.
/// @return true if both CPU Set counts are 0 (always true when not on Windows)
bool noCoreReserved()
{
    return defaultCpuSets() == 0 && ownCpuSets() == 0;
}

/// Runs the event loop until a condition holds or a time runs out.
///
/// Events are processed in slices of up to 50 ms with 10 ms sleeps between them, so queued signals from worker
/// threads reach the widgets while the test waits.
/// @param done the condition, polled between slices
/// @param ms the longest wait, in milliseconds
/// @return the condition's value at the end (false if the time ran out)
bool waitFor(const std::function<bool()>& done, int ms)
{
    QElapsedTimer t;
    t.start();
    while (!done() && t.elapsed() < ms) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThread::msleep(10);
    }
    return done();
}

/// Finds a menu or toolbar action of the window by object name (as in MainWindow.ui, such as "actionClose").
/// @param w the window
/// @param name the action's object name
/// @return the action, or nullptr if there is none of that name
QAction* action(QMainWindow& w, const char* name)
{
    return w.findChild<QAction*>(QLatin1String(name));
}

/// Finds a child widget of a type by object name.
/// @tparam T the widget type
/// @param w the widget to search below
/// @param name the object name, as in the .ui form
/// @return the widget, or nullptr if there is none of that name and type
template <typename T>
T* widget(QWidget& w, const char* name)
{
    return w.findChild<T*>(QLatin1String(name));
}

/// Describes where a widget sits: its parent, and the splitter slot or layout item that holds it, searched through
/// nested layouts, with the item's grid cell and span, stretch and alignment. Equal descriptions mean the same place.
/// @param w The widget.
/// @return The description.
QString placeOf(const QWidget* w)
{
    QWidget* parent = w->parentWidget();
    if (!parent) return QStringLiteral("no parent");
    const QString owner = QStringLiteral("%1 %2").arg(QLatin1String(parent->metaObject()->className()))
                              .arg(quintptr(parent), 0, 16);
    if (auto* s = qobject_cast<QSplitter*>(parent))
        return QStringLiteral("%1 slot %2 of %3").arg(owner).arg(s->indexOf(const_cast<QWidget*>(w))).arg(s->count());
    std::function<QString(QLayout*)> find = [&](QLayout* l) -> QString {
        for (int i = 0; i < l->count(); ++i) {
            QLayoutItem* item = l->itemAt(i);
            if (item->widget() == w) {
                QString at = QStringLiteral("layout %1 item %2 align %3").arg(quintptr(l), 0, 16).arg(i)
                                 .arg(int(item->alignment()));
                if (auto* g = qobject_cast<QGridLayout*>(l)) {
                    int r = 0, c = 0, rs = 0, cs = 0;
                    g->getItemPosition(i, &r, &c, &rs, &cs);
                    at += QStringLiteral(" cell %1,%2 span %3x%4").arg(r).arg(c).arg(rs).arg(cs);
                }
                if (auto* b = qobject_cast<QBoxLayout*>(l)) at += QStringLiteral(" stretch %1").arg(b->stretch(i));
                return at;
            }
            if (item->layout()) {
                const QString at = find(item->layout());
                if (!at.isEmpty()) return at;
            }
        }
        return QString();
    };
    const QString at = parent->layout() ? find(parent->layout()) : QString();
    return owner + QLatin1Char(' ') + (at.isEmpty() ? QStringLiteral("in no layout") : at);
}

/// Page and name of a widget, to say where a difference is.
/// @param w the widget
/// @return "page/widget" for a widget on a page (a PageBase), else the widget's own object name
QString where(const QWidget* w)
{
    for (const QWidget* p = w; p; p = p->parentWidget())
        if (qobject_cast<const PageBase*>(p)) return p->objectName() + QLatin1Char('/') + w->objectName();
    return w->objectName();
}

/// Whether a widget is on the C/A code page.
///
/// The C/A codes are reference data, which closing a recording leaves alone, so that page is left out of the
/// comparisons.
/// @param w the widget
/// @return true if it lies on the page named caCodePage
bool onCodePage(const QWidget* w)
{
    return where(w).startsWith(QLatin1String("caCodePage"));
}

/// Describes everything in the window that could show something of a recording, one string per item.
///
/// Everything that could show something of a recording: the window title, every named action's enabled state, every
/// plot (empty or not, title and axis labels), table (rows and column headers), sky plot (number of satellites), globe
/// (number of satellites, and whether it has a receiver), named
/// label (text), group box (title), combo box (items and current text) and push button (enabled), on every page but
/// the C/A code page. The spin boxes are left out: start times and lengths are the user's settings, and the epoch
/// selectors are checked on their own (compareWithFresh()).
/// @param w the main window
/// @return the descriptions; compared with those of a freshly started window
QStringList fingerprint(QMainWindow& w)
{
    QStringList out{QStringLiteral("window title: %1").arg(w.windowTitle())};
    for (QAction* a : w.findChildren<QAction*>())
        if (!a->objectName().isEmpty()) out << QStringLiteral("action %1 enabled %2").arg(a->objectName()).arg(a->isEnabled());
    for (PlotWidget* p : w.findChildren<PlotWidget*>())
        if (!onCodePage(p))
            out << QStringLiteral("plot %1 empty %2 '%3' '%4' '%5'").arg(where(p)).arg(p->isEmpty()).arg(p->title(), p->xLabel(), p->yLabel());
    for (DataTable* t : w.findChildren<DataTable*>()) {
        if (onCodePage(t)) continue;
        QStringList headers;
        for (int c = 0; c < t->columnCount(); ++c) headers << (t->horizontalHeaderItem(c) ? t->horizontalHeaderItem(c)->text() : QString());
        out << QStringLiteral("table %1 rows %2 columns %3").arg(where(t)).arg(t->rowCount()).arg(headers.join(QLatin1Char(',')));
    }
    for (SkyPlotWidget* s : w.findChildren<SkyPlotWidget*>()) out << QStringLiteral("sky %1 sats %2").arg(where(s)).arg(s->satellites().size());
    for (GlobeWidget* g : w.findChildren<GlobeWidget*>())
        out << QStringLiteral("globe %1 sats %2 receiver %3").arg(where(g)).arg(g->satellites().size())
                   .arg(g->hasReceiver());
    for (QLabel* l : w.findChildren<QLabel*>())
        if (!l->objectName().isEmpty() && !onCodePage(l)) out << QStringLiteral("label %1 '%2'").arg(where(l), l->text());
    for (QGroupBox* g : w.findChildren<QGroupBox*>())
        if (!onCodePage(g)) out << QStringLiteral("group %1 '%2'").arg(where(g), g->title());
    for (QComboBox* c : w.findChildren<QComboBox*>())
        if (!onCodePage(c)) out << QStringLiteral("combo %1 items %2 '%3'").arg(where(c)).arg(c->count()).arg(c->currentText());
    for (QPushButton* b : w.findChildren<QPushButton*>())
        if (!onCodePage(b)) out << QStringLiteral("button %1 enabled %2").arg(where(b)).arg(b->isEnabled());
    return out;
}

/// Checks that the window shows nothing more than a freshly started one.
///
/// Compares fingerprint() with that of a fresh window and prints every item that differs ("left over" in this window,
/// "fresh" in the new one). Then checks that the epoch selectors (spin box and slider) of the Satellites,
/// Measurements, Position and Globe pages are back at 0 with a maximum of 0.
/// @param w the main window under test
/// @param fresh fingerprint() of a window just started, taken by main()
/// @param what when the comparison is made, for the printed check
void compareWithFresh(QMainWindow& w, const QStringList& fresh, const QString& what)
{
    // As sets: raising a tab reorders the widgets
    const QStringList now = fingerprint(w);
    const QSet<QString> a(now.begin(), now.end()), b(fresh.begin(), fresh.end());
    for (const QString& s : a - b) std::printf("         left over: %s\n", qPrintable(s));
    for (const QString& s : b - a) std::printf("         fresh:     %s\n", qPrintable(s));
    check(a == b, QStringLiteral("%1: %2 items match a fresh window, %3 differ").arg(what).arg((a & b).size()).arg((a - b).size()));
    // The spin boxes are not in the fingerprint, so these are checked here
    for (const char* page : {"satellitesPage", "measurementsPage", "positionPage", "globePage"}) {
        QWidget* p = w.findChild<QWidget*>(QLatin1String(page));
        auto* spin = p->findChild<QSpinBox*>(QStringLiteral("epochSpin"));
        auto* slider = p->findChild<QSlider*>(QStringLiteral("epochSlider"));
        check(spin->maximum() == 0 && spin->value() == 0 && slider->maximum() == 0, QStringLiteral("%1 epoch selector reset").arg(page));
    }
}

/// Pictures of some pages, if asked for.
///
/// When TEST_GUI_SHOTS names a directory (created if needed), raises the tabs Overview, Live, Raw signal, Tracking
/// and Position in turn and saves a picture of the whole window for each, named `<prefix>_<page>.png` after the
/// page's object name. Leaves the first tab raised.
/// @param w the main window
/// @param prefix start of the file names, such as "closed"
void savePictures(QMainWindow& w, const QString& prefix)
{
    const QString shots = qEnvironmentVariable("TEST_GUI_SHOTS");
    if (shots.isEmpty()) return;
    QDir().mkpath(shots);
    auto* pages = widget<QTabWidget>(w, "pages");
    // Tab indices in MainWindow.ui order: 0 Overview, 1 Live, 2 Raw signal, 5 Tracking, 11 Position. Each tab holds a
    // scroll area with the page inside, hence findChild() for the page's name.
    for (int i : {0, 1, 2, 5, 11}) {
        pages->setCurrentIndex(i);
        QCoreApplication::processEvents();
        w.grab().save(QDir(shots).filePath(QStringLiteral("%1_%2.png").arg(prefix).arg(pages->widget(i)->findChild<PageBase*>()->objectName())));
    }
    pages->setCurrentIndex(0);
    QCoreApplication::processEvents();
}

/// Raises every tab, and every tab of a page's first inner tab widget, processing events after each.
///
/// Pages fill some things only once they are seen, so a comparison or a count of filled plots needs every page to have
/// been shown. Ends with the first tab raised.
/// @param w the main window
void visitPages(QMainWindow& w)
{
    auto* pages = widget<QTabWidget>(w, "pages");
    for (int i = 0; i < pages->count(); ++i) {
        pages->setCurrentIndex(i);
        QCoreApplication::processEvents();
        if (auto* sub = pages->widget(i)->findChild<QTabWidget*>())
            for (int k = 0; k < sub->count(); ++k) {
                sub->setCurrentIndex(k);
                QCoreApplication::processEvents();
            }
    }
    pages->setCurrentIndex(0);
    QCoreApplication::processEvents();
}

/// Counts the plots that show data, on every page but the C/A code page.
/// @param w the main window
/// @return the number of PlotWidget objects that are not empty
int filledPlots(QMainWindow& w)
{
    int n = 0;
    for (PlotWidget* p : w.findChildren<PlotWidget*>()) n += !onCodePage(p) && !p->isEmpty() ? 1 : 0;
    return n;
}

/// Processes the open recording with Run > Run all and waits for the end, then visits every page.
///
/// Checks on the way that Close recording is off while processing, that no processor is reserved (a recording may
/// use them all; only live mode keeps one free), and that processing ends within 5 minutes (the Run all action is
/// enabled again).
/// @param w the main window, with a recording open
void runAll(MainWindow& w)
{
    QAction* run = action(w, "actionRunAll");
    run->trigger();
    check(!action(w, "actionClose")->isEnabled(), QStringLiteral("Close recording is off while processing"));
    check(noCoreReserved(), QStringLiteral("processing a recording may use every processor"));
    check(waitFor([run] { return run->isEnabled(); }, 300000), QStringLiteral("processing finished"));
    visitPages(w);
}

/// Tests File > Close recording after processing a recording.
///
/// Processes the recording and checks that the Tracking page draws only the tabs in view, and that choosing a channel
/// on its Correlator shape tab computes that channel's shape, while a channel set by the program does not. Then it
/// closes the recording and checks that: the window matches a fresh one (also after every page has been looked at), the
/// private memory falls back to within a quarter of what processing added to the empty window, the file is released
/// (Windows holds an open file, so it can be renamed only once closed), and an empty "lastFile" is remembered, so the
/// next start opens nothing. It then opens and processes the file again, which must give the very same solutions
/// table, and closes it again. Last, it changes the sample format in the settings dialog with nothing open, which
/// must neither reopen the file nor show a warning.
/// @param path the copy of the recording, in the temporary directory
/// @param fresh fingerprint() of a freshly started window
/// @note Removes the "receiver" group from the settings at the end, so the changed format does not reach later tests.
void testBatch(const QString& path, const QStringList& fresh)
{
    note(QStringLiteral("Closing a processed recording"));
    MainWindow w;
    w.show();
    // Measured with every page drawn once: what the window itself takes is not left over from a recording
    visitPages(w);
    const double start = privateMb();
    check(!action(w, "actionClose")->isEnabled(), QStringLiteral("Close recording is off with nothing open"));
    check(w.openFile(path), QStringLiteral("opened the recording"));
    check(action(w, "actionClose")->isEnabled(), QStringLiteral("Close recording is on with a file open"));
    runAll(w);
    // Enough results to show that the pipeline ran: plots on the pages, and more than 10 rows of fixes
    const int filled = filledPlots(w);
    check(filled >= 30, QStringLiteral("%1 plots filled").arg(filled));
    // The Tracking page draws the tab on view at once and another when it is chosen, or at once while one of its
    // plots is open in a window of its own
    auto* tracking = w.findChild<PageBase*>(QStringLiteral("trackingPage"));
    auto* trackingTabs = tracking->findChild<QTabWidget*>(QStringLiteral("tabs"));
    auto* iq = tracking->findChild<PlotWidget*>(QStringLiteral("iqPlot"));
    auto* allCn0 = tracking->findChild<PlotWidget*>(QStringLiteral("allCn0Plot"));
    trackingTabs->setCurrentWidget(tracking->findChild<QWidget*>(QStringLiteral("channelTab")));
    tracking->clearContents();
    tracking->refresh();
    const bool onlyInView = !iq->isEmpty() && allCn0->isEmpty();
    trackingTabs->setCurrentWidget(tracking->findChild<QWidget*>(QStringLiteral("allTab")));
    check(onlyInView && !allCn0->isEmpty(),
          QStringLiteral("the Tracking page draws its tab on view, another when chosen"));
    PopOutWindow* allOut = PopOutWindow::popOut(allCn0);
    trackingTabs->setCurrentWidget(tracking->findChild<QWidget*>(QStringLiteral("channelTab")));
    tracking->clearContents();
    tracking->refresh();
    check(!allCn0->isEmpty(), QStringLiteral("and a tab whose plot is in a window of its own at once"));
    if (allOut) allOut->close();
    // On the Correlator shape tab, choosing a channel computes its shape, as Compute does. A channel set by the
    // program (a refresh, a satellite chosen on another page) is not computed until the tab is drawn. Channels whose
    // tracking gave nothing have no shape, so the next one with a shape is chosen.
    auto* shapeCombo = tracking->findChild<QComboBox*>(QStringLiteral("shapeChannelCombo"));
    auto* shapeInfo = tracking->findChild<QLabel*>(QStringLiteral("shapeInfoLabel"));
    trackingTabs->setCurrentWidget(tracking->findChild<QWidget*>(QStringLiteral("shapeTab")));
    const QString shapeBefore = shapeInfo->text();
    bool shapeWaited = true;
    const auto shapeShown = [&] { return !shapeInfo->text().isEmpty() && shapeInfo->text() != shapeBefore; };
    for (int k = 1; k < shapeCombo->count() && !shapeShown(); ++k) {
        const int other = (shapeCombo->currentIndex() + 1) % shapeCombo->count();
        const QString was = shapeInfo->text();
        shapeCombo->setCurrentIndex(other);
        shapeWaited = shapeWaited && shapeInfo->text() == was;
        emit shapeCombo->activated(other);
    }
    check(!shapeBefore.isEmpty() && shapeWaited && shapeShown(),
          QStringLiteral("choosing a channel on the Correlator shape tab computes its shape (%1)")
              .arg(shapeCombo->currentText()));
    trackingTabs->setCurrentWidget(tracking->findChild<QWidget*>(QStringLiteral("channelTab")));
    const QString first = widget<DataTable>(w, "solutionsTable")->toCsv(false);
    check(first.count(QLatin1Char('\n')) > 10, QStringLiteral("%1 lines of solutions").arg(first.count(QLatin1Char('\n'))));
    // The Globe page, seen by visitPages(), shows a fix: the receiver and at least the four satellites it needed
    auto* globe = widget<GlobeWidget>(w, "globe");
    check(globe->hasReceiver() && globe->satellites().size() >= 4,
          QStringLiteral("the Globe page shows the receiver and %1 satellites").arg(globe->satellites().size()));
    const double full = privateMb();
#ifdef Q_OS_WIN
    // Windows refuses to rename a file that is open, which shows whether the program still holds it
    check(!QFile::rename(path, path + QStringLiteral(".moved")), QStringLiteral("Windows holds the file while it is open"));
#endif

    action(w, "actionClose")->trigger();
    const double closed = privateMb();
    compareWithFresh(w, fresh, QStringLiteral("after closing"));
    // At most a quarter of what processing took may stay allocated
    check(closed < start + 0.25 * (full - start), QStringLiteral("private memory %1 MB at start, %2 MB processed, %3 MB closed")
              .arg(start, 0, 'f', 0).arg(full, 0, 'f', 0).arg(closed, 0, 'f', 0));
    check(QFile::rename(path, path + QStringLiteral(".moved")), QStringLiteral("the file is released: it can be moved"));
    QFile::rename(path + QStringLiteral(".moved"), path);
    // Closing stores an empty last file, which tells the next start to open nothing (see testNextStart())
    check(QSettings().contains("lastFile") && QSettings().value("lastFile").toString().isEmpty(), QStringLiteral("no last file remembered"));
    savePictures(w, QStringLiteral("closed"));
    visitPages(w);
    compareWithFresh(w, fresh, QStringLiteral("after looking at every page"));

    // Nothing may carry over into the next recording
    check(w.openFile(path), QStringLiteral("opened it again"));
    runAll(w);
    check(widget<DataTable>(w, "solutionsTable")->toCsv(false) == first, QStringLiteral("processing it again gives identical solutions"));
    action(w, "actionClose")->trigger();
    compareWithFresh(w, fresh, QStringLiteral("after closing again"));

    // With the file closed, changing the sample format must not bring it back. It used to, or show an empty warning.
    // The settings dialog is modal, so timers act on it: the first, run once its event loop starts, picks the next
    // format and accepts; the second, 3 s later, records and dismisses any modal box that is then open (a warning).
    bool warned = false;
    QTimer::singleShot(0, &w, [] {
        auto* dlg = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        auto* format = dlg->findChild<QComboBox*>(QStringLiteral("formatCombo"));
        format->setCurrentIndex((format->currentIndex() + 1) % format->count());
        dlg->accept();
    });
    QTimer::singleShot(3000, &w, [&warned] {
        if (auto* box = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            warned = true;
            box->reject();
        }
    });
    // trigger() returns once the dialog has closed, and any warning after it: such a warning stays open until the
    // second timer dismisses it. Without one the second timer has not fired yet, and never does, as 'w' goes first.
    action(w, "actionSettings")->trigger();
    check(!warned, QStringLiteral("changing the format with nothing open shows no warning"));
    compareWithFresh(w, fresh, QStringLiteral("after changing settings"));
    QSettings qs;
    qs.remove(QStringLiteral("receiver"));
}

/// Tests what a new start of the program opens after the user closed a recording.
///
/// MainWindow::openInitialFile() with no command-line file opens the last file, or else searches the working
/// directory and the program's directories for a recording. After a close (an empty "lastFile" setting, left by
/// testBatch()) it must open nothing, although a recording lies in the working directory. With no "lastFile" setting
/// at all, as at the very first start, the search must still find one.
/// @param path the copy of the recording; its directory becomes the working directory
/// @note Leaves the working directory there, and removes "lastFile" at the end.
void testNextStart(const QString& path)
{
    note(QStringLiteral("Starting again after a close"));
    QDir::setCurrent(QFileInfo(path).absolutePath());    // the search for a recording would find this one
    {
        MainWindow w;
        w.openInitialFile(QString());
        check(!action(w, "actionClose")->isEnabled(), QStringLiteral("starts with nothing open"));
    }
    QSettings().remove(QStringLiteral("lastFile"));
    {
        MainWindow w;
        w.openInitialFile(QString());
        check(action(w, "actionClose")->isEnabled(), QStringLiteral("the very first start still finds a recording"));
    }
    QSettings().remove(QStringLiteral("lastFile"));
}

/// Stops a live run with Run > Stop and waits up to 30 s for it to end (the Live action is enabled again).
/// @param w the main window, in a live run
void stopLive(MainWindow& w)
{
    action(w, "actionStop")->trigger();
    check(waitFor([&w] { return action(w, "actionStartLive")->isEnabled(); }, 30000), QStringLiteral("live run stopped"));
}

/// Tests a live run that replays the recording in real time, and closing it afterwards.
///
/// Checks that while live: Close recording is off; the pages are read-only (disabled) while the Stop button and the
/// player stay usable, with no Freeze Pages; pausing makes the pages usable and playing read-only again; a fix arrives
/// within 90 s (the Live page's fix reads "Current"); paused there, moving the position back by two seconds and
/// forward again keeps the fix current and takes the newest fix back and forward with it; every thread but the GUI's
/// keeps off one processor (Windows, more than one processor); Stop and the refresh period show. Stopping while
/// paused must end the run, release the processor, hide the player, leave the pages usable and at least 4 plots
/// filled and enable Close recording, after which closing must leave a fresh window.
/// @param path the copy of the recording
/// @param fresh fingerprint() of a freshly started window
/// @note Selects the replay source through the "live/source" setting, read when the window is made, and removes
///       the "live" settings group at the end.
void testReplay(const QString& path, const QStringList& fresh)
{
    note(QStringLiteral("Closing after a real-time replay"));
    QSettings().setValue("live/source", int(LiveSourceKind::Replay));
    MainWindow w;
    w.show();
    check(w.openFile(path), QStringLiteral("opened the recording"));
    action(w, "actionStartLive")->trigger();
    check(!action(w, "actionClose")->isEnabled(), QStringLiteral("Close recording is off while live"));
    check(!action(w, "actionUseGps")->isEnabled() && !action(w, "actionUseGlonass")->isEnabled(),
          QStringLiteral("the GNSS menu is off while live"));
    // The player sits in the window's live panel, where a radio has Freeze Pages; the channel table and Stop button
    // on the Live page
    auto* freeze = w.findChild<QPushButton*>(QStringLiteral("freezeButton"));
    auto* play = w.findChild<QPushButton*>(QStringLiteral("playButton"));
    auto* pause = w.findChild<QPushButton*>(QStringLiteral("pauseButton"));
    auto* position = w.findChild<QSlider*>(QStringLiteral("positionSlider"));
    QWidget* tracking = w.findChild<QWidget*>(QStringLiteral("trackingPage"));
    QWidget* channels = w.findChild<QWidget*>(QStringLiteral("livePage"))->findChild<QWidget*>(QStringLiteral("channelsTable"));
    QWidget* stop = w.findChild<QWidget*>(QStringLiteral("livePage"))->findChild<QPushButton*>(QStringLiteral("stopButton"));
    check(!freeze->isVisibleTo(&w) && pause->isVisibleTo(&w) && pause->isEnabled() && play->isVisibleTo(&w) && !play->isEnabled()
              && position->isVisibleTo(&w),
          QStringLiteral("a replay has Play, Pause and the position in place of Freeze Pages"));
    check(plotsAre(tracking, true) && channels->isEnabled() && stop->isEnabled(),
          QStringLiteral("plots are locked while it plays, everything else is usable"));
    pause->click();
    check(plotsAre(tracking, false) && channels->isEnabled() && play->isEnabled() && !pause->isEnabled(),
          QStringLiteral("pausing unlocks the plots"));
    play->click();
    check(plotsAre(tracking, true) && channels->isEnabled() && !play->isEnabled() && pause->isEnabled(),
          QStringLiteral("playing on locks them again"));
    // The Live page reads "Current" while the newest fix is under 3 s old
    QLabel* fix = w.findChild<QWidget*>(QStringLiteral("livePage"))->findChild<QLabel*>(QStringLiteral("fixValue"));
    check(waitFor([fix] { return fix->text() == QLatin1String("Current"); }, 90000), QStringLiteral("live fix reached"));
    // The satellite and the time chosen on the Satellites page stay while more fixes come in, and the page follows
    // them again once the time is back at the end
    QWidget* satellites = w.findChild<QWidget*>(QStringLiteral("satellitesPage"));
    auto* pages = w.findChild<QTabWidget*>(QStringLiteral("pages"));
    QWidget* const onView = pages->currentWidget();
    pages->setCurrentWidget(w.findChild<QWidget*>(QStringLiteral("satellitesPageArea")));
    auto* epoch = satellites->findChild<QSpinBox*>(QStringLiteral("epochSpin"));
    auto* orbitOf = satellites->findChild<QComboBox*>(QStringLiteral("prnCombo"));
    QLabel* epochInfo = satellites->findChild<QLabel*>(QStringLiteral("epochInfoLabel"));
    check(waitFor([&] { return epoch->maximum() >= 3 && orbitOf->count() >= 4; }, 20000) && epoch->value() == epoch->maximum(),
          QStringLiteral("the Satellites page follows the newest of %1 fixes").arg(epoch->maximum() + 1));
    epoch->setValue(1);
    orbitOf->setCurrentIndex(2);
    const int prn = orbitOf->currentData().toInt();
    const QString time = epochInfo->text();
    const int fixes = epoch->maximum();
    check(waitFor([&] { return epoch->maximum() >= fixes + 3; }, 20000) && epochInfo->text() == time
              && orbitOf->currentData().toInt() == prn,
          QStringLiteral("a time and a satellite chosen while it plays stay chosen: %1, satellite %2").arg(time).arg(prn));
    epoch->setValue(epoch->maximum());
    const int newest = epoch->maximum();
    check(waitFor([&] { return epoch->maximum() > newest; }, 20000) && epoch->value() == epoch->maximum(),
          QStringLiteral("back at the newest fix, the page follows again"));
    pages->setCurrentWidget(onView);
    // A plot in a window of its own keeps up with the run though its page is not on view (the Live page is), and is
    // locked like the others. The position plot gains a point with each fix.
    auto* enu = w.findChild<QWidget*>(QStringLiteral("positionPage"))
                    ->findChild<PlotWidget*>(QStringLiteral("enuPlot"));
    const auto lastFix = [enu] {
        if (enu->seriesCount() == 0 || enu->series(0).x.isEmpty()) return QString();
        return QStringLiteral("%1 points to %2 s").arg(enu->series(0).x.size()).arg(enu->series(0).x.last());
    };
    const QString before = lastFix();
    PopOutWindow* window = PopOutWindow::popOut(enu);
    check(waitFor([&] { return !lastFix().isEmpty() && lastFix() != before; }, 15000) && enu->isLocked() && enu->isEnabled(),
          QStringLiteral("a position plot popped out during the run follows it (%1, was %2) and is locked")
              .arg(lastFix(), before.isEmpty() ? QStringLiteral("empty") : before));
    // Paused with a fix, the position is moved back by two seconds and forward again. The receiver goes back with
    // its channels and keeps its fix, and the newest fix on the position plot, still in its own window and so
    // following, goes back and forward with it. The Live page says where the replay stands: "Paused at <seconds> s".
    QLabel* state = w.findChild<QWidget*>(QStringLiteral("livePage"))->findChild<QLabel*>(QStringLiteral("stateLabel"));
    const auto pausedAt = [state] {
        const QRegularExpressionMatch m = QRegularExpression(QStringLiteral("^Paused at ([0-9.]+) s")).match(state->text());
        return m.hasMatch() ? m.captured(1).toDouble() : -1.0;
    };
    const auto newestFix = [enu] { return enu->seriesCount() && !enu->series(0).x.isEmpty() ? enu->series(0).x.last() : 0.0; };
    pause->click();
    check(waitFor([&] { return pausedAt() >= 0 && std::fabs(pausedAt() - position->value() / 1000.0) < 0.06; }, 10000),
          QStringLiteral("paused: the Live page says where, %1 s, and the slider stands there").arg(pausedAt(), 0, 'f', 1));
    const double there = pausedAt(), fixThere = newestFix();
    auto* stepBack = w.findChild<QToolButton*>(QStringLiteral("stepBackButton"));
    auto* stepForward = w.findChild<QToolButton*>(QStringLiteral("stepForwardButton"));
    stepBack->click();
    stepBack->click();
    check(waitFor([&] { return std::fabs(pausedAt() - (there - 2.0)) < 0.06 && fix->text() == QLatin1String("Current"); }, 20000)
              && newestFix() < fixThere - 1.0 && newestFix() > fixThere - 3.0 && plotsAre(tracking, false),
          QStringLiteral("moved back by 2 s: at %1 s with a current fix, the newest %2 s earlier")
              .arg(pausedAt(), 0, 'f', 1).arg(fixThere - newestFix(), 0, 'f', 1));
    stepForward->click();
    stepForward->click();
    // To within one fix: the slider holds whole milliseconds, so the replay stands a fraction of one off its old place
    check(waitFor([&] { return std::fabs(pausedAt() - there) < 0.06 && std::fabs(newestFix() - fixThere) < 0.51; }, 20000)
              && fix->text() == QLatin1String("Current"),
          QStringLiteral("moved forward again: at %1 s, with the newest fix back where it was").arg(pausedAt(), 0, 'f', 1));
    play->click();
    if (window) window->close();
#ifdef Q_OS_WIN
    // Seen from this thread, the GUI thread that started the run
    if (QThread::idealThreadCount() > 1)
        check(guiCoreReserved(), QStringLiteral("live, every thread but the GUI's keeps off one processor"));
#endif
    auto* stopLiveButton = w.findChild<QPushButton*>(QStringLiteral("stopLiveButton"));
    check(stopLiveButton->isVisibleTo(&w) && stopLiveButton->text() == QLatin1String("Stop"), QStringLiteral("Stop shows beside Play and Pause"));
    auto* refresh = w.findChild<QSpinBox*>(QStringLiteral("refreshSpin"));
    check(refresh->isVisibleTo(&w) && refresh->isEnabled(), QStringLiteral("Refresh every shows during a live run"));
    // Stops while paused, to check that the end of the run undoes the pause
    pause->click();
    stopLiveButton->click();
    check(waitFor([&w] { return action(w, "actionStartLive")->isEnabled(); }, 30000), QStringLiteral("Stop stops the run"));
    check(noCoreReserved(), QStringLiteral("stopping gives every thread every processor again"));
    check(!play->isVisibleTo(&w) && !play->isEnabled() && !pause->isEnabled() && !position->isVisibleTo(&w)
              && plotsAre(tracking, false) && channels->isEnabled(),
          QStringLiteral("stopping hides the player and leaves the pages usable"));
    check(filledPlots(w) >= 4, QStringLiteral("%1 plots filled").arg(filledPlots(w)));
    check(action(w, "actionClose")->isEnabled(), QStringLiteral("Close recording is on after stopping"));
    action(w, "actionClose")->trigger();
    compareWithFresh(w, fresh, QStringLiteral("after closing a replay"));
    QSettings().remove(QStringLiteral("live"));
}

/// Tests a live run from the stand-in USRP (tests/fake_uhd), and closing it afterwards.
///
/// Points the stand-in at @p iq through FAKE_UHD_FILE and FAKE_UHD_RATE (4.774 MS/s), and selects the USRP source,
/// @p dll as uhd.dll and the same sample rate in the settings. With no recording open it starts live. A radio cannot
/// be paused or moved, so the live panel must show Freeze Pages and Stop Live and none of the player: the pages are
/// read-only, freezing makes them usable and unfreezing read-only again. It waits until the Live page shows 8.x s of
/// stream received (at most 30 s), and stops while frozen, which must unfreeze the pages and hide Freeze Pages.
/// Close recording must then be on; closing must bring the private memory back to within a quarter of what the
/// stream added and leave a fresh window.
/// @param dll path of the stand-in uhd.dll
/// @param iq file of interleaved int16 I/Q for the stand-in to stream; more than 8 s of it at 4.774 MS/s
/// @param fresh fingerprint() of a freshly started window
/// @note Removes the "live" settings group at the end; the FAKE_UHD_* variables stay set.
void testStream(const QString& dll, const QString& iq, const QStringList& fresh)
{
    note(QStringLiteral("Closing after a stream from the stand-in radio"));
    // Read by fake_uhd when the receiver opens the device
    qputenv("FAKE_UHD_FILE", QFile::encodeName(iq));
    qputenv("FAKE_UHD_RATE", "4774000");
    // Read by the window when it is made
    QSettings qs;
    qs.setValue("live/source", int(LiveSourceKind::Usrp));
    qs.setValue("live/uhdLibrary", dll);
    qs.setValue("live/sampleRate", 4.774e6);
    qs.sync();
    const double start = privateMb();
    MainWindow w;
    w.show();
    action(w, "actionStartLive")->trigger();
    // The Freeze Pages button sits in the window's live panel; the channel table and Stop button on the Live page
    auto* freeze = w.findChild<QPushButton*>(QStringLiteral("freezeButton"));
    auto* stopLiveButton = w.findChild<QPushButton*>(QStringLiteral("stopLiveButton"));
    QWidget* tracking = w.findChild<QWidget*>(QStringLiteral("trackingPage"));
    QWidget* channels = w.findChild<QWidget*>(QStringLiteral("livePage"))->findChild<QWidget*>(QStringLiteral("channelsTable"));
    QWidget* stop = w.findChild<QWidget*>(QStringLiteral("livePage"))->findChild<QPushButton*>(QStringLiteral("stopButton"));
    check(freeze->isVisibleTo(&w) && plotsAre(tracking, true) && channels->isEnabled() && stop->isEnabled(),
          QStringLiteral("plots are locked while live, everything else is usable"));
    check(stopLiveButton->isVisibleTo(&w) && stopLiveButton->text() == QLatin1String("Stop Live")
              && !w.findChild<QWidget*>(QStringLiteral("playButton"))->isVisibleTo(&w)
              && !w.findChild<QWidget*>(QStringLiteral("pauseButton"))->isVisibleTo(&w)
              && !w.findChild<QWidget*>(QStringLiteral("positionSlider"))->isVisibleTo(&w),
          QStringLiteral("a radio has Freeze Pages and Stop Live, and no player"));
    freeze->click();
    check(plotsAre(tracking, false) && channels->isEnabled() && freeze->text() == QLatin1String("Pages Freezed"),
          QStringLiteral("freezing the pages unlocks the plots"));
    freeze->click();
    check(plotsAre(tracking, true) && channels->isEnabled() && freeze->text() == QLatin1String("Freeze Pages"),
          QStringLiteral("unfreezing locks them again"));
    // The label reads "<seconds> s received, <rate> MS/s"; it is refreshed once per update period (1 s by default)
    auto* stream = w.findChild<QWidget*>(QStringLiteral("livePage"))->findChild<QLabel*>(QStringLiteral("streamValue"));
    check(waitFor([stream] { return stream->text().startsWith(QLatin1String("8.")); }, 30000), QStringLiteral("stream running"));
    // Stops while frozen, to check that the end of the run undoes the freeze
    freeze->setChecked(true);
    stopLiveButton->click();
    check(waitFor([&w] { return action(w, "actionStartLive")->isEnabled(); }, 30000), QStringLiteral("Stop Live stops the run"));
    check(!freeze->isChecked() && !freeze->isVisibleTo(&w) && plotsAre(tracking, false) && channels->isEnabled(),
          QStringLiteral("stopping unfreezes the pages, hides Freeze Pages and unlocks the plots"));
    const double full = privateMb();
    check(action(w, "actionClose")->isEnabled(), QStringLiteral("Close recording is on for a stopped stream"));
    action(w, "actionClose")->trigger();
    const double closed = privateMb();
    check(closed < start + 0.25 * (full - start), QStringLiteral("private memory %1 MB at start, %2 MB streamed, %3 MB closed")
              .arg(start, 0, 'f', 0).arg(full, 0, 'f', 0).arg(closed, 0, 'f', 0));
    compareWithFresh(w, fresh, QStringLiteral("after closing a stream"));
    qs.remove(QStringLiteral("live"));
}

/// Makes up the observation of one satellite in a fix, used in the solution, for the pages to show.
/// @param prn satellite id (a GPS PRN, or kGalileoIdBase + SVID for Galileo)
/// @param azDeg azimuth in degrees
/// @param elDeg elevation in degrees
/// @param cn0 C/N0 in dB-Hz
/// @return the observation; its geometric range (2.2e7 m) is only there to mark the satellite's position as known
SatObservation observation(int prn, double azDeg, double elDeg, double cn0)
{
    SatObservation o;
    o.prn = prn;
    o.available = o.used = true;
    o.geomRange = 2.2e7;
    o.az = azDeg * kPi / 180;
    o.el = elDeg * kPi / 180;
    o.cn0 = cn0;
    return o;
}

/// Tests that Galileo satellites are told apart from GPS satellites of the same number, from made-up results.
///
/// Needs no recording. Checks the helpers of GuiUtil (chart axis text, full names), then fills a Receiver by hand
/// with one fix of GPS PRN 3 and 24 and Galileo E05 and E24, and checks: the Live page's channel table (system
/// column, and that later columns line up), its sky plot (E24 and PRN 24 both present) and state line (counts per
/// system); the Acquisition page's results table; and that the Navigation page's wording for a Galileo channel goes
/// back to its own when the page is cleared. Saves pictures of the Live and Acquisition pages if TEST_GUI_SHOTS is
/// set.
/// @note Pages read results only up to readableStage(), so the test sets that stage by hand, and resets it to
///       StageNone at the end.
void testGalileoLabels()
{
    note(QStringLiteral("Telling Galileo from GPS"));
    // Per-satellite bar charts: GPS at its PRN (1 to 32), Galileo after a gap (E01 at 36 to E36 at 71)
    check(satAxisText(5) == QLatin1String("5") && satAxisText(32) == QLatin1String("32"), QStringLiteral("chart axis: GPS keeps its PRN"));
    check(satAxisText(36) == QLatin1String("E01") && satAxisText(40) == QLatin1String("E05") && satAxisText(71) == QLatin1String("E36"),
          QStringLiteral("chart axis: Galileo is named E01 to E36"));
    check(satAxisText(35).isEmpty() && satAxisText(72).isEmpty() && satAxisText(2.5).isEmpty(), QStringLiteral("chart axis: nothing between satellites"));
    const int e24 = kGalileoIdBase + 24, e05 = kGalileoIdBase + 5;
    check(satFullName(24) == QLatin1String("GPS PRN 24") && satFullName(e24) == QLatin1String("Galileo E24"), QStringLiteral("tool tip names"));

    // ---- A receiver with one made-up fix: PRN 24 and E24 share a number, PRN 3 and E05 fill it up to four
    Receiver rx;
    setReadableStage(Receiver::StageSolved);
    NavSolution fix;
    fix.valid = true;
    fix.nUsed = 4;
    fix.obs = {observation(24, 40, 60, 47), observation(e24, 150, 45, 44), observation(3, 250, 30, 42), observation(e05, 320, 20, 38)};
    rx.pvt.sols.push_back(fix);

    // ---- Live page: a running status with one channel per satellite
    LiveStatus st;
    st.running = true;
    st.sampleRate = 5e6;
    st.streamSec = 42;
    std::vector<LiveChannelStatus> channels;
    int n = 0;
    for (int prn : {3, 24, e05, e24}) {
        LiveChannelStatus c;
        c.channel = n++;
        c.prn = prn;
        c.state = QStringLiteral("Ready");
        c.cn0 = 44;
        channels.push_back(c);
    }
    LivePage live;
    live.setReceiver(&rx);
    live.resize(1400, 900);
    live.show();
    live.setStatus(st, channels);
    live.refresh();
    // Columns 1 Satellite, 2 System, 3 State, 12 Used (filled from the fix): a System column put in the wrong place
    // would shift the later ones
    auto* table = live.findChild<DataTable*>(QStringLiteral("channelsTable"));
    for (int r = 0; r < table->rowCount(); ++r) {
        const int prn = table->keyOfRow(r).toInt();
        check(table->item(r, 2)->text() == satSystem(prn), QStringLiteral("Live table: %1 is %2").arg(table->item(r, 1)->text(), table->item(r, 2)->text()));
        check(table->item(r, 3)->text() == QLatin1String("Ready") && table->item(r, 12)->text() == QLatin1String("yes"), QStringLiteral("Live table: later columns line up"));
    }
    QVector<int> ids;
    for (const SkyPlotWidget::Sat& s : live.findChild<SkyPlotWidget*>(QStringLiteral("skyPlot"))->satellites()) ids << s.prn;
    check(ids.contains(24) && ids.contains(e24), QStringLiteral("Live sky plot keeps E24 and PRN 24 apart"));
    check(live.findChild<QLabel*>(QStringLiteral("stateLabel"))->text().contains(QLatin1String("2 GPS, 2 Galileo and 0 GLONASS")), QStringLiteral("Live state line counts each system"));

    // ---- Acquisition page: the same four satellites acquired, at 5000 samples per 1 ms code period (5 MS/s).
    // Columns 1 System and 2 Acquired.
    rx.acq.samplesPerCode = 5000;
    for (int prn : {3, 24, e05, e24}) {
        AcqResult r;
        r.prn = prn;
        r.acquired = true;
        r.metric = 8;
        r.cn0 = 45;
        rx.acq.results.push_back(r);
    }
    AcquisitionPage acq;
    acq.setReceiver(&rx);
    acq.resize(1400, 900);
    acq.show();
    acq.refresh();
    auto* results = acq.findChild<DataTable*>(QStringLiteral("resultsTable"));
    bool systems = results->rowCount() == 4;
    for (int r = 0; r < results->rowCount(); ++r)
        systems = systems && results->item(r, 1)->text() == satSystem(results->keyOfRow(r).toInt())
                  && results->item(r, 2)->text() == QLatin1String("yes");
    check(systems, QStringLiteral("Acquisition table has the system, and later columns line up"));
    QCoreApplication::processEvents();

    // A Galileo channel rewrites this page's wording, which must not outlive it. The title of the subframes group is
    // taken with nothing readable, then with one decoded Galileo channel, then after clearContents().
    NavMessagePage message;
    message.setReceiver(&rx);
    setReadableStage(Receiver::StageNone);
    message.refresh();
    auto* group = message.findChild<QGroupBox*>(QStringLiteral("subframesGroup"));
    const QString before = group->title();
    NavChannel channel;
    channel.prn = e24;
    rx.nav.push_back(channel);
    setReadableStage(Receiver::StageDecoded);
    message.refresh();
    check(group->title() != before, QStringLiteral("Navigation page words a Galileo channel differently"));
    setReadableStage(Receiver::StageNone);
    message.clearContents();
    message.refresh();
    check(group->title() == before, QStringLiteral("clearing returns the page to its own wording"));
    setReadableStage(Receiver::StageSolved);

    // The pictures are taken with every stage readable, so the pages show the made-up results
    const QString shots = qEnvironmentVariable("TEST_GUI_SHOTS");
    if (!shots.isEmpty()) {
        QDir().mkpath(shots);
        live.grab().save(QDir(shots).filePath(QStringLiteral("galileo_live.png")));
        acq.grab().save(QDir(shots).filePath(QStringLiteral("galileo_acquisition.png")));
    }
    setReadableStage(Receiver::StageNone);
}

} // namespace

/// Tests that the main window fits a small screen.
///
/// The window must fit a small screen: the pages scroll inside their tabs rather than make it as tall as the tallest.
/// Checks that the window's minimum size hint fits 1280 x 680, without and with the freeze panel shown (as during a
/// live run), and that every tab holds a QScrollArea with a page (PageBase) inside.
/// @note Defined outside the anonymous namespace, unlike the other tests; it needs no recording.
void testWindowFits()
{
    note(QStringLiteral("Fitting a small screen"));
    MainWindow w;
    w.setAttribute(Qt::WA_DontShowOnScreen);  // laid out as if shown, but never put on a screen
    w.show();
    const QSize room(1280, 680);              // a 1280 x 720 screen, less the title bar
    // The smallest size the layouts allow must fit the room
    const auto fits = [&](const QString& what) {
        QCoreApplication::processEvents();
        const QSize need = w.minimumSizeHint();
        check(need.width() <= room.width() && need.height() <= room.height(),
              QStringLiteral("%1 can shrink to %2 x %3 (needs %4 x %5)").arg(what).arg(room.width()).arg(room.height())
                  .arg(need.width()).arg(need.height()));
    };
    fits(QStringLiteral("the window"));
    w.findChild<QWidget*>(QStringLiteral("freezePanel"))->setVisible(true);   // as during a live run
    fits(QStringLiteral("the window with Freeze Pages"));
    // MainWindow wraps each page in a scroll area of its own when it is made
    auto* pages = widget<QTabWidget>(w, "pages");
    bool scrolled = true;
    for (int i = 0; i < pages->count(); ++i) {
        auto* area = qobject_cast<QScrollArea*>(pages->widget(i));
        scrolled = scrolled && area && qobject_cast<PageBase*>(area->widget());
    }
    check(scrolled, QStringLiteral("every page scrolls in its tab"));
}

/// Tests that the Help menu reaches the whole help file.
///
/// Reads the pages listed in the help file's contents (docs/help/SoftGpsReceiver.hhc, from the source tree) and the
/// pages the Help menu's items open (each item keeps its page as its data). Every page of the contents must have an
/// item, and every item must open a page of the contents that exists in docs/help. The menu must also have the Code
/// reference item, and MainWindow::referenceIndex() must find the reference's index.html.
/// @note Needs neither the compiled help file nor its viewer: nothing is opened. Defined outside the anonymous
/// namespace.
void testHelpMenu()
{
    note(QStringLiteral("The Help menu"));
    MainWindow w;
    const QDir help(QStringLiteral(GNSS_HELP_DIR));
    QFile hhc(help.filePath(QStringLiteral("SoftGpsReceiver.hhc")));
    QStringList contents;
    if (hhc.open(QIODevice::ReadOnly)) {
        static const QRegularExpression local(QStringLiteral("name=\"Local\"\\s+value=\"([^\"]+)\""),
                                              QRegularExpression::CaseInsensitiveOption);
        for (auto m = local.globalMatch(QString::fromUtf8(hhc.readAll())); m.hasNext();)
            contents << m.next().captured(1);
    }
    check(!contents.isEmpty(), QStringLiteral("the help file's contents list %1 pages").arg(contents.size()));

    QStringList items;
    for (QAction* a : widget<QMenu>(w, "menuHelp")->actions())
        if (!a->data().toString().isEmpty()) items << a->data().toString();
    QStringList missing, wrong;
    for (const QString& page : contents)
        if (!items.contains(page)) missing << page;
    for (const QString& page : items)
        if (!contents.contains(page) || !help.exists(page)) wrong << page;
    // Names the pages at fault after the check, if there are any
    const auto pages = [](const QString& what, const QStringList& list) {
        return list.isEmpty() ? QString() : QStringLiteral(" (%1 %2)").arg(what, list.join(QStringLiteral(", ")));
    };
    check(missing.isEmpty(), QStringLiteral("every page of the help file has an item in the Help menu")
                                 + pages(QStringLiteral("none for"), missing));
    check(wrong.isEmpty() && !items.isEmpty(),
          QStringLiteral("each of the %1 items opens a page of the help file").arg(items.size())
              + pages(QStringLiteral("not"), wrong));

    // Help > Code reference opens the reference Doxygen generates. test_gui's build folder may be anywhere, but the
    // reference is kept in git, so it must be found: above the build folder or in the source folder.
    QAction* reference = action(w, "actionCodeReference");
    check(reference && widget<QMenu>(w, "menuHelp")->actions().contains(reference),
          QStringLiteral("the Help menu has a Code reference item"));
    const QString index = MainWindow::referenceIndex();
    check(index.endsWith(QStringLiteral("docs/reference/html/index.html")) && QFileInfo(index).isFile(),
          QStringLiteral("the code reference is found (%1)").arg(index.isEmpty() ? QStringLiteral("nowhere") : index));
}

/// Tests the GNSS menu, whose ticks choose the systems searched for.
///
/// Starts from the default, GPS and Galileo. Unticking Galileo must leave GPS only; ticking GLONASS must untick GPS
/// (GLONASS goes alone, its recordings being centred on its own band); ticking Galileo must untick GLONASS; unticking
/// the last system must be refused; and ticking GPS must give GPS and Galileo again. After each click the ticks must
/// match the saved settings, which a window reads at its start. Ends at the default, which the later tests expect.
/// @note Defined outside the anonymous namespace; it needs no recording.
void testGnssMenu()
{
    note(QStringLiteral("The GNSS menu"));
    MainWindow w;
    QAction* gps = action(w, "actionUseGps");
    QAction* galileo = action(w, "actionUseGalileo");
    QAction* glonass = action(w, "actionUseGlonass");
    if (!gps || !galileo || !glonass) {
        check(false, QStringLiteral("the GNSS menu has GPS, Galileo and GLONASS"));
        return;
    }
    // Systems as three letters, "GE-" for GPS and Galileo: as ticked, and as the saved settings search for them
    const auto code = [](bool g, bool e, bool r) {
        return QString(QLatin1Char(g ? 'G' : '-')) + QLatin1Char(e ? 'E' : '-') + QLatin1Char(r ? 'R' : '-');
    };
    const auto ticked = [&] { return code(gps->isChecked(), galileo->isChecked(), glonass->isChecked()); };
    const auto saved = [&] {
        QSettings qs;
        ReceiverSettings s;
        s.load(qs);
        return code(s.useGps(), s.useGalileo(), s.useGlonass());
    };
    // Clicks an item; then the ticks and the saved settings must both be as expected
    const auto click = [&](QAction* item, const QString& what, const QString& expected) {
        item->trigger();
        check(ticked() == expected && saved() == expected,
              QStringLiteral("%1 (ticked %2, saved %3)").arg(what, ticked(), saved()));
    };
    check(ticked() == QLatin1String("GE-") && gps->isEnabled(),
          QStringLiteral("GPS and Galileo are ticked at first (ticked %1)").arg(ticked()));
    click(galileo, QStringLiteral("unticking Galileo leaves GPS only"), QStringLiteral("G--"));
    click(glonass, QStringLiteral("ticking GLONASS unticks GPS"), QStringLiteral("--R"));
    click(galileo, QStringLiteral("ticking Galileo unticks GLONASS"), QStringLiteral("-E-"));
    click(galileo, QStringLiteral("unticking the last system is refused"), QStringLiteral("-E-"));
    click(gps, QStringLiteral("ticking GPS gives GPS and Galileo"), QStringLiteral("GE-"));
}

/// Tests opening plots in windows of their own (PopOutWindow) and putting them back.
///
/// Every PlotWidget, SkyPlotWidget and GlobeWidget of the window is opened in a window of its own and closed again.
/// Out, it must be in an open window with a title; back, it must be in exactly the place it had (parent, splitter slot
/// or layout item with its grid cell, stretch and alignment), shown or hidden as before, and no placeholder may be
/// left. Then, with one plot out at a time: the right-click menu's item must move it both ways; it must be read-only
/// whenever its page is; clearing its page must clear a sky plot and the globe; and closing the main window must put
/// it back. Last, a main window deleted with a plot out must not crash.
/// @note Defined outside the anonymous namespace; it needs no recording.
void testPopOut()
{
    note(QStringLiteral("Plots in windows of their own"));
    MainWindow w;
    w.setAttribute(Qt::WA_DontShowOnScreen);
    w.show();
    QCoreApplication::processEvents();
    // Lets the windows closed so far delete themselves, as the event loop would
    const auto settle = [] {
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        QCoreApplication::processEvents();
    };

    QList<QWidget*> plots;
    for (PlotWidget* p : w.findChildren<PlotWidget*>()) plots << p;
    for (SkyPlotWidget* s : w.findChildren<SkyPlotWidget*>()) plots << s;
    for (GlobeWidget* g : w.findChildren<GlobeWidget*>()) plots << g;
    QStringList notOut, notBack;
    for (QWidget* plot : plots) {
        const QString before = placeOf(plot);
        const bool hidden = plot->isHidden();
        PopOutWindow* win = PopOutWindow::popOut(plot);
        if (!win || PopOutWindow::of(plot) != win || plot->window() != win || !win->isVisible()
            || win->windowTitle().isEmpty())
            notOut << where(plot);
        if (win) win->close();
        settle();
        if (before.contains(QLatin1String("in no layout")) || placeOf(plot) != before || plot->isHidden() != hidden
            || plot->window() != &w || PopOutWindow::of(plot))
            notBack << QStringLiteral("%1 (%2, was %3)").arg(where(plot), placeOf(plot), before);
    }
    // Names the plots at fault after a check, if there are any
    const auto plotList = [](const QString& what, const QStringList& list) {
        return list.isEmpty() ? QString() : what + list.join(QStringLiteral("; "));
    };
    check(plots.size() >= 50 && notOut.isEmpty(), QStringLiteral("all %1 plots open in a window of their own")
              .arg(plots.size()) + plotList(QStringLiteral(" but "), notOut));
    check(notBack.isEmpty(), QStringLiteral("closing the window puts each back in its place")
              + plotList(QStringLiteral(": not "), notBack));
    const bool leftBehind = !w.findChildren<QWidget*>(QStringLiteral("popOutPlaceholder")).isEmpty()
                            || !w.findChildren<PopOutWindow*>().isEmpty();
    check(!leftBehind,
          QStringLiteral("no window or placeholder is left behind"));

    // The right-click menu's item, both ways; the move waits for the menu to be done
    auto* tracking = w.findChild<PageBase*>(QStringLiteral("trackingPage"));
    PlotWidget* plot = tracking->findChild<PlotWidget*>();
    const QString place = placeOf(plot);
    const auto menuItem = [&] {
        QMenu menu;
        PopOutWindow::addMenuAction(menu, plot);
        QAction* item = menu.actions().value(0);
        const QString text = item ? item->text() : QString();
        if (item) item->trigger();
        settle();
        return text;
    };
    const QString open = menuItem();
    check(open == QLatin1String("Open in its own window") && PopOutWindow::of(plot),
          QStringLiteral("the menu's \"%1\" opens the plot in a window of its own").arg(open));
    // Locked with its page, as during a live run, and it can come and go all the same
    tracking->setPlotsLocked(true);
    const bool lockedOut = plot->isLocked() && plot->isEnabled() && plotsAre(tracking, true);
    menuItem();
    const bool lockedIn = !PopOutWindow::of(plot) && plot->isLocked();
    menuItem();
    check(lockedOut && lockedIn && PopOutWindow::of(plot) && plot->isLocked(),
          QStringLiteral("a plot out is locked with its page's, and goes back and out again while locked"));
    tracking->setPlotsLocked(false);
    check(!plot->isLocked() && plotsAre(tracking, false), QStringLiteral("and is unlocked with them"));
    const QString back = menuItem();
    check(back == QLatin1String("Put back in the page") && !PopOutWindow::of(plot) && placeOf(plot) == place,
          QStringLiteral("the menu's \"%1\" puts it back").arg(back));

    // A sky plot out is cleared with its page, which records its sky plots
    auto* satellites = w.findChild<PageBase*>(QStringLiteral("satellitesPage"));
    SkyPlotWidget* sky = satellites->findChild<SkyPlotWidget*>();
    PopOutWindow::popOut(sky);
    SkyPlotWidget::Sat sat;
    sat.prn = 5;
    sat.el = 45;
    sky->setData({sat}, {});
    satellites->clearContents();
    check(sky->satellites().isEmpty(), QStringLiteral("clearing a page clears its sky plot while it is out"));
    // And the Globe page its globe, which it keeps itself
    auto* globePage = w.findChild<PageBase*>(QStringLiteral("globePage"));
    auto* globe = globePage->findChild<GlobeWidget*>();
    PopOutWindow* globeOut = PopOutWindow::popOut(globe);
    GlobeWidget::Sat globeSat;
    globeSat.prn = 5;
    globeSat.pos = Vec3(26.56e6, 0, 0);
    globe->setData({globeSat});
    globe->setReceiver(45, 10, 100);
    globePage->clearContents();
    check(globe->satellites().isEmpty() && !globe->hasReceiver(), QStringLiteral("and the Globe page its globe"));
    if (globeOut) globeOut->close();
    settle();

    // Closing the main window puts the plot back and closes its window
    w.close();
    settle();
    check(!PopOutWindow::of(sky) && sky->window() == &w && w.findChildren<PopOutWindow*>().isEmpty(),
          QStringLiteral("closing the main window puts the plots back"));

    // Deleted with a plot out: the page goes first, then the window with the plot (a crash would end the tests)
    {
        MainWindow other;
        PopOutWindow::popOut(other.findChild<PlotWidget*>());
    }
    check(true, QStringLiteral("a main window deleted with a plot out goes cleanly"));
}

/// Tests what a locked plot (PlotWidget::setLocked()) still does.
///
/// Locked, as during a live run, the wheel, a box zoom, a pan and a double click must leave the view alone and the
/// wheel must be passed on to the page; a click must still report its place, and the right-click menu must offer the
/// window of its own and the copies, but no view, legend or grid items. Locking must end a box zoom under way. Once
/// unlocked everything must work again.
/// @note Defined outside the anonymous namespace; it needs no recording.
void testPlotLock()
{
    note(QStringLiteral("Locked plots"));
    PlotWidget p;
    p.resize(420, 300);
    p.setAttribute(Qt::WA_DontShowOnScreen);
    p.show();
    p.addSeries(QStringLiteral("a"), {0, 1, 2, 3}, {0, 1, 0, 1});
    QCoreApplication::processEvents();
    int clicks = 0, moves = 0;
    QObject::connect(&p, &PlotWidget::clicked, &p, [&] { ++clicks; });
    QObject::connect(&p, &PlotWidget::xViewChanged, &p, [&] { ++moves; });
    const auto mouse = [&p](QEvent::Type type, const QPointF& at, Qt::MouseButton button) {
        QMouseEvent e(type, at, p.mapToGlobal(at), type == QEvent::MouseMove ? Qt::NoButton : button,
                      type == QEvent::MouseButtonRelease ? Qt::NoButton : button, Qt::NoModifier);
        QCoreApplication::sendEvent(&p, &e);
    };
    const auto drag = [&](Qt::MouseButton button) {
        mouse(QEvent::MouseButtonPress, {150, 100}, button);
        mouse(QEvent::MouseMove, {220, 160}, button);
        mouse(QEvent::MouseButtonRelease, {220, 160}, button);
    };
    const auto wheel = [&p] {
        QWheelEvent e(QPointF(200, 150), p.mapToGlobal(QPointF(200, 150)), QPoint(), QPoint(0, 120), Qt::NoButton,
                      Qt::NoModifier, Qt::NoScrollPhase, false);
        QCoreApplication::sendEvent(&p, &e);
        return e.isAccepted();
    };
    // The texts of the menu a right click opens, which is then closed
    const auto menu = [&] {
        QStringList items;
        QTimer::singleShot(0, &p, [&items] {
            if (auto* m = qobject_cast<QMenu*>(QApplication::activePopupWidget())) {
                for (const QAction* a : m->actions())
                    if (!a->isSeparator() && a->isEnabled()) items << a->text();
                m->close();
            }
        });
        mouse(QEvent::MouseButtonPress, {200, 150}, Qt::RightButton);
        mouse(QEvent::MouseButtonRelease, {200, 150}, Qt::RightButton);
        return items;
    };
    const QStringList all = menu();
    const double x0 = p.viewX0(), x1 = p.viewX1();
    p.setLocked(true);
    const bool passedOn = !wheel();
    drag(Qt::LeftButton);
    drag(Qt::RightButton);
    drag(Qt::MiddleButton);
    mouse(QEvent::MouseButtonDblClick, {200, 150}, Qt::LeftButton);
    mouse(QEvent::MouseButtonRelease, {200, 150}, Qt::LeftButton);
    check(passedOn && moves == 0 && p.viewX0() == x0 && p.viewX1() == x1 && clicks == 0,
          QStringLiteral("the wheel, a box zoom, a pan and a double click leave a locked plot's view alone"));
    mouse(QEvent::MouseButtonPress, {200, 150}, Qt::LeftButton);
    mouse(QEvent::MouseButtonRelease, {200, 150}, Qt::LeftButton);
    check(clicks == 1, QStringLiteral("a click on it still selects"));
    const QStringList some = menu();
    check(some.value(0) == QLatin1String("Open in its own window") && some.size() == all.size() - 3
              && some.filter(QRegularExpression(QStringLiteral("view|legend|grid"))).isEmpty(),
          QStringLiteral("its menu offers: %1").arg(some.join(QStringLiteral(", "))));
    p.setLocked(false);
    mouse(QEvent::MouseButtonPress, {150, 100}, Qt::LeftButton);
    mouse(QEvent::MouseMove, {220, 160}, Qt::LeftButton);
    p.setLocked(true);
    mouse(QEvent::MouseButtonRelease, {220, 160}, Qt::LeftButton);
    check(moves == 0 && p.viewX0() == x0, QStringLiteral("locking ends a box zoom under way"));
    p.setLocked(false);
    const bool taken = wheel();
    drag(Qt::LeftButton);
    check(taken && moves == 2 && p.viewX0() > x0 && p.viewX1() < x1 && menu() == all,
          QStringLiteral("unlocked it zooms again, and has its whole menu"));
}

/// Tests that what the user chooses on a page stays chosen while a live run refreshes it.
///
/// With made-up results in live mode, refreshed as each snapshot does. The epoch selector must follow the newest fix
/// while it is at the end, and otherwise keep its fix while new ones are added and old ones dropped, take the oldest
/// left once its own is gone, and follow again when put back at the end. A satellite must stay chosen while others
/// come and go, also on the Tracking page's two channel selectors, each its own, and a selector must not change while
/// its list is open. The correlator shape must stay at the moment chosen, and the subframe chosen must stay shown
/// while older ones are dropped.
/// @note Defined outside the anonymous namespace; it needs no recording.
void testLiveChoices()
{
    note(QStringLiteral("Choices kept during a live run"));
    Receiver rx;
    setLiveMode(true);
    setReadableStage(Receiver::StageSolved);
    const auto add = [&rx](int from, int count) {
        for (int i = from; i < from + count; ++i) {
            NavSolution s;
            s.valid = true;
            s.index = i;
            s.gpsTime = 1000 + i;
            rx.pvt.sols.push_back(s);
        }
        rx.pvt.nValid = int(rx.pvt.sols.size());
    };
    const auto drop = [&rx](int count) { rx.pvt.sols.erase(rx.pvt.sols.begin(), rx.pvt.sols.begin() + count); };
    // One tracked and decoded channel per satellite, each with 20 s of entries and a subframe every 6 s
    const auto channels = [&rx](const QVector<int>& prns, int firstMs) {
        rx.trk.clear();
        rx.nav.clear();
        rx.pvt.usableChannels.clear();
        for (int prn : prns) {
            TrackingChannel t;
            t.prn = prn;
            t.channel = prn;
            t.numMs = 20000;
            for (int k = 0; k < t.numMs; ++k) t.blockStart.push_back(qint64(firstMs + k) * 4000);
            rx.pvt.usableChannels.push_back(int(rx.trk.size()));
            rx.trk.push_back(t);
            NavChannel n;
            n.prn = prn;
            n.channel = prn;
            for (int ms = (6000 - firstMs % 6000) % 6000; ms < t.numMs; ms += 6000) {
                Subframe sf;
                sf.startMs = ms;
                sf.towCount = (firstMs + ms) / 6000;
                n.subframes.push_back(sf);
            }
            rx.nav.push_back(n);
        }
    };

    channels({3, 7, 12}, 0);
    add(100, 10);
    SatellitesPage page;
    page.setReceiver(&rx);
    page.refresh();
    auto* epoch = page.findChild<QSpinBox*>(QStringLiteral("epochSpin"));
    auto* slider = page.findChild<QSlider*>(QStringLiteral("epochSlider"));
    auto* prn = page.findChild<QComboBox*>(QStringLiteral("prnCombo"));
    const auto shown = [&] { return rx.pvt.sols[size_t(epoch->value())].index; };
    const bool starts = shown() == 109;
    add(110, 2);
    page.refresh();
    check(starts && shown() == 111 && slider->value() == epoch->value(), QStringLiteral("the time follows the newest fix"));
    slider->setValue(6);
    add(112, 3);
    page.refresh();
    const bool kept = shown() == 106;
    drop(4);
    page.refresh();
    check(kept && shown() == 106 && epoch->value() == 2 && slider->value() == 2 && slider->maximum() == 10,
          QStringLiteral("a fix chosen stays while fixes are added and old ones dropped"));
    drop(5);
    page.refresh();
    check(shown() == 109 && epoch->value() == 0, QStringLiteral("dropped itself, it gives way to the oldest fix left"));
    slider->setValue(slider->maximum());
    add(115, 1);
    page.refresh();
    check(shown() == 115, QStringLiteral("back at the end it follows again"));

    // The satellite: by itself, not by its place; and not under the user's hand
    prn->setCurrentIndex(prn->findData(7));
    channels({7, 12, 20}, 0);
    page.refresh();
    check(prn->currentData().toInt() == 7 && prn->count() == 3 && prn->currentIndex() == 0,
          QStringLiteral("a satellite chosen stays when the others change"));
    page.show();
    prn->showPopup();
    channels({7, 20}, 0);
    page.refresh();
    const bool heldOpen = prn->count() == 3;
    prn->hidePopup();
    page.refresh();
    check(heldOpen && prn->count() == 2 && prn->currentData().toInt() == 7,
          QStringLiteral("a selector does not change while its list is open"));

    // The Tracking page: two selectors, and the moment of the correlator shape
    channels({3, 7, 12}, 0);
    TrackingPage tracking;
    tracking.setReceiver(&rx);
    tracking.refresh();
    auto* detail = tracking.findChild<QComboBox*>(QStringLiteral("channelCombo"));
    auto* shape = tracking.findChild<QComboBox*>(QStringLiteral("shapeChannelCombo"));
    auto* moment = tracking.findChild<QSlider*>(QStringLiteral("shapeMsSlider"));
    const bool behind = moment->value() == 19500;
    detail->setCurrentIndex(2);
    shape->setCurrentIndex(1);
    channels({5, 7, 12}, 2000);
    tracking.refresh();
    check(behind && detail->currentData().toInt() == 12 && shape->currentData().toInt() == 7 && moment->value() == 19500,
          QStringLiteral("each channel selector keeps its satellite, and the correlator shape follows the run"));
    moment->setValue(12000);
    channels({5, 7, 12}, 5000);
    tracking.refresh();
    const bool held = moment->value() == 9000;
    shape->setCurrentIndex(0);
    const bool heldThere = moment->value() == 9000;
    channels({5, 7, 12}, 20000);
    tracking.refresh();
    const bool oldest = moment->value() == 0;
    moment->setValue(moment->maximum());
    channels({5, 7, 12}, 21000);
    tracking.refresh();
    check(held && heldThere && oldest && moment->value() == 19500,
          QStringLiteral("a moment chosen for the shape stays, on another channel too, until it is dropped"));

    // The Navigation message page: the subframe, found again by its time
    channels({3, 7}, 0);
    NavMessagePage message;
    message.setReceiver(&rx);
    message.refresh();
    auto* list = message.findChild<DataTable*>(QStringLiteral("subframesTable"));
    auto* of = message.findChild<QComboBox*>(QStringLiteral("channelCombo"));
    const auto tow = [&] { return rx.nav[size_t(of->currentIndex())].subframes[size_t(list->currentKey().toInt())].towCount; };
    list->selectRow(2);
    const int chosen = tow();
    channels({3, 7}, 7000);
    message.refresh();
    const bool same = chosen == 2 && tow() == 2 && list->currentRow() == 0;
    of->setCurrentIndex(1);
    check(same && tow() == 2, QStringLiteral("a subframe chosen stays shown as older ones go, and on another channel"));
    setLiveMode(false);
    setReadableStage(0);
}

/// Tests the light and the dark theme.
///
/// The colours of both must stand out as WCAG 2.2 asks. The choices of View > Theme must act at once on the plots, in
/// the window and in one of their own, and on coloured table cells, without a page computing anything again; the choice
/// must be saved by closing the window and applied by the next one.
/// @note Defined outside the anonymous namespace; it needs no recording. It leaves the theme that follows the system.
void testThemes()
{
    note(QStringLiteral("Themes"));
    // ---- The colours themselves: text needs a contrast of 4.5 against what is behind it, everything else 3
    for (const bool dark : {false, true}) {
        const Theme& t = Theme::of(dark);
        const QString name = dark ? QStringLiteral("dark") : QStringLiteral("light");
        QStringList weak;
        const auto need = [&weak](const char* what, const QColor& c, const QColor& behind, double least) {
            const double has = Theme::contrast(c, behind);
            if (has < least) weak << QStringLiteral("%1 %2").arg(QLatin1String(what)).arg(has, 0, 'f', 2);
        };
        for (const QColor& behind : {t.window, t.card, t.hover, t.alternate}) {
            need("text", t.text, behind, 4.5);
            need("muted", t.muted, behind, 4.5);
            need("accent", t.accent, behind, 3);
        }
        for (const QColor& c : {t.good, t.warning, t.critical}) need("state", c, t.card, 4.5);
        for (const QColor& fill : {t.start, t.startHover, t.stop, t.stopHover}) need("button", Qt::white, fill, 4.5);
        need("chosen row", t.text, t.chosen, 4.5);
        check(weak.isEmpty(), QStringLiteral("texts and controls of the %1 theme stand out %2").arg(name, weak.join(QStringLiteral(", "))));
        weak.clear();
        // Every satellite's colour in both; the fixed plot colours have been chosen for white, and are fitted to dark
        for (int prn = 1; prn <= 32; ++prn) need("satellite", Theme::mark(prnColor(prn), dark), t.card, 2.99);
        if (dark)
            for (int i = 0; i < 12; ++i) need("series", Theme::mark(seriesColor(i), dark), t.card, 2.99);
        check(weak.isEmpty(), QStringLiteral("plot colours of the %1 theme stand out %2").arg(name, weak.join(QStringLiteral(", "))));
    }
    check(Theme::mark(ink::black, true).lightness() > 200 && Theme::mark(ink::black, false) == QColor(ink::black)
              && Theme::mark(ink::sheer(ink::green, 30), true).alpha() == 30,
          QStringLiteral("black in a plot is the colour of the text, and translucent colours stay so"));

    // ---- The menu: one choice at a time, which acts at once on the window, its plots and tables, and a pop-out window
    QSettings().remove(QStringLiteral("window/theme"));
    const auto choose = [](const MainWindow& w, const char* action) {
        w.findChild<QAction*>(QLatin1String(action))->trigger();
        QCoreApplication::processEvents();
    };
    // The colour in the middle of the top edge of a widget, just inside: the surface of its card
    const auto surface = [](QWidget* w) { return w->grab().toImage().pixelColor(w->width() / 2, 4); };
    {
        MainWindow w;
        w.resize(1280, 760);
        w.setAttribute(Qt::WA_DontShowOnScreen);
        w.show();
        const QAction* system = w.findChild<QAction*>(QStringLiteral("actionThemeSystem"));
        check(system->isChecked() && Theme::choice() == Theme::Choice::System, QStringLiteral("a first start follows the system"));
        auto* pages = w.findChild<QTabWidget*>(QStringLiteral("pages"));
        for (int i = 0; i < pages->count(); ++i)
            if (pages->tabText(i) == QStringLiteral("C/A codes")) pages->setCurrentIndex(i);
        PlotWidget* plot = pages->currentWidget()->findChildren<PlotWidget*>().value(0);
        PlotWidget* popped = pages->currentWidget()->findChildren<PlotWidget*>().value(1);
        auto* table = pages->currentWidget()->findChild<DataTable*>();
        PopOutWindow::popOut(popped);
        QCoreApplication::processEvents();
        choose(w, "actionThemeLight");
        const QImage light = plot->grab().toImage(), lightTable = table->viewport()->grab().toImage();
        check(!Theme::isDark() && surface(plot) == Theme::of(false).card && surface(popped) == Theme::of(false).card,
              QStringLiteral("Light: the plots are light, in the window and out of it"));
        const auto size = plot->series(0).x.size();
        choose(w, "actionThemeDark");
        const QImage dark = plot->grab().toImage(), darkTable = table->viewport()->grab().toImage();
        check(Theme::isDark() && surface(plot) == Theme::of(true).card && surface(popped) == Theme::of(true).card,
              QStringLiteral("Dark: the plots are dark, in the window and out of it"));
        check(dark != light && plot->series(0).x.size() == size && size > 0, QStringLiteral("the same data is drawn in other colours"));
        // Cells with a background of their own (the code checks are green), in the dark theme
        const auto brightest = [](const QImage& img) {
            int cells = 0;
            for (int y = 0; y < img.height(); y += 2)
                for (int x = 0; x < img.width(); x += 2)
                    if (img.pixelColor(x, y) == goodColor()) ++cells;
            return cells;
        };
        check(brightest(lightTable) > 100 && brightest(darkTable) == 0, QStringLiteral("coloured cells turn dark too"));
        int ticked = 0;
        for (const char* a : {"actionThemeSystem", "actionThemeLight", "actionThemeDark"})
            ticked += w.findChild<QAction*>(QLatin1String(a))->isChecked();
        check(ticked == 1, QStringLiteral("one theme is ticked"));
        w.close();
    }
    check(QSettings().value(QStringLiteral("window/theme")).toString() == QStringLiteral("dark"), QStringLiteral("closing saves the theme"));

    // ---- The next start
    Theme::choose(Theme::Choice::Light);
    {
        MainWindow w;
        check(Theme::isDark() && w.findChild<QAction*>(QStringLiteral("actionThemeDark"))->isChecked(),
              QStringLiteral("the next start has the saved theme"));
        choose(w, "actionThemeSystem");
        w.close();
    }
    check(QSettings().value(QStringLiteral("window/theme")).toString() == QStringLiteral("system"),
          QStringLiteral("following the system is saved like the others"));

    // ---- Text on coloured cells, whatever colour a page gives them
    for (const bool dark : {false, true}) {
        Theme::choose(dark ? Theme::Choice::Dark : Theme::Choice::Light);
        double least = 21;
        for (int hue = 0; hue < 360; hue += 10)
            for (const int value : {130, 190, 230, 255})
                for (const int saturation : {0, 40, 90, 140}) {
                    const QColor back = Theme::cell(QColor::fromHsv(hue, saturation, value));
                    const QColor text = Theme::current().text;
                    least = std::min(least, Theme::contrast(Theme::contrast(text, back) >= 4.5 ? text : Theme::textOn(back), back));
                }
        check(least >= 4.5, QStringLiteral("text on coloured cells can be read, contrast at least %1").arg(least, 0, 'f', 1));
    }
    Theme::choose(Theme::Choice::System);
}

/// Tests that a plot is drawn again whenever what it shows changes.
///
/// PlotWidget keeps an image of the plot and copies it for repaints that only move the hover read-out, so every
/// change must throw that image away. After each kind of change (a series added or changed, markers, text, a span,
/// a circle, the title and labels, the legend, the view, a heat map, clearing) the plot as grabbed must differ from
/// before. Last, a plot with far more marker labels in one place than there is room for must still be drawn quickly.
/// @note Defined outside the anonymous namespace; it needs no recording.
void testPlotRedraw()
{
    note(QStringLiteral("Plots redraw when they change"));
    PlotWidget p;
    p.resize(420, 300);
    p.setAttribute(Qt::WA_DontShowOnScreen);
    p.show();
    p.addSeries(QStringLiteral("a"), {0, 1, 2, 3}, {0, 1, 0, 1});
    QCoreApplication::processEvents();
    QImage last = p.grab().toImage();
    QStringList stale;
    const auto change = [&](const QString& what, const std::function<void()>& make) {
        make();
        const QImage now = p.grab().toImage();
        if (now == last) stale << what;
        last = now;
    };
    change(QStringLiteral("a series added"), [&] { p.addSeries(QStringLiteral("b"), {0, 1, 2, 3}, {1, 0, 1, 0}); });
    change(QStringLiteral("a series changed"), [&] { p.series(0).color = Qt::magenta; });
    change(QStringLiteral("a vertical marker"), [&] { p.addVLine(1.5, Qt::red); });
    change(QStringLiteral("a horizontal marker"), [&] { p.addHLine(0.5, Qt::darkGreen); });
    change(QStringLiteral("a text"), [&] { p.addText(2, 0.5, QStringLiteral("text")); });
    change(QStringLiteral("a span"), [&] { p.addSpan(0.5, 1, QColor(255, 200, 0, 80)); });
    change(QStringLiteral("a circle"), [&] { p.addCircle(1, 0.5, 0.3, Qt::blue); });
    change(QStringLiteral("the title"), [&] { p.setTitle(QStringLiteral("Title")); });
    change(QStringLiteral("the axis labels"),
           [&] { p.setLabels(QStringLiteral("Title"), QStringLiteral("x"), QStringLiteral("y")); });
    change(QStringLiteral("the legend"), [&] { p.setLegendVisible(false); });
    change(QStringLiteral("the view"), [&] { p.setView(0, 1, 0, 1); });
    change(QStringLiteral("the view rescaled"), [&] { p.autoScale(); });
    change(QStringLiteral("a heat map"), [&] { p.setHeatmap({1, 2, 3, 4}, 2, 2, 0, 3, 0, 1); });
    change(QStringLiteral("clearing"), [&] { p.clear(); });
    check(stale.isEmpty(), QStringLiteral("a plot is drawn again after every kind of change%1")
              .arg(stale.isEmpty() ? QString() : QStringLiteral(" but ") + stale.join(QStringLiteral(", "))));

    // Many labels in one place are moved clear of each other; however crowded it gets, drawing must come to an end
    p.addSeries(QStringLiteral("a"), {0, 1, 2, 3}, {0, 1, 0, 1});
    for (int i = 0; i < 60; ++i) {
        p.addVLine(1.5 + 1e-3 * i, Qt::red, QStringLiteral("vertical %1").arg(i));
        p.addHLine(0.5 + 1e-3 * i, Qt::darkGreen, QStringLiteral("horizontal %1").arg(i));
        p.addCircle(1.5, 0.5, 0.1 + 1e-3 * i, Qt::blue, QStringLiteral("circle %1").arg(i));
    }
    QElapsedTimer clock;
    clock.start();
    const QImage crowded = p.grab().toImage();
    check(!crowded.isNull() && clock.elapsed() < 2000,
          QStringLiteral("a plot with 180 labels in one place is drawn in %1 ms").arg(clock.elapsed()));
}

/// Tests the globe of the Globe page (GlobeWidget), and the page in the window.
///
/// The continents must be read from the resource, with land and sea where they are on earth. The view must be
/// orthographic and to scale: at zoom 1 a satellite above the equator 90 degrees east is drawn to the right of the
/// centre at its true distance, one above the north pole straight up, and one on the far side is hidden. The earth
/// must be the right way round: across the half in view, away from coasts and the grid, it is green where the land
/// mask has land and blue where it has sea. Dragging must turn the globe, the wheel zoom it while keeping the point
/// under the mouse, a click on a satellite report it, the first receiver turn to the centre while a view the user
/// chose stays, clear() put back the start, and every display option change the picture. A large earth must be
/// drawn quickly enough to turn. Last, the window must have the Globe tab after Position. Saves globe.png when
/// TEST_GUI_SHOTS names a directory.
/// @note Defined outside the anonymous namespace; it needs no recording.
void testGlobe()
{
    note(QStringLiteral("Globe"));
    check(GlobeWidget::landRingCount() > 1000,
          QStringLiteral("the continents are read from :/land.bin (%1 rings)").arg(GlobeWidget::landRingCount()));
    struct Place
    {
        const char* name;
        double lat, lon;
        bool land;
    };
    const Place places[] = {{"the Congo", 0, 20, true},          {"Kansas", 39, -98, true},
                            {"Siberia", 62, 100, true},          {"Australia", -25, 134, true},
                            {"Brazil", -10, -55, true},          {"Antarctica", -82, 30, true},
                            {"the Atlantic", 0, -30, false},     {"the Pacific", 10, -150, false},
                            {"the Indian Ocean", -30, 80, false}, {"the Mediterranean", 35, 18, false}};
    QStringList wrong;
    for (const Place& pl : places)
        if (GlobeWidget::isLand(pl.lat, pl.lon) != pl.land) wrong << QLatin1String(pl.name);
    check(wrong.isEmpty(), QStringLiteral("land and sea where they are on earth%1")
              .arg(wrong.isEmpty() ? QString() : QStringLiteral(", but not ") + wrong.join(QStringLiteral(", "))));

    GlobeWidget g;
    g.resize(600, 600);
    g.setAttribute(Qt::WA_DontShowOnScreen);
    g.show();
    QCoreApplication::processEvents();
    const QPointF c(300, 300);
    const double orbit = 26.56e6;   // radius of the GPS orbits (m)
    const double rad = kPi / 180;
    const auto unit = [rad](double lat, double lon) {
        return Vec3(std::cos(lat * rad) * std::cos(lon * rad), std::cos(lat * rad) * std::sin(lon * rad),
                    std::sin(lat * rad));
    };
    g.setView(0, 0, 1);
    const QPointF east = g.toScreen(Vec3(0, orbit, 0)), north = g.toScreen(Vec3(0, 0, orbit));
    // At zoom 1, 30 500 km fill half the side less 8 px: 292 px
    const double expected = 292 * orbit / 30.5e6;
    check(std::abs(east.x() - c.x() - expected) < 0.5 && std::abs(east.y() - c.y()) < 0.5
              && std::abs(north.y() - (c.y() - expected)) < 0.5 && std::abs(north.x() - c.x()) < 0.5
              && QLineF(g.toScreen(Vec3(orbit, 0, 0)), c).length() < 0.5,
          QStringLiteral("to scale with north up: a satellite 90° east is drawn %1 px right of the centre")
              .arg(east.x() - c.x(), 0, 'f', 1));
    check(g.behindEarth(Vec3(-orbit, 0, 0)) && !g.behindEarth(Vec3(orbit, 0, 0))
              && !g.behindEarth(Vec3(-orbit, 7e6, 0)),
          QStringLiteral("a satellite behind the earth is hidden, one in front or beside it is not"));

    // Every 10 degrees across the half in view (within 70 degrees of its centre), between the grid lines and at
    // least a degree from a coast: green over land, blue over sea
    g.setView(10, 20, 3.5);
    const QImage img = g.grab().toImage();
    const double dpr = img.devicePixelRatio();
    int agree = 0, total = 0;
    QStringList off;
    for (int lat = -55; lat <= 55; lat += 10)
        for (int lon = -55; lon <= 95; lon += 10) {
            if (unit(lat, lon).dot(unit(10, 20)) < std::cos(70 * rad)) continue;
            const bool land = GlobeWidget::isLand(lat, lon);
            bool coast = false;
            for (int dla = -1; dla <= 1; ++dla)
                for (int dlo = -1; dlo <= 1; ++dlo) coast |= GlobeWidget::isLand(lat + dla, lon + dlo) != land;
            if (coast) continue;
            const QPointF q = g.toScreen(unit(lat, lon) * 6371e3);
            const QColor col = img.pixelColor(int(q.x() * dpr), int(q.y() * dpr));
            ++total;
            if ((col.green() > col.blue()) == land) ++agree;
            else off << QStringLiteral("%1°,%2°").arg(lat).arg(lon);
        }
    check(total >= 40 && agree == total,
          QStringLiteral("the earth is drawn the right way round: %1 of %2 points green on land and blue at sea%3")
              .arg(agree).arg(total)
              .arg(off.isEmpty() ? QString() : QStringLiteral(", not ") + off.join(QStringLiteral(" "))));

    // Dragging right brings the west to the centre, dragging down the north
    const auto mouse = [&g](QEvent::Type type, const QPointF& pos, Qt::MouseButton button, Qt::MouseButtons buttons) {
        QMouseEvent e(type, pos, g.mapToGlobal(pos), button, buttons, Qt::NoModifier);
        QCoreApplication::sendEvent(&g, &e);
    };
    const auto drag = [&](const QPointF& by) {
        mouse(QEvent::MouseButtonPress, c, Qt::LeftButton, Qt::LeftButton);
        mouse(QEvent::MouseMove, c + by, Qt::NoButton, Qt::LeftButton);
        mouse(QEvent::MouseButtonRelease, c + by, Qt::LeftButton, Qt::NoButton);
    };
    g.setView(0, 0, 1);
    drag(QPointF(60, 0));
    const double westward = g.viewLon(), level = g.viewLat();
    drag(QPointF(0, 60));
    check(westward < -10 && std::abs(level) < 1e-9 && g.viewLat() > 10,
          QStringLiteral("dragging turns the globe: right to longitude %1°, then down to latitude %2°")
              .arg(westward, 0, 'f', 1).arg(g.viewLat(), 0, 'f', 1));
    // Two wheel steps at the centre zoom by 1.2 twice; one off the centre keeps the point under the mouse
    g.setView(0, 0, 1);
    QWheelEvent twice(c, g.mapToGlobal(c), QPoint(), QPoint(0, 240), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase,
                      false);
    QCoreApplication::sendEvent(&g, &twice);
    const double zoomed = g.zoom();
    g.setView(0, 0, 4);
    const QPointF at = c + QPointF(100, -50);
    const double r = 4 * 292 * 6371e3 / 30.5e6;     // earth's radius in pixels at zoom 4
    const double x = 100 / r, y = 50 / r;
    const Vec3 under = Vec3(std::sqrt(1 - x * x - y * y), x, y) * 6371e3;   // seen from latitude 0, longitude 0
    QWheelEvent once(at, g.mapToGlobal(at), QPoint(), QPoint(0, 120), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase,
                     false);
    QCoreApplication::sendEvent(&g, &once);
    const double moved = QLineF(g.toScreen(under), at).length();
    check(std::abs(zoomed - 1.44) < 1e-9 && std::abs(g.zoom() - 4.8) < 1e-9 && moved < 2,
          QStringLiteral("the wheel zooms by 1.2 a step, and the point under the mouse moves %1 px")
              .arg(moved, 0, 'f', 2));

    // A click on a satellite reports it, a drag over it does not
    g.setView(0, 0, 1);
    GlobeWidget::Sat sat;
    sat.prn = 7;
    sat.pos = Vec3(0, 0, orbit);
    sat.color = Qt::red;
    g.setData({sat});
    g.grab();   // a paint records where the satellite is drawn
    int clicked = 0;
    QObject::connect(&g, &GlobeWidget::satelliteClicked, &g, [&clicked](int prn) { clicked = prn; });
    const QPointF on = g.toScreen(sat.pos);
    mouse(QEvent::MouseButtonPress, on, Qt::LeftButton, Qt::LeftButton);
    mouse(QEvent::MouseButtonRelease, on, Qt::LeftButton, Qt::NoButton);
    const int first = clicked;
    clicked = 0;
    mouse(QEvent::MouseButtonPress, on, Qt::LeftButton, Qt::LeftButton);
    mouse(QEvent::MouseMove, on + QPointF(20, 0), Qt::NoButton, Qt::LeftButton);
    mouse(QEvent::MouseButtonRelease, on + QPointF(20, 0), Qt::LeftButton, Qt::NoButton);
    check(first == 7 && clicked == 0, QStringLiteral("a click on a satellite reports it, a drag does not"));

    // The first receiver turns to the centre; after the user turned the globe a new one leaves the view alone
    g.clear();
    g.setReceiver(45, 10, 100);
    const bool turned = std::abs(g.viewLat() - 45) < 1e-9 && std::abs(g.viewLon() - 10) < 1e-9;
    g.setView(0, 0, 2);
    g.clearReceiver();
    g.setReceiver(46, 11, 100);
    const bool kept = g.viewLat() == 0 && g.viewLon() == 0;
    g.centreOnReceiver();
    check(turned && kept && std::abs(g.viewLat() - 46) < 1e-9 && std::abs(g.viewLon() - 11) < 1e-9 && g.zoom() == 2,
          QStringLiteral("the first receiver turns to the centre, a later one keeps the view, and centring turns "
                         "to it"));
    g.clear();
    check(g.satellites().isEmpty() && !g.hasReceiver() && g.viewLat() == 0 && g.viewLon() == 0 && g.zoom() == 1,
          QStringLiteral("clearing empties the globe and puts the view back"));

    // Each display option changes the picture, and each switch is announced once
    g.setReceiver(45, 10, 100);
    GlobeWidget::Sat used;
    used.prn = 5;
    used.pos = unit(50, 30) * orbit;
    used.orbitNormal = Vec3(-used.pos.y, used.pos.x, 0);
    used.color = QColor(31, 119, 180);
    used.sightLine = true;
    GlobeWidget::Sat predicted;
    predicted.prn = 9;
    predicted.pos = unit(20, -20) * orbit;
    predicted.color = QColor(120, 120, 120);
    predicted.filled = false;
    g.setData({used, predicted});
    const QString shots = qEnvironmentVariable("TEST_GUI_SHOTS");
    if (!shots.isEmpty() && QDir().mkpath(shots)) g.grab().save(QDir(shots).filePath(QStringLiteral("globe.png")));
    int announced = 0;
    QObject::connect(&g, &GlobeWidget::displayChanged, &g, [&announced] { ++announced; });
    QImage last = g.grab().toImage();
    QStringList stale;
    const auto change = [&](const QString& what, const std::function<void()>& make) {
        make();
        const QImage now = g.grab().toImage();
        if (now == last) stale << what;
        last = now;
    };
    change(QStringLiteral("orbits off"), [&] { g.setOrbitsVisible(false); });
    change(QStringLiteral("lines of sight off"), [&] { g.setSightLinesVisible(false); });
    change(QStringLiteral("predicted satellites off"), [&] { g.setPredictedVisible(false); });
    change(QStringLiteral("a satellite marked"), [&] { g.setSelectedPrn(5); });
    change(QStringLiteral("turned"), [&] { g.setView(40, 20, 1); });
    change(QStringLiteral("zoomed"), [&] { g.setView(40, 20, 2); });
    check(stale.isEmpty() && announced == 3,
          QStringLiteral("the globe is drawn again after every change%1, and %2 switches announced")
              .arg(stale.isEmpty() ? QString() : QStringLiteral(" but ") + stale.join(QStringLiteral(", ")))
              .arg(announced));

    // A large earth, drawn afresh for each of 5 views as while it is turned
    GlobeWidget large;
    large.resize(1200, 900);
    large.setAttribute(Qt::WA_DontShowOnScreen);
    large.show();
    QElapsedTimer timer;
    timer.start();
    for (int i = 0; i < 5; ++i) {
        large.setView(30, 10 * i, 6);
        large.grab();
    }
    const double ms = timer.elapsed() / 5.0;
    check(ms < 500, QStringLiteral("a large earth is drawn in %1 ms").arg(ms, 0, 'f', 0));

    // In the window: the tab after Position
    MainWindow w;
    w.setAttribute(Qt::WA_DontShowOnScreen);
    w.show();
    auto* pages = widget<QTabWidget>(w, "pages");
    int globeTab = -1, positionTab = -1;
    for (int i = 0; i < pages->count(); ++i) {
        if (pages->widget(i)->objectName() == QLatin1String("globePageArea")) globeTab = i;
        if (pages->widget(i)->objectName() == QLatin1String("positionPageArea")) positionTab = i;
    }
    check(globeTab >= 0 && globeTab == positionTab + 1 && pages->tabText(globeTab) == QLatin1String("Globe"),
          QStringLiteral("the Globe tab follows the Position tab"));
}

/// Tests the date and time on the Position page's summary, in the chosen time zone and GPS week.
///
/// With two made-up fixes 60 s apart in week 297 (mod 1024) and nothing to settle the week, the GPS week selector
/// must offer weeks 297, 1321, 2345 and 3369 (1985, 2005, 2024 and 2044) and start at the latest not in the future; the
/// date must be the fixes' GPS time less that week's leap seconds, and the plots' time axes must read "Time (UTC)". A
/// week whose third date is still to come must offer it too, and start at the second. A week chosen, also a future
/// one, must be remembered for the next refresh, a time zone must convert the times and label the axes with its name
/// and offset, and redraw them. Then the week must be settled, with the selector off, by 13 GPS leap seconds and by a
/// Galileo week, while 18, which fit the future too, must leave 2345 and 3369 to choose from; GLONASS time and a missing week must give no date and GPS time of week on the axes; and a cleared page
/// must show nothing.
/// @note Sets readableStage() by hand and resets it to StageNone at the end, and removes the "position" settings
///       group before and after. Defined outside the anonymous namespace; it needs no recording.
void testPositionTime()
{
    note(QStringLiteral("Date and time on the Position page"));
    QSettings().remove(QStringLiteral("position"));
    Receiver rx;
    setReadableStage(Receiver::StageSolved);
    PvtOutput& p = rx.pvt;
    p.weekNumber = 297;
    p.firstGpsTime = 6 * 86400 + 19 * 3600 + 10 * 60 + 30.5;   // Saturday 19:10:30.5 GPS time
    NavSolution a, b;
    a.valid = b.valid = true;
    a.nUsed = b.nUsed = 4;
    a.gpsTime = p.firstGpsTime;
    b.gpsTime = p.firstGpsTime + 60;
    p.sols = {a, b};
    p.nValid = 2;
    PositionPage page;
    page.setReceiver(&rx);
    page.resize(1400, 900);
    page.setAttribute(Qt::WA_DontShowOnScreen);
    page.show();
    page.refresh();
    auto* weeks = page.findChild<QComboBox*>(QStringLiteral("weekCombo"));
    auto* zones = page.findChild<QComboBox*>(QStringLiteral("timeZoneCombo"));
    auto* date = page.findChild<QLabel*>(QStringLiteral("dateValue"));
    auto* enu = page.findChild<PlotWidget*>(QStringLiteral("enuPlot"));
    // The first fix's UTC time in a week, and in a zone
    const auto utc = [&p](int week) {
        const QDateTime gps = geo::gpsToDateTime(week, p.firstGpsTime);
        return gps.addSecs(-geo::leapSeconds(gps));
    };
    // The weeks in the list, e.g. "297 1321"
    const auto offered = [weeks] {
        QStringList list;
        for (int i = 0; i < weeks->count(); ++i) list << QString::number(weeks->itemData(i).toInt());
        return list.join(QLatin1Char(' '));
    };
    check(offered() == QLatin1String("297 1321 2345 3369") && weeks->isEnabled() && weeks->currentData().toInt() == 2345,
          QStringLiteral("an open week offers %1 and starts at the latest not in the future").arg(offered()));
    // A recording whose week comes round again 40 weeks from now: that date is offered, but not where it starts
    const int thisWeek = int(QDate(1980, 1, 6).daysTo(QDateTime::currentDateTimeUtc().date()) / 7);
    p.weekNumber = (thisWeek + 40) % 1024;
    page.refresh();
    check(weeks->count() == 4 && weeks->findData(thisWeek + 40) >= 0
              && weeks->currentData().toInt() == thisWeek + 40 - 1024,
          QStringLiteral("a week still to come is offered too: %1, starting at %2")
              .arg(offered()).arg(weeks->currentData().toInt()));
    p.weekNumber = 297;
    page.refresh();
    const QString start = utc(2345).toString(QStringLiteral("yyyy-MM-dd hh:mm:ss"));
    check(date->text().startsWith(start + QStringLiteral(" to ")) && date->text().contains(QLatin1String("(UTC)"))
              && enu->xLabel() == QLatin1String("Time (UTC)"),
          QStringLiteral("in UTC from %1, with the plots' time axes in UTC").arg(start));
    weeks->setCurrentIndex(weeks->findData(3369));
    page.refresh();
    check(weeks->currentData().toInt() == 3369 && date->text().startsWith(QLatin1String("2044-08-06 19:10:12"))
              && QSettings().value(QStringLiteral("position/weekRollovers")).toInt() == 3,
          QStringLiteral("a date in the future can be chosen: %1").arg(date->text().section(QLatin1Char('\n'), 0, 0)));
    weeks->setCurrentIndex(weeks->findData(1321));
    page.refresh();
    const QString start2005 = utc(1321).toString(QStringLiteral("yyyy-MM-dd hh:mm:ss"));
    check(weeks->currentData().toInt() == 1321 && date->text().startsWith(start2005)
              && QSettings().value(QStringLiteral("position/weekRollovers")).toInt() == 1,
          QStringLiteral("a week chosen is remembered: %1, 13 leap seconds then").arg(start2005));
    // A time zone converts the times and names the axes
    const int ny = zones->findData(QByteArray("America/New_York"));
    const QImage before = enu->grab().toImage();
    if (ny >= 0) zones->setCurrentIndex(ny);
    const QDateTime local = utc(1321).toTimeZone(QTimeZone("America/New_York"));
    check(ny >= 0 && date->text().contains(local.toString(QStringLiteral("hh:mm:ss")))
              && date->text().contains(QLatin1String("America/New_York, UTC-04:00"))
              && enu->xLabel() == QLatin1String("Time (America/New_York, UTC-04:00)") && enu->grab().toImage() != before
              && QSettings().value(QStringLiteral("position/timeZone")).toByteArray() == "America/New_York",
          QStringLiteral("a time zone converts the times (%1 in New York) and the axes, and is remembered")
              .arg(local.toString(QStringLiteral("hh:mm:ss"))));
    zones->setCurrentIndex(0);
    // Settled weeks: by the leap seconds GPS broadcasts, then by a Galileo week (GST week 297 is GPS week 1321)
    rx.gnav.ionoUtc.valid = true;
    rx.gnav.ionoUtc.dtls = 13;
    page.refresh();
    const bool byLeap = weeks->count() == 1 && !weeks->isEnabled() && weeks->currentData().toInt() == 1321
                        && date->text().contains(QLatin1String("from the 13 leap seconds GPS broadcasts"));
    // The leap seconds of today fit the future as well: a choice of two, starting at the past one
    rx.gnav.ionoUtc.dtls = 18;
    page.refresh();
    check(offered() == QLatin1String("2345 3369") && weeks->isEnabled() && weeks->currentData().toInt() == 2345
              && date->text().contains(QLatin1String("fit the 18 leap seconds")),
          QStringLiteral("18 leap seconds leave %1 to choose from").arg(offered()));
    rx.gnav.ionoUtc.valid = false;
    NavChannel galileo;
    galileo.prn = kGalileoIdBase + 5;
    galileo.eph.weekNumber = 297;
    rx.nav = {galileo};
    p.usableChannels = {0};
    page.refresh();
    check(byLeap && weeks->count() == 1 && !weeks->isEnabled() && weeks->currentData().toInt() == 1321
              && date->text().contains(QLatin1String("from the Galileo week")),
          QStringLiteral("the GPS leap seconds or a Galileo week settle the week"));
    // GLONASS time, or no week: no date, and GPS time of week on the axes
    rx.nav[0].prn = kGlonassIdBase + 8;
    page.refresh();
    const bool glonass = weeks->count() == 0 && date->text().contains(QLatin1String("GLONASS"))
                         && enu->xLabel() == QLatin1String("GPS time of week (s)");
    rx.nav.clear();
    p.usableChannels.clear();
    p.weekNumber = -1;
    page.refresh();
    check(glonass && weeks->count() == 0 && date->text().contains(QLatin1String("no GPS week"))
              && enu->xLabel() == QLatin1String("GPS time of week (s)"),
          QStringLiteral("GLONASS time or a missing week give no date, and GPS time of week on the axes"));
    // Nothing to show
    rx.pvt = PvtOutput();
    page.clearContents();
    page.refresh();
    check(weeks->count() == 0 && date->text() == QLatin1String("-"), QStringLiteral("a cleared page shows no date"));
    setReadableStage(Receiver::StageNone);
    QSettings().remove(QStringLiteral("position"));
}

/// Tests the player of a replayed recording: the live panel's Play, Pause, Stop and position.
///
/// Writes a made-up GPS recording (synth::writeGps(): four satellites, 20 s, no navigation message, so the receiver
/// tracks but solves no position) into a temporary directory and replays it at four times real time. Checks, in this
/// order:
/// - playing: the panel shows Pause (on), Play (off), Stop, the step buttons and the slider, which spans the 20 s
///   and moves on by itself, and no Freeze Pages; the pages are read-only; four channels are tracked;
/// - Pause: Play and Pause change places, the pages become usable, the Live page says "Paused at", the slider stands
///   still, and the tab then chosen is drawn from the paused results;
/// - the step buttons move the position by a second back and forward, where the receiver arrives with its four
///   channels; setting the slider (as dragging does), a click on its groove and the arrow and page keys move it too;
/// - a move back while the replay plays leaves it playing from the new place;
/// - at the end of the recording the replay pauses with the run still live, and Play starts it again from the start;
/// - Stop ends the run and hides the player, and closing leaves a window like a fresh one.
///
/// With TEST_GUI_SHOTS set it saves player_playing.png and player_paused.png of the whole window.
/// @note Selects the replay source and its speed through the "live" settings, read when the window is made, and
///       removes that group and "lastFile" at the end.
void testPlayer()
{
    note(QStringLiteral("The player of a replayed recording"));
    QTemporaryDir dir;
    const QString path = QDir(dir.path()).filePath(synth::gpsFileName(QStringLiteral("player")));
    if (!synth::writeGps(path, 20.0)) {
        check(false, QStringLiteral("could not write %1").arg(path));
        return;
    }
    QStringList fresh;
    {
        MainWindow first;
        first.show();
        fresh = fingerprint(first);
    }
    QSettings qs;
    qs.setValue("live/source", int(LiveSourceKind::Replay));
    qs.setValue("live/replaySpeed", 4.0);
    qs.setValue("live/updateMs", 200);
    qs.sync();
    MainWindow w;
    w.show();
    check(w.openFile(path), QStringLiteral("opened the made-up recording"));
    auto* freeze = w.findChild<QPushButton*>(QStringLiteral("freezeButton"));
    auto* play = w.findChild<QPushButton*>(QStringLiteral("playButton"));
    auto* pause = w.findChild<QPushButton*>(QStringLiteral("pauseButton"));
    auto* stopButton = w.findChild<QPushButton*>(QStringLiteral("stopLiveButton"));
    auto* stepBack = w.findChild<QToolButton*>(QStringLiteral("stepBackButton"));
    auto* stepForward = w.findChild<QToolButton*>(QStringLiteral("stepForwardButton"));
    auto* slider = w.findChild<QSlider*>(QStringLiteral("positionSlider"));
    auto* label = w.findChild<QLabel*>(QStringLiteral("positionLabel"));
    QWidget* livePage = w.findChild<QWidget*>(QStringLiteral("livePage"));
    QWidget* tracking = w.findChild<QWidget*>(QStringLiteral("trackingPage"));
    auto* table = livePage->findChild<DataTable*>(QStringLiteral("channelsTable"));
    auto* state = livePage->findChild<QLabel*>(QStringLiteral("stateLabel"));
    auto* stream = livePage->findChild<QLabel*>(QStringLiteral("streamValue"));
    check(!play->isVisibleTo(&w) && !slider->isVisibleTo(&w) && !play->isEnabled() && !pause->isEnabled(),
          QStringLiteral("no player before the replay starts"));
    const QString shots = qEnvironmentVariable("TEST_GUI_SHOTS");
    if (!shots.isEmpty()) QDir().mkpath(shots);

    // Where the Live page says the replay is: "at <seconds> s of 20.0 s, ...", written from every snapshot shown
    const auto shownAt = [stream] {
        const QRegularExpressionMatch m = QRegularExpression(QStringLiteral("^at ([0-9.]+) s of 20\\.0 s")).match(stream->text());
        return m.hasMatch() ? m.captured(1).toDouble() : -1.0;
    };
    // The receiver has arrived at the slider's position, with all four channels: the label says no more than the
    // position, and the Live page shows a snapshot from there
    const auto arrived = [&] {
        return !label->text().contains(QLatin1String("to go")) && std::fabs(shownAt() - slider->value() / 1000.0) < 0.06
               && table->rowCount() == 4;
    };

    // ---- playing
    action(w, "actionStartLive")->trigger();
    check(play->isVisibleTo(&w) && pause->isVisibleTo(&w) && stopButton->isVisibleTo(&w) && stepBack->isVisibleTo(&w)
              && stepForward->isVisibleTo(&w) && slider->isVisibleTo(&w) && label->isVisibleTo(&w) && !freeze->isVisibleTo(&w),
          QStringLiteral("a replay shows the player, and no Freeze Pages"));
    check(pause->isEnabled() && !play->isEnabled() && stopButton->text() == QLatin1String("Stop"),
          QStringLiteral("playing: Pause is on, Play is off"));
    check(slider->maximum() == 20000 && slider->value() == 0 && label->text() == QLatin1String("0.0 s of 20.0 s"),
          QStringLiteral("the slider spans the recording: \"%1\"").arg(label->text()));
    check(plotsAre(tracking, true) && table->isEnabled(), QStringLiteral("the plots are locked while it plays, the rest is usable"));
    check(waitFor([&] { return table->rowCount() == 4 && slider->value() > 3000; }, 30000)
              && state->text().startsWith(QLatin1String("Running: 4 GPS")),
          QStringLiteral("it plays: the slider at %1 ms, %2 channels").arg(slider->value()).arg(table->rowCount()));
    if (!shots.isEmpty()) w.grab().save(QDir(shots).filePath(QStringLiteral("player_playing.png")));

    // ---- paused
    pause->click();
    check(play->isEnabled() && !pause->isEnabled() && plotsAre(tracking, false) && table->isEnabled(),
          QStringLiteral("Pause: Play and Pause change places and the plots are unlocked"));
    check(waitFor([&] { return state->text().startsWith(QLatin1String("Paused at")) && arrived(); }, 10000),
          QStringLiteral("the Live page says so: \"%1\"").arg(state->text().section(QLatin1Char(':'), 0, 0)));
    const int held = slider->value();
    QElapsedTimer still;
    still.start();
    waitFor([&] { return still.elapsed() > 600; }, 1000);
    check(slider->value() == held && held > 3000 && held < 20000, QStringLiteral("paused, the position holds at %1 ms").arg(held));
    // A tab chosen while paused is drawn from the paused results
    auto* pages = widget<QTabWidget>(w, "pages");
    auto* iq = tracking->findChild<PlotWidget*>(QStringLiteral("iqPlot"));
    const bool emptyBefore = iq && iq->isEmpty();
    const int liveTab = pages->currentIndex();
    pages->setCurrentWidget(tracking->parentWidget()->parentWidget());
    QCoreApplication::processEvents();
    check(pages->currentIndex() != liveTab && emptyBefore && !iq->isEmpty(), QStringLiteral("a tab chosen while paused shows the paused results"));
    pages->setCurrentIndex(liveTab);
    QCoreApplication::processEvents();
    if (!shots.isEmpty()) w.grab().save(QDir(shots).filePath(QStringLiteral("player_paused.png")));

    // ---- the step buttons, a second at a time
    stepBack->click();
    check(slider->value() == held - 1000 && waitFor(arrived, 10000),
          QStringLiteral("a step back: at %1 s with %2 channels").arg(shownAt(), 0, 'f', 2).arg(table->rowCount()));
    stepBack->click();
    stepBack->click();
    check(slider->value() == held - 3000 && waitFor(arrived, 10000) && play->isEnabled(),
          QStringLiteral("two more: at %1 s, still paused").arg(shownAt(), 0, 'f', 2));
    stepForward->click();
    check(slider->value() == held - 2000 && waitFor(arrived, 10000), QStringLiteral("a step forward: at %1 s").arg(shownAt(), 0, 'f', 2));

    // ---- the slider itself: set as a drag sets it, clicked on its groove, and moved with the keyboard
    slider->setValue(2500);
    check(label->text().startsWith(QLatin1String("2.5 s of 20.0 s")) && waitFor(arrived, 10000),
          QStringLiteral("the slider set to 2.5 s: \"%1\"").arg(label->text()));
    const QPoint click(slider->width() * 3 / 4, slider->height() / 2);
    QMouseEvent press(QEvent::MouseButtonPress, click, slider->mapToGlobal(click), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(slider, &press);
    QMouseEvent release(QEvent::MouseButtonRelease, click, slider->mapToGlobal(click), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(slider, &release);
    check(std::abs(slider->value() - 15000) < 1500 && waitFor(arrived, 20000),
          QStringLiteral("a click three quarters along the slider goes there: %1 ms").arg(slider->value()));
    const int clicked = slider->value();
    const auto key = [slider](int k) {
        QKeyEvent down(QEvent::KeyPress, k, Qt::NoModifier), up(QEvent::KeyRelease, k, Qt::NoModifier);
        QApplication::sendEvent(slider, &down);
        QApplication::sendEvent(slider, &up);
    };
    key(Qt::Key_Left);
    const bool arrow = slider->value() == clicked - 1000;
    key(Qt::Key_PageDown);
    check(arrow && slider->value() == clicked - 11000 && waitFor(arrived, 10000),
          QStringLiteral("the arrow keys move it by 1 s and the page keys by 10 s: %1 ms").arg(slider->value()));

    // ---- playing on, and a move while it plays
    play->click();
    check(!play->isEnabled() && pause->isEnabled() && plotsAre(tracking, true), QStringLiteral("Play: the pages follow again, plots locked"));
    const int from = slider->value();
    check(waitFor([&] { return slider->value() > from + 1500; }, 10000), QStringLiteral("it plays on from there"));
    // A channel chosen while it plays stays chosen, and its plots follow the run
    QWidget* const onView = pages->currentWidget();
    pages->setCurrentWidget(w.findChild<QWidget*>(QStringLiteral("trackingPageArea")));
    auto* channel = tracking->findChild<QComboBox*>(QStringLiteral("channelCombo"));
    auto* cn0 = tracking->findChild<PlotWidget*>(QStringLiteral("cn0Plot"));
    channel->setCurrentIndex(2);
    const int prn = channel->currentData().toInt();
    const qsizetype entries = cn0->seriesCount() ? cn0->series(0).x.size() : 0;
    check(entries > 0 && waitFor([&] { return cn0->seriesCount() && cn0->series(0).x.size() > entries + 1500; }, 10000)
              && channel->currentData().toInt() == prn && channel->currentIndex() == 2,
          QStringLiteral("a channel chosen while it plays stays chosen, and its plots follow: PRN %1").arg(prn));
    pages->setCurrentWidget(onView);
    slider->setValue(1000);
    check(waitFor([&] { return shownAt() > 1.0 && shownAt() < 4.0 && table->rowCount() == 4; }, 10000) && pause->isEnabled()
              && slider->value() < 6000,
          QStringLiteral("moved back to 1 s while playing: it plays on from there, at %1 s").arg(shownAt(), 0, 'f', 2));

    // ---- the end of the recording: paused there, the run still live; Play starts it again
    slider->setValue(19000);
    check(waitFor([&] { return play->isEnabled() && slider->value() == 20000; }, 15000) && !pause->isEnabled()
              && action(w, "actionStop")->isEnabled() && !action(w, "actionStartLive")->isEnabled() && plotsAre(tracking, false)
              && label->text() == QLatin1String("20.0 s of 20.0 s"),
          QStringLiteral("at the end of the recording it pauses, and the run goes on: \"%1\"").arg(label->text()));
    play->click();
    check(waitFor([&] { return shownAt() > 0.3 && shownAt() < 8.0 && slider->value() < 10000; }, 10000) && pause->isEnabled(),
          QStringLiteral("Play at the end starts it again from the beginning: at %1 s").arg(shownAt(), 0, 'f', 2));

    // ---- Stop, and closing
    stopButton->click();
    check(waitFor([&w] { return action(w, "actionStartLive")->isEnabled(); }, 30000), QStringLiteral("Stop stops the run"));
    check(!play->isVisibleTo(&w) && !slider->isVisibleTo(&w) && !play->isEnabled() && !pause->isEnabled() && plotsAre(tracking, false)
              && label->text().isEmpty() && slider->maximum() == 0,
          QStringLiteral("stopping hides the player, empties it and leaves the pages usable"));
    action(w, "actionClose")->trigger();
    compareWithFresh(w, fresh, QStringLiteral("after closing the replay"));
    qs.remove(QStringLiteral("live"));
    qs.remove(QStringLiteral("lastFile"));
}

/// Tests CoreReservation on its own, from the GUI thread.
///
/// Live mode keeps every thread but the GUI's off one processor, so that the window stays responsive. On a single
/// processor nothing may be reserved. Otherwise: reserve() must leave the other threads n - 1 processors and give
/// the calling thread all n; a second reserve() must change nothing; release() must remove both restrictions; and a
/// reservation still held must end when its CoreReservation is destroyed.
/// @note Windows only (CPU Sets); elsewhere it does nothing. Defined outside the anonymous namespace.
void testCoreReservation()
{
#ifdef Q_OS_WIN
    note(QStringLiteral("Keeping a processor for the GUI thread"));
    const int n = QThread::idealThreadCount();
    if (n < 2) {
        CoreReservation r;
        check(!r.reserve() && noCoreReserved(), QStringLiteral("a single processor is not reserved"));
        return;
    }
    {
        CoreReservation r;
        check(noCoreReserved() && r.reserve() && r.isActive(), QStringLiteral("reserved a processor"));
        check(defaultCpuSets() == n - 1, QStringLiteral("other threads keep to %1 of %2 processors").arg(defaultCpuSets()).arg(n));
        check(ownCpuSets() == n, QStringLiteral("the reserving thread may use all %1").arg(ownCpuSets()));
        check(r.reserve() && guiCoreReserved(), QStringLiteral("reserving again changes nothing"));
        r.release();
        check(!r.isActive() && noCoreReserved(), QStringLiteral("releasing gives every thread every processor again"));
        // Reserved again and left to the destructor
        r.reserve();
    }
    check(noCoreReserved(), QStringLiteral("a reservation ends with its owner"));
#endif
}

/// Runs the GUI tests: those without inputs always, the recording tests when a file is given (see the file header).
/// @param argc number of arguments: 1 for the basic tests, 2 with a recording, 4 with the stand-in radio as well
/// @param argv [1] the recording, [2] the stand-in uhd.dll, [3] the int16 I/Q file it streams
/// @return 0 if every check passed, 1 if any failed, 2 if the recording could not be copied
int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    app.setStyle(new ThemeStyle);        // as in main.cpp
    QTemporaryDir temp;
    // Keeps the tests away from the settings of the installed program: INI files in the temporary directory, under
    // an organisation name of their own
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
    QCoreApplication::setOrganizationName(QStringLiteral("SoftGpsReceiverTest"));
    QCoreApplication::setApplicationName(QStringLiteral("test_gui"));

    // TEST_GUI_ONLY names tests to run instead of all of them, e.g. to run the slow ones side by side
    const QStringList only = qEnvironmentVariable("TEST_GUI_ONLY").split(QLatin1Char(','), Qt::SkipEmptyParts);
    const auto run = [&only](const char* name, void (*test)()) {
        if (only.isEmpty() || only.contains(QLatin1String(name))) test();
    };
    run("galileoLabels", testGalileoLabels);
    run("windowFits", testWindowFits);
    run("helpMenu", testHelpMenu);
    run("gnssMenu", testGnssMenu);
    run("popOut", testPopOut);
    run("plotLock", testPlotLock);
    run("liveChoices", testLiveChoices);
    run("plotRedraw", testPlotRedraw);
    run("themes", testThemes);
    run("globe", testGlobe);
    run("positionTime", testPositionTime);
    run("coreReservation", testCoreReservation);
    run("player", testPlayer);

    // The parts done with a recording: together they are "recording"
    const auto part = [&only](const char* name) {
        return only.isEmpty() || only.contains(QLatin1String("recording")) || only.contains(QLatin1String(name));
    };
    if (argc >= 2 && (part("batch") || part("replay") || part("stream"))) {
        // What a window shows before anything was opened, to compare with after each close
        QStringList fresh;
        {
            MainWindow w;
            w.show();
            fresh = fingerprint(w);
        }
        // Closing is tested on a copy, as it moves the file about. Only the first 800 MiB are copied, in blocks of
        // 64 MiB; the copy goes into the temporary directory, beside the settings.
        const QString copy = QDir(temp.path()).filePath(QFileInfo(QString::fromLocal8Bit(argv[1])).fileName());
        QFile in(QString::fromLocal8Bit(argv[1])), out(copy);
        if (!in.open(QIODevice::ReadOnly) || !out.open(QIODevice::WriteOnly)) {
            std::printf("cannot copy %s\n", argv[1]);
            return 2;
        }
        for (qint64 left = 800LL * 1024 * 1024; left > 0;) {
            const QByteArray block = in.read(std::min<qint64>(left, 64 * 1024 * 1024));
            if (block.isEmpty()) break;
            out.write(block);
            left -= block.size();
        }
        out.close();
        // In this order: testNextStart() relies on the empty "lastFile" that closing in testBatch() leaves
        if (part("batch")) {
            testBatch(copy, fresh);
            testNextStart(copy);
        }
        if (part("replay")) testReplay(copy, fresh);
        // The stream test needs both the stand-in driver and a file for it
        if (argc >= 4 && part("stream")) testStream(QString::fromLocal8Bit(argv[2]), QString::fromLocal8Bit(argv[3]), fresh);
    }

    std::printf("\n%d failure(s)\n", failures);
    return failures ? 1 : 0;
}
