/// @file main.cpp
/// @brief Entry point of the GUI program SoftGpsReceiver.
///
/// main() creates the QApplication, gives the program the name under which QSettings keeps its settings, sets the
/// style (gui::ThemeStyle, based on Fusion) and the window icon, reads the command line and shows gui::MainWindow. Everything after that (opening
/// a recording, running the batch stages on a worker thread, live mode, saving the settings on exit) is driven by
/// MainWindow from the Qt event loop. The program without a GUI, gnss_cli, has its own main() in src/cli/.

#include "gui/MainWindow.h"
#include "gui/ThemeStyle.h"

#include <QApplication>
#include <QIcon>

/// Starts the GUI program: parses the command line, shows the main window and runs the Qt event loop.
///
/// Usage:
/// @code{.unparsed}
///   SoftGpsReceiver [recording.bin]
///   SoftGpsReceiver recording.bin --screenshots <dir>   (process, save PNGs of every page, exit)
///   SoftGpsReceiver recording.bin --screenshots <dir> --live <seconds>   (the same during a real-time replay)
///   SoftGpsReceiver --screenshots <dir> --live <seconds> --usrp          (the same with the radio)
///   (each with --dark for pictures of the dark theme)
/// @endcode
///
/// - `recording.bin`: any argument that does not start with `--` names the recording to open (the last such argument
///   wins). Without one, MainWindow::openInitialFile() reopens the last recording opened or looks for one near the
///   program.
/// - `--screenshots <dir>`: runs all four stages on the recording (MainWindow::captureScreenshots()), saves a PNG of
///   every page and sub-tab into `dir` and exits without entering the event loop. The window is 1700 x 1050 pixels
///   and the font Segoe UI 9 pt, so that the pictures do not depend on the desktop's settings.
/// - `--dark`: takes the pictures in the dark theme; without it they are light, whatever View > Theme was set to.
/// - `--live <seconds>`: with `--screenshots`, runs live mode (a real-time replay of the recording) for that many
///   seconds instead of the batch stages, and captures the pages while it keeps running. A value that is not a
///   number counts as 0, which means the batch stages.
/// - `--usrp`: with `--screenshots` and `--live`, takes the live samples from the USRP radio (Settings > Live) instead
///   of a replay; no recording is opened.
///
/// Without `--screenshots`, `--live` and `--usrp` have no effect. Other arguments starting with `--`, and an option
/// given without its value, are ignored.
///
/// @param argc Number of command-line arguments, as passed to QApplication.
/// @param argv The command-line arguments, as passed to QApplication.
/// @return 0 after a screenshot run; otherwise the exit code of the event loop (QApplication::exec()).
int main(int argc, char* argv[])
{
    QApplication app(argc, argv);
    // QSettings (settings, window layout, last file) is stored under the organisation and application names
    QCoreApplication::setOrganizationName(QStringLiteral("SoftGpsReceiver"));
    QCoreApplication::setApplicationName(QStringLiteral("SoftGpsReceiver"));
    QCoreApplication::setApplicationVersion(QStringLiteral("1.0"));
    // It draws the same on every platform; the icon comes from the Qt resource file
    app.setStyle(new gui::ThemeStyle);
    app.setWindowIcon(QIcon(QStringLiteral(":/resources/SoftGpsReceiver.ico")));

    // Command line (see the usage above). Argument 0 is the program itself.
    QString file, shots;
    int liveSeconds = 0;
    bool usrp = false, dark = false;
    const QStringList args = app.arguments();
    for (int i = 1; i < args.size(); ++i) {
        if (args[i] == QLatin1String("--screenshots") && i + 1 < args.size()) shots = args[++i];
        else if (args[i] == QLatin1String("--live") && i + 1 < args.size()) liveSeconds = args[++i].toInt();
        else if (args[i] == QLatin1String("--usrp")) usrp = true;
        else if (args[i] == QLatin1String("--dark")) dark = true;
        else if (!args[i].startsWith(QLatin1String("--"))) file = args[i];
    }

    // Deterministic font for offscreen rendering (screenshot runs only)
    if (!shots.isEmpty()) app.setFont(QFont(QStringLiteral("Segoe UI"), 9));

    // The constructor restores the saved settings and window layout
    gui::MainWindow w;
    if (!shots.isEmpty()) {
        // Screenshot run: a fixed window size, the recording (none for the radio), then process and capture. The
        // capture waits for the run in event loops of its own, so the program ends without app.exec().
        w.chooseTheme(dark ? gui::Theme::Choice::Dark : gui::Theme::Choice::Light);
        w.resize(1700, 1050);
        w.show();
        if (!usrp) w.openInitialFile(file);
        w.captureScreenshots(shots, liveSeconds, usrp);
        return 0;
    }
    // Interactive run: show the window, open a recording if one can be found, then hand over to the event loop
    w.show();
    w.openInitialFile(file);
    return app.exec();
}
