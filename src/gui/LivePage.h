/// @file LivePage.h
/// @brief The Live tab: controls and dashboard of the real-time receiver (gnss::LiveEngine).
///
/// LivePage starts and stops a live run (through MainWindow) and shows what the running receiver is doing: the radio
/// and the stream (gnss::LiveStatus), one row per channel (gnss::LiveChannelStatus), bar and history plots of the
/// signal strength, and the newest position fix with a sky plot, a horizontal scatter and a height plot. The status and
/// channels arrive with every snapshot through setStatus(); the position comes from the Receiver once MainWindow has
/// applied the snapshot to it. GUI thread only.

#pragma once

#include "GuiUtil.h"
#include "core/LiveEngine.h"

#include <QMap>
#include <QVector>

QT_BEGIN_NAMESPACE
namespace Ui { class LivePage; }
QT_END_NAMESPACE

namespace gui {

/// Dashboard of the running receiver: the radio, the channels and the current position.
///
/// Layout (LivePage.ui): a row of buttons (Start live, Stop, Live settings...) with a state line, then a splitter with
/// the "Position" and "Radio and stream" groups on the left and, on the right, the channel table above five plots:
/// cn0Plot (C/N0 now, per satellite), skyPlot (satellites in the newest fix), historyPlot (C/N0 over stream time),
/// scatterPlot (east/north of the fixes) and heightPlot (height and satellites used over GPS time).
/// MainWindow calls setStatus() for every snapshot and refresh() when it redraws the pages (during a live run only the
/// visible page, and not while the pages are frozen).
class LivePage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the table columns and plot axes and connects the buttons and the channel table.
    /// @param parent Owning widget (MainWindow's tab), or nullptr.
    explicit LivePage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~LivePage() override;
    /// Redraws the plots from the latest setStatus() data (C/N0 bars, C/N0 history) and the position part from the
    /// Receiver's position solution (see updatePosition()).
    void refresh() override;
    /// Returns the stage whose results the page shows.
    /// @return 0: the page follows the live snapshots, not a batch stage.
    int stage() const override { return 0; }

    /// Clears the plots, tables and labels (PageBase) and forgets the C/N0 history and the last status. MainWindow
    /// calls it at the start of every live run and when a recording is closed.
    void clearContents() override;
    /// Enables Start and Live settings while stopped, Stop while running.
    /// @param running True while a live run is going on.
    void setRunning(bool running);
    /// Shows a message in the state line next to the buttons ("Starting...", "Stopped: <reason>").
    /// @param text Message to show.
    void setMessage(const QString& text);
    /// Takes the status of a new snapshot: appends each channel's C/N0 to the history, writes the state line and,
    /// unless frozen, the "Radio and stream" labels and the channel table (columns up to "Orbit"; refresh() adds
    /// elevation, azimuth and use in the fix).
    /// When 'frozen' only the state line and the signal history follow the stream; the rest of the page holds still.
    /// The history plot itself is redrawn by the next refresh(). For a replayed recording the state line says when
    /// it is paused, the stream label gives its position in the recording, and when the replay was moved back the
    /// history from the new position on is dropped, as that signal is played again.
    /// @param status  Receiver-wide status of the snapshot (stream, level, losses, lag, searches, recording, TTFF).
    /// @param channels One entry per tracking channel, in channel order.
    /// @param frozen  True while the user has frozen the pages (Freeze Pages button) during a run.
    void setStatus(const gnss::LiveStatus& status, const std::vector<gnss::LiveChannelStatus>& channels, bool frozen = false);
    /// Start, Stop and Live settings stay usable; only the dashboard below them is switched off.
    /// @param on False while a live run updates the pages and they are not frozen.
    void setInteractive(bool on) override;

signals:
    /// Emitted in the GUI thread when the user clicks "Start live"; MainWindow::startLive() starts the LiveEngine.
    void startRequested();
    /// Emitted in the GUI thread when the user clicks "Stop"; MainWindow::stopLive() stops the LiveEngine.
    void stopRequested();
    /// Emitted in the GUI thread when the user clicks "Live settings..."; MainWindow opens the settings dialog.
    void settingsRequested();
    /// Emitted in the GUI thread when the user double-clicks a channel row. MainWindow connects it to
    /// selectPrnEverywhere(), which selects that satellite on the other pages and switches to its tab.
    /// @param prn Satellite id of the row (GPS PRN, 100 + SVID for Galileo, 200 + channel + 8 for GLONASS).
    void prnSelected(int prn);

private:
    /// Fills the "Position" group, the elevation/azimuth/used columns of the channel table, the sky plot, the scatter
    /// and the height plot from the newest valid fix in the Receiver's PvtOutput (readable from StageSolved on).
    void updatePosition();

    Ui::LivePage* ui;                          ///< Widgets of the Designer form, owned (deleted in the destructor).
    gnss::LiveStatus status_;                  ///< Status of the last snapshot shown (not updated while frozen).
    std::vector<gnss::LiveChannelStatus> channels_;   ///< Channels of the last snapshot shown, for the C/N0 bars.
    /// C/N0 per satellite: key satellite id, points (stream time in s the channel had tracked to, C/N0 in dB-Hz),
    /// one per snapshot, in order of time, at most kMaxHistory (3600) per satellite. Kept for the whole run, also
    /// while frozen; cut back when a replay is moved back.
    QMap<int, QVector<QPointF>> history_;
};

} // namespace gui
