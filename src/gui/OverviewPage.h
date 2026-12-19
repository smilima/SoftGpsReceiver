/// @file OverviewPage.h
/// @brief The Overview tab: the recording, the progress of the pipeline, every satellite and the position.
///
/// OverviewPage is the first tab of MainWindow. It sums up in one place what the other pages show in detail: the
/// recording or live stream (format, sampling and intermediate frequency), the state of the four processing stages,
/// one row per acquired satellite with its acquisition, tracking, navigation-message and position-fix results, and
/// the mean position with its statistics. Double-clicking a satellite asks MainWindow to show that satellite on every
/// page. All of it is read from the gnss::Receiver in the GUI thread.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class OverviewPage; }
QT_END_NAMESPACE

namespace gui {

/// Summary page of the receiver: recording, pipeline stages, satellites and position solution.
///
/// The layout comes from OverviewPage.ui: a scroll area with four group boxes, "Recording" (labels ending in "Value"),
/// "Processing pipeline" (pipelineTable), "Satellites" (satellitesTable) and "Position solution" (labels and the
/// OpenStreetMap button). MainWindow creates it from MainWindow.ui, attaches the receiver with setReceiver() and calls
/// refresh() whenever any stage completes, when a run ends and when a file is opened or closed. Lives in the GUI
/// thread only.
class OverviewPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the table columns and connects the satellite table and the map button.
    /// @param parent Owning widget (MainWindow's tab), or nullptr.
    explicit OverviewPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~OverviewPage() override;
    /// Redraws every group from the receiver: the recording parameters, the status of each stage up to
    /// readableStage(), the satellite table and, once the position is solved, the position statistics.
    void refresh() override;
    /// Returns the stage whose results the page shows.
    /// @return 0: the page is not tied to one stage. MainWindow refreshes it explicitly after every stage.
    int stage() const override { return 0; }

signals:
    /// Emitted in the GUI thread when the user double-clicks a row of the satellite table. MainWindow connects it to
    /// selectPrnEverywhere(), which selects that satellite on the other pages and switches to the Tracking tab.
    /// @param prn Satellite id of the row: the PRN for GPS, 100 + SVID for Galileo, 200 + channel + 8 for GLONASS.
    void prnSelected(int prn);

private:
    /// Writes the same text into every label of the "Position solution" group.
    /// @param text "-" when nothing is solved yet, or the solver's error message.
    void clearPosition(const QString& text);
    Ui::OverviewPage* ui;   ///< Widgets of the Designer form, owned (deleted in the destructor).
};

} // namespace gui
