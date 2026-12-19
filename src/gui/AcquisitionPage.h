/// @file AcquisitionPage.h
/// @brief The Acquisition tab: results of the satellite search and its correlation surface for one satellite.
///
/// AcquisitionPage shows gnss::AcquisitionOutput (Receiver::acq): bar charts of the detection metric and the C/N0
/// estimate of every satellite searched, a table of all the results and the search parameters, and for one selected
/// satellite its correlation surface over code phase and Doppler, the slices through the peak and the fine frequency
/// search. It is refreshed when the acquisition stage completes, and from each live snapshot while it is the visible
/// page. GUI thread only.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class AcquisitionPage; }
QT_END_NAMESPACE

namespace gui {

/// Results of the acquisition stage (gnss::Acquisition) with the search diagnostics of one satellite.
///
/// Layout (AcquisitionPage.ui): at the top the metric and C/N0 bar charts (metricPlot, cn0Plot, one bar per satellite
/// at its satAxis() position) beside the results table; below, a check box for the code-phase axis unit, the surface
/// heat map (surfacePlot), the code-phase and Doppler slices (codeSlicePlot, dopplerSlicePlot), the fine frequency
/// spectrum (finePlot) and the search parameters table (paramsTable). Clicking a bar or a table row selects a
/// satellite.
class AcquisitionPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the table columns and connects the bar charts, the results table and the check box.
    /// @param parent Owning widget (MainWindow's tab), or nullptr.
    explicit AcquisitionPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~AcquisitionPage() override;
    /// Clears everything, then, once acquisition results are readable, redraws the bar charts and both tables and
    /// shows the selected satellite again (or, if none was selected yet, the one with the highest metric).
    void refresh() override;
    /// Returns the stage whose results the page shows.
    /// @return Receiver::StageAcquired: MainWindow refreshes the page when acquisition completes.
    int stage() const override { return gnss::Receiver::StageAcquired; }

public slots:
    /// Shows the diagnostics of a satellite and selects its row in the results table. Called by
    /// MainWindow::selectPrnEverywhere() and by a click on a bar.
    /// @param prn Satellite id (GPS PRN, 100 + SVID for Galileo); ids that were not searched are ignored.
    void selectPrn(int prn);

private:
    /// Draws the correlation surface, the code-phase and Doppler slices through its peak and the fine frequency
    /// spectrum of one satellite, and remembers it as the selected one. Does nothing if the satellite was not searched
    /// or has no surface (GLONASS results carry none).
    /// @param prn Satellite id of an AcqResult in Receiver::acq.
    void showPrn(int prn);
    Ui::AcquisitionPage* ui;   ///< Widgets of the Designer form, owned (deleted in the destructor).
    int prn_ = 0;              ///< Satellite whose diagnostics are shown; 0 until one has been shown.
};

} // namespace gui
