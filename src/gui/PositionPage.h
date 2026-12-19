/// @file PositionPage.h
/// @brief "Position" tab: the position solution, its statistics, every fix and the least-squares detail.
///
/// The page presents the result of the position, velocity and time stage: a summary of the mean position and its
/// statistics with plots over the run, a table of every fix, and for a selected fix the Gauss-Newton iterations, the
/// design matrix, the cofactor matrix and the convergence. It also exports the fixes to CSV or KML and opens the mean
/// position on OpenStreetMap.
///
/// The layout is the Qt Designer form PositionPage.ui, a QTabWidget with three inner tabs. MainWindow creates the
/// page through its own form, connects its File menu export actions to exportCsv() and exportKml(), and refreshes
/// the page in the GUI thread when the position stage completes, or on every live snapshot while it is visible.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class PositionPage; }
QT_END_NAMESPACE

namespace gui {

/// Presentation page for the position solution.
///
/// Reads gnss::Receiver::pvt (gnss::PvtOutput: the fixes with their least-squares iterations and observations, and
/// the statistics over all valid fixes) and the nominal IF from gnss::Receiver::settings. Inner tabs (PositionPage.ui):
///
/// - "Summary & plots": the summary form (mean latitude, longitude and ellipsoidal height, ECEF, UTM, standard
///   deviations E/N/U, CEP50/2DRMS/SEP50, mean satellites/PDOP/HDOP, mean velocity, clock bias drift and the
///   Galileo-GPS bias, Doppler clock drift, effective IF, Doppler sign, GPS week and time), the buttons
///   "Show on OpenStreetMap", "Export solutions to CSV..." and "Export track to KML...", and the plots
///   horizontalPlot (fixes East/North about the mean position, m, with the CEP50 and 2DRMS circles), enuPlot
///   (E/N/U offsets from the mean, m, against GPS time of week, s), biasPlot (receiver clock bias, m, with its
///   fitted slope), driftPlot (receiver clock drift from Doppler, m/s), dopPlot (GDOP, PDOP, HDOP, VDOP, TDOP),
///   satsPlot (satellites used and residual RMS, m) and velocityPlot (vE, vN, vU, m/s).
/// - "Solutions": solutionsTable, one row per fix: index, validity (or why it failed), GPS time and receiver clock
///   (s), satellites, latitude/longitude (deg) and height (m), ECEF X/Y/Z (m), E/N/U from the mean (m), clock bias
///   (m) and drift (m/s), the five DOPs, vE/vN/vU (m/s), residual RMS (m) and number of iterations. Double-clicking
///   a row opens that fix on the least-squares tab.
/// - "Least-squares detail": an epoch selector; iterTable with each Gauss-Newton iteration (satellites, position
///   and bias, their corrections, the step length |dx|, the pre-fit residual RMS and the position as latitude,
///   longitude, height); designTable with the rows of the design matrix H at the final position (unit vector
///   components, clock and Galileo bias columns), the residual, weight and elevation of each satellite used;
///   cofactorTable with Q in the local E/N/U/clock frame; convergencePlot with log10 |dx| per iteration and the
///   0.1 mm convergence threshold.
///
/// The base class setInteractive() disables the page while a live run updates it.
class PositionPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, makes the summary values wrap and selectable, sets the table columns and connects the
    /// epoch selector, the buttons and the double-click on the solutions table.
    /// @param parent parent widget; the page is created by MainWindow's Designer form.
    explicit PositionPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~PositionPage() override;
    /// Clears the page, fills the summary and, once the position stage is readable with at least one valid fix,
    /// draws the plots, fills the solutions table and shows the selected epoch.
    ///
    /// The map and export buttons are enabled only while there is a valid fix. In live mode an epoch selector left
    /// at the newest fix follows the new fixes (see setEpochRange()).
    void refresh() override;
    /// Returns Receiver::StageSolved: the page shows the position solution's results.
    int stage() const override { return gnss::Receiver::StageSolved; }

public slots:
    /// Asks for a file name and writes the solutions table to it as CSV (all rows, as shown).
    ///
    /// Triggered by the "Export solutions to CSV..." button and by MainWindow's File menu action. Does nothing
    /// before the position stage is readable or when the dialog is cancelled; a file that cannot be opened is
    /// reported in a message box.
    void exportCsv();
    /// Asks for a file name and writes the mean position and every valid fix to it as a KML document.
    ///
    /// Each fix becomes a placemark named by its index, with its GPS time of week and PDOP as the description and
    /// longitude, latitude (deg) and ellipsoidal height (m) as coordinates. Triggered by the "Export track to
    /// KML..." button and by MainWindow's File menu action. Does nothing before the position stage is readable or
    /// when the dialog is cancelled; a file that cannot be opened is reported in a message box.
    void exportKml();

private slots:
    /// Fills the least-squares tab for the fix selected by the epoch spin box.
    ///
    /// Triggered when the epoch spin box (or the slider linked to it) changes, by a double-click on the solutions
    /// table, and called by refresh(). The iterations and the convergence plot are shown for any fix; the design and
    /// cofactor matrices only for a valid one.
    void showEpoch();

private:
    /// Fills the summary form from the statistics in Receiver::pvt, or shows the solver's error (or "-") in every
    /// value when there is no valid fix.
    void fillSummary();
    /// Draws the seven plots of the summary tab from the valid fixes.
    void fillPlots();
    /// Fills the solutions table with every fix, valid or not; the row key is the fix's index in PvtOutput::sols.
    void fillSolutions();
    Ui::PositionPage* ui;    ///< Widgets of the Designer form; owned, deleted in the destructor.
};

} // namespace gui
