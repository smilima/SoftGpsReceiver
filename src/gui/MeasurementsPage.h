/// @file MeasurementsPage.h
/// @brief "Measurements" tab: pseudoranges, their corrections and Doppler, per satellite and epoch.
///
/// The page shows the observations that went into the position solution: for a selected epoch a table with every
/// satellite's raw pseudorange, each correction applied to it, the post-fit residual and the Doppler and range-rate
/// values; and over the whole run plots of the raw pseudorange change, the residuals, code minus carrier, measured
/// against predicted Doppler, the tropospheric delay and the satellite clock correction.
///
/// The layout is the Qt Designer form MeasurementsPage.ui. MainWindow creates the page through its own form and
/// refreshes it in the GUI thread when the position stage completes, or on every live snapshot while it is visible.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class MeasurementsPage; }
QT_END_NAMESPACE

namespace gui {

/// Inspection page for the pseudorange and Doppler measurements of the position solution.
///
/// Reads gnss::Receiver::pvt: the fixes (gnss::NavSolution) with their gnss::SatObservation entries, plus the Doppler
/// sign and the common front-end frequency offset found by the solver.
///
/// Widgets (MeasurementsPage.ui):
/// - epochSlider / epochSpin: the selected fix, an index into PvtOutput::sols; epochInfoLabel shows its receiver
///   sample, receiver clock time, GPS time, clock bias (m and us), satellites used and residual RMS, or why the fix
///   is invalid.
/// - obsTable: one row per satellite observation at that fix. Columns: PRN, channel, status ("used" or why not),
///   C/N0 (dB-Hz), elevation and azimuth (deg), satellite transmit time t_tx (s of week), raw pseudorange (m), the
///   satellite clock correction c*dt_sv (m) with its relativistic and -T_GD parts, ionospheric, tropospheric and
///   earth-rotation terms (m), corrected pseudorange, geometric range, post-fit residual (m; red beyond 10 m) and
///   weight, carrier NCO frequency (Hz), measured Doppler less the common offset (Hz), predicted Doppler (Hz),
///   pseudorange rate, predicted range rate and rate residual (m/s), accumulated Doppler (carrier cycles
///   relative to the IF).
/// - prPlot: raw pseudorange change since the satellite's first epoch (m) against GPS time of week (s).
/// - residualPlot: post-fit pseudorange residuals (m); gaps where the satellite was not used.
/// - cmcPlot: code minus carrier (m), relative to the first epoch, with the mean over all satellites at each epoch
///   removed, which takes out what all satellites share, such as the receiver clock.
/// - dopplerPlot: measured Doppler with the common front-end offset removed (lines) and the Doppler predicted from
///   the orbits and the velocity solution (points), in Hz.
/// - tropoPlot: tropospheric delay (m, Saastamoinen model).
/// - clockPlot: satellite clock correction c*dt_sv (km).
///
/// Every plot has one series per satellite, coloured by prnColor(). While a live run updates the page the
/// epoch can still be chosen; only the views of the plots are locked (PageBase::setPlotsLocked()).
class MeasurementsPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the observation table's columns and connects the epoch selector.
    /// @param parent parent widget; the page is created by MainWindow's Designer form.
    explicit MeasurementsPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~MeasurementsPage() override;
    /// Clears the page and, once the position stage is readable and has fixes, sets the epoch range, draws the
    /// plots and shows the selected epoch.
    ///
    /// In live mode an epoch selector left at the newest fix follows the new fixes and any other keeps its fix (see
    /// setEpochs()).
    void refresh() override;
    /// Returns Receiver::StageSolved: the page shows the position solution's results.
    int stage() const override { return gnss::Receiver::StageSolved; }

private slots:
    /// Fills epochInfoLabel and obsTable for the fix selected by the epoch spin box.
    ///
    /// Triggered when the epoch spin box (or the slider linked to it) changes, and called by refresh().
    void showEpoch();

private:
    /// Draws the six time plots from the available observations of all valid fixes.
    void fillPlots();
    Ui::MeasurementsPage* ui;    ///< Widgets of the Designer form; owned, deleted in the destructor.
};

} // namespace gui
