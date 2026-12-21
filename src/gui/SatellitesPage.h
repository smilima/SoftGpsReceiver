/// @file SatellitesPage.h
/// @brief "Satellites" tab: sky plot, elevation and ground tracks, satellite states and the orbit computation.
///
/// The page shows where the satellites were, as computed by the position solution: a sky plot of the selected
/// epoch with the tracks over the whole run and the satellites predicted from the almanac, the elevation of every
/// satellite against time, the sub-satellite points on a longitude/latitude map, a table of each satellite's
/// position, velocity, clock and signal travel at the selected epoch, and the step-by-step orbit computation of one
/// satellite (IS-GPS-200 Table 20-IV).
///
/// The layout is the Qt Designer form SatellitesPage.ui. MainWindow creates the page through its own form and
/// refreshes it in the GUI thread when the position stage completes, or on every live snapshot while it is visible.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class SatellitesPage; }
QT_END_NAMESPACE

namespace gui {

/// Inspection page for satellite geometry and orbit computation.
///
/// Reads gnss::Receiver::pvt (gnss::PvtOutput: the fixes with their gnss::SatObservation entries, the usable
/// channels and the mean position), gnss::Receiver::nav (the ephemeris of the satellite whose orbit is worked
/// through), gnss::Receiver::gnav (the GPS almanac, for satellites not tracked) and the elevation mask from
/// gnss::Receiver::settings. Only observations with a computed geometry (geomRange > 0) are drawn or listed.
///
/// Widgets (SatellitesPage.ui):
/// - epochSlider / epochSpin: the selected fix, an index into PvtOutput::sols; epochInfoLabel shows its GPS time.
/// - prnCombo: the satellite whose orbit computation keplerTable shows (usable channels only).
/// - skyPlot: azimuth/elevation of the satellites at the selected fix (filled: tracked, coloured when used in the
///   fix, grey otherwise; hollow: GPS satellites above the horizon predicted from the almanac but not tracked) and
///   their tracks over all fixes. Clicking a satellite selects it.
/// - elevationPlot: elevation (deg) against GPS time of week (s), one line per satellite, with the elevation mask.
/// - groundPlot: sub-satellite points (latitude against longitude, deg) over all fixes, each labelled at its last
///   point, the receiver's mean position as a black dot, and grid lines every 30 deg of latitude.
/// - stateTable: one row per satellite at the selected fix: ECEF position at transmission (km) and its norm, ECEF
///   velocity (m/s) and its norm, elevation and azimuth (deg), geometric range (km), predicted range rate (m/s),
///   total clock correction (us), its relativistic part (ns), T_GD (ns), clock drift (ns/s), clock-corrected
///   transmit time (s of week), travel time (ms) and the earth-rotation (Sagnac) range term (m). Clicking a row
///   selects that satellite.
/// - keplerTable: Symbol, Computation, Value, Units of every step from the satellite time of transmission through
///   the Keplerian orbit to the ECEF position rotated to the reception epoch.
///
/// While a live run updates the page the epoch and the satellite can still be chosen; only the views of the plots are
/// locked (PageBase::setPlotsLocked()).
class SatellitesPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the table columns and connects the epoch selector, the satellite selector, the sky
    /// plot and the state table.
    /// @param parent parent widget; the page is created by MainWindow's Designer form.
    explicit SatellitesPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~SatellitesPage() override;
    /// Clears the page and, once the position stage is readable and has fixes, refills the satellite selector,
    /// sets the epoch range, draws the elevation and ground plots and shows the selected epoch.
    ///
    /// In live mode an epoch selector left at the newest fix follows the new fixes and any other keeps its fix (see setEpochs()).
    void refresh() override;
    /// Returns Receiver::StageSolved: the page shows the position solution's results.
    int stage() const override { return gnss::Receiver::StageSolved; }

public slots:
    /// Selects the satellite whose orbit computation is shown.
    ///
    /// Triggered by a click on the sky plot or on a row of the state table, and called by
    /// MainWindow::selectPrnEverywhere. Does nothing when the satellite is not in the selector (not usable for the
    /// position solution).
    /// @param prn satellite id: the GPS PRN, 100 + SVID for Galileo, 200 + frequency channel + 8 for GLONASS.
    void selectPrn(int prn);

private slots:
    /// Shows the selected epoch: the info label, the sky plot, the state table and then the orbit computation.
    ///
    /// Triggered when the epoch spin box (or the slider linked to it) changes, and called by refresh().
    void showEpoch();
    /// Fills keplerTable with the orbit computation of the selected satellite at the selected epoch.
    ///
    /// Triggered by a change of the satellite selector and called by showEpoch(). Leaves the table empty when the
    /// epoch is invalid, the satellite has no observation at that epoch or its ephemeris is incomplete.
    /// @note The steps are those of the Keplerian broadcast ephemeris (GPS, Galileo). A GLONASS satellite passes the
    /// completeness check, because its decoder sets the subframe flags, but its orbit is a state vector
    /// (NavChannel::glo) that this table does not use, so the steps shown for it are not meaningful.
    void showKepler();

private:
    /// Draws elevationPlot and groundPlot from all valid fixes.
    void fillTimePlots();
    /// Returns the fix selected by the epoch spin box, or nullptr when the position stage is not readable, the
    /// index is out of range or the fix is not valid.
    const gnss::NavSolution* currentSolution() const;
    Ui::SatellitesPage* ui;    ///< Widgets of the Designer form; owned, deleted in the destructor.
};

} // namespace gui
