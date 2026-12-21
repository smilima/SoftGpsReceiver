/// @file GlobePage.h
/// @brief "Globe" tab: the position fix and the satellites on a globe of the earth, to scale.
///
/// The page shows one fix of the position solution in three dimensions: the receiver on the earth, every tracked
/// satellite where it was in space, its orbit and the line of sight to it, and the GPS satellites the almanac
/// places elsewhere. The globe can be turned and zoomed with the mouse.
///
/// The layout is the Qt Designer form GlobePage.ui. MainWindow creates the page through its own form and refreshes
/// it in the GUI thread when the position stage completes, or on every live snapshot while it is visible.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class GlobePage; }
QT_END_NAMESPACE

namespace gui {

/// Presentation page for the geometry of a fix in space.
///
/// Reads gnss::Receiver::pvt (the fixes, each with its gnss::SatObservation entries) and gnss::Receiver::gnav (the
/// GPS almanac, for satellites not tracked). Only observations with a computed geometry (geomRange > 0) are drawn.
///
/// Widgets (GlobePage.ui):
/// - epochSlider / epochSpin: the selected fix, an index into PvtOutput::sols; epochInfoLabel shows its GPS time,
///   the satellites used and the receiver's position.
/// - orbitsCheck, sightCheck, predictedCheck: draw the orbits, the lines of sight and the satellites predicted from
///   the almanac. They follow the globe's right-click menu, which switches the same things.
/// - centreButton: turns the globe so that the receiver is at its centre.
/// - globe (GlobeWidget): the receiver at the fix's latitude and longitude; each satellite observed at the fix at its
///   ECEF position at the reception time, coloured when used in the fix and grey otherwise, with its orbit (the
///   circle in the plane of its position and its velocity in space) and, above the horizon, the line of sight; and
///   hollow, the GPS satellites with a valid almanac that are not tracked, wherever they are. Clicking a satellite
///   marks it, and clicking it again unmarks it.
///
/// While a live run updates the page, only the epoch selector is switched off (setInteractive()): the globe can be
/// turned and zoomed meanwhile, and the view stays as the fixes come in.
class GlobePage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form and connects the epoch selector, the check boxes, the button and the globe.
    /// @param parent parent widget; the page is created by MainWindow's Designer form.
    explicit GlobePage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~GlobePage() override;
    /// Sets the epoch range and shows the selected fix, or empties the globe (keeping its view) when the position
    /// stage is not readable or has no fixes.
    ///
    /// In live mode an epoch selector left at the newest fix follows the new fixes (see setEpochRange()).
    void refresh() override;
    /// Returns Receiver::StageSolved: the page shows the position solution's results.
    int stage() const override { return gnss::Receiver::StageSolved; }
    /// Clears the page as PageBase does, then empties the globe and puts its view back to the start, so the next
    /// receiver is turned to the centre.
    void clearContents() override;
    /// Switches only the epoch selector on or off; the globe and its options stay usable during a live run.
    /// @param on true to let the user choose the epoch.
    void setInteractive(bool on) override;

public slots:
    /// Marks a satellite on the globe; 0 for none.
    ///
    /// Called by MainWindow::selectPrnEverywhere, and by a click on a satellite of the globe.
    /// @param prn satellite id: the GPS PRN, 100 + SVID for Galileo, 200 + frequency channel + 8 for GLONASS.
    void selectPrn(int prn);

private slots:
    /// Shows the selected fix: the info label, the receiver and the satellites.
    ///
    /// Triggered when the epoch spin box (or the slider linked to it) changes, and called by refresh().
    void showEpoch();

private:
    /// Returns the fix selected by the epoch spin box, or nullptr when the position stage is not readable, the
    /// index is out of range or the fix is not valid.
    const gnss::NavSolution* currentSolution() const;
    Ui::GlobePage* ui;    ///< Widgets of the Designer form; owned, deleted in the destructor.
};

} // namespace gui
