/// @file EphemerisPage.h
/// @brief "Ephemeris" tab: broadcast ephemerides, almanac, health and system parameters.
///
/// The page shows the navigation data assembled from all channels by the decode stage: every channel's broadcast
/// ephemeris and clock parameters side by side, the GPS almanac, the GPS satellite health from all its sources, the
/// ionospheric and UTC parameters (GPS subframe 4 page 18 and the Galileo I/NAV equivalents), the special message,
/// the Navigation Message Correction Table and a log of every subframe 4/5 page received.
///
/// The layout is the Qt Designer form EphemerisPage.ui, a QTabWidget with four inner tabs. MainWindow creates the
/// page through its own form and refreshes it in the GUI thread when the decode stage completes, or on every live
/// snapshot while it is visible.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class EphemerisPage; }
QT_END_NAMESPACE

namespace gui {

/// Inspection page for the decoded ephemerides and the system-wide navigation data.
///
/// Reads gnss::Receiver::nav (each channel's gnss::Ephemeris, and which PRNs are tracked) and gnss::Receiver::gnav
/// (gnss::GlobalNavData: almanac, health, ionospheric/UTC parameters, special message, NMCT, page log and the
/// gnss::GalileoGlobal parameters). Inner tabs and their tables (EphemerisPage.ui):
///
/// - "Ephemeris (subframes 1-3)", ephTable: one row per parameter (Parameter, Units) and one column per channel with
///   any ephemeris subframe received. Clock and orbit parameters are shown in ICD or SI units, angles in degrees,
///   plus derived values (semi-major axis, perigee and apogee altitude, mean motion, orbital period). For Galileo the
///   same rows hold the I/NAV equivalents (SISA index, BGD(E1,E5b), IODnav). A GLONASS channel also gets a column,
///   as its decoder marks the ephemeris complete, but its state-vector ephemeris (NavChannel::glo) is not shown
///   here, so its Keplerian rows read zero.
/// - "Almanac", almTable: one row per GPS satellite with a valid almanac entry (subframe 5 pages 1-24, subframe 4
///   pages 2-5 and 7-10), with its source, health and orbit elements; angles in degrees, A in km, a_f0 in us,
///   a_f1 in ns/s.
/// - "Health & configuration", healthTable: one row per GPS PRN 1..32 with the 6-bit ephemeris health
///   (subframe 1), the 8-bit almanac health, the 6-bit page-25 health and the 4-bit A-S/configuration code, each with
///   its meaning; green for healthy, red otherwise.
/// - "Iono / UTC & other pages": ionoTable (Parameter, Value, Units, Comment) with the Klobuchar alpha/beta terms,
///   the GPS-UTC parameters and the Galileo NeQuick, GST-UTC and GST-GPS parameters; messageLabel with the special
///   message of subframe 4 page 17; nmctTable with the NMCT of subframe 4 page 13 (AI and ERD1..ERD30 in metres);
///   pagesTable with every subframe 4/5 page received (transmitting PRN, subframe, page, SV ID, TOW, parity, content).
///
/// The tables are read-only; the user can sort most of them by a column and copy or export them (DataTable). The
/// base class setInteractive() disables the page while a live run updates it.
class EphemerisPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form and sets the columns of every table except ephTable, whose columns follow the channels.
    /// @param parent parent widget; the page is created by MainWindow's Designer form.
    explicit EphemerisPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~EphemerisPage() override;
    /// Empties every table and refills them all from Receiver::nav and Receiver::gnav once the decode stage is
    /// readable.
    void refresh() override;
    /// Returns Receiver::StageDecoded: the page shows the navigation decoder's results.
    int stage() const override { return gnss::Receiver::StageDecoded; }

private:
    /// Fills ephTable: one column per channel with at least one ephemeris subframe, one row per parameter.
    ///
    /// The row "SV health" is red where the health is not zero, and the issue-of-data row red where IODC and the two
    /// IODEs disagree. Header sorting is switched off for this table afterwards.
    void fillEphemeris();
    /// Fills almTable with the valid GPS almanac entries, SV 1..32.
    void fillAlmanac();
    /// Fills healthTable with the health of every GPS PRN 1..32 from all sources that have been received.
    void fillHealth();
    /// Fills ionoTable, messageLabel, nmctTable and pagesTable from Receiver::gnav.
    void fillIonoAndPages();
    Ui::EphemerisPage* ui;    ///< Widgets of the Designer form; owned, deleted in the destructor.
};

} // namespace gui
