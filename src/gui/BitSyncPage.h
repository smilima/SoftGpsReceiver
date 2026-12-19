/// @file BitSyncPage.h
/// @brief "Bit sync" tab: bit synchronisation, soft bits and preamble search of one channel.
///
/// The page shows how the navigation decoder (gnss::nav::decodeChannel, run by Receiver::runNavigation or by the live
/// engine) turned one channel's prompt correlator output into navigation bits: the histogram that finds the bit edges,
/// the prompt samples with the bit boundaries, the integrated soft bits and their distribution, the correlation of the
/// bit stream with the preamble, a summary table and the raw bit stream laid out 30 bits to a row. For a Galileo E1
/// channel the same plots describe the E1-B symbols and the search for the I/NAV page sync pattern instead.
///
/// The layout is the Qt Designer form BitSyncPage.ui. MainWindow creates the page through its own form and refreshes
/// it in the GUI thread when the decode stage completes, or on every live snapshot while the tab is visible.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class BitSyncPage; }
QT_END_NAMESPACE

namespace gui {

/// Inspection page for bit synchronisation and preamble detection of one tracking channel.
///
/// Reads, for the channel chosen in the Channel combo box, gnss::Receiver::nav (gnss::NavChannel: transition
/// histogram, bit offset, soft and hard bits, preamble correlation and matches, subframes, status) and
/// gnss::Receiver::trk (gnss::TrackingChannel: prompt I_P for GPS, E1-B prompt IB for Galileo). Both vectors are
/// indexed alike: entry i of each belongs to the same channel.
///
/// Plots (all from BitSyncPage.ui):
/// - histPlot: GPS: number of I_P sign changes at each ms within the 20 ms bit (x: ms 0..19, y: count); the green
///   bar is the chosen bit edge offset. Galileo: sync pattern matches per symbol offset within a 250-symbol page part.
/// - promptPlot: I_P (GPS, x: tracking ms) or E1-B symbols (Galileo, x: tracking index of 4 ms) around the first
///   bit, with red dotted lines at the bit (GPS) or page part (Galileo) boundaries; for GPS an orange trace shows each
///   bit's soft value divided by 20, i.e. the mean I_P over the bit.
/// - softPlot: every soft bit (GPS: sum of 20 I_P values; Galileo: one E1-B symbol) against its bit index.
/// - softHistPlot: distribution of the soft bits in 80 bins; two well separated peaks mean clean bit decisions.
/// - preamblePlot: correlation of the hard bits with the preamble 10001011 (GPS, +/-8 = match) or the sync pattern
///   0101100000 (Galileo, +/-10 = match) at every bit index; red points mark the verified subframe or page starts.
///
/// Tables: summaryTable (Property / Value) lists the bit synchronisation results, coloured green or red where they
/// pass or fail; bitsTable lists the hard bits, 30 to a row, aligned to the first decoded subframe so that a GPS row
/// is one word, with the preamble bits highlighted.
///
/// GLONASS channels have no branch of their own and take the GPS one. Their decoder (gnss::glo::decodeChannel) finds
/// the string time mark instead and fills neither the transition histogram, the hard bits nor the preamble
/// correlation, so for them only the prompt and soft-bit plots carry data.
///
/// The page has no controls of its own besides the channel selector; the base class setInteractive() disables the
/// whole page while a live run updates it.
class BitSyncPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the table columns and connects the channel selector to showChannel().
    /// @param parent parent widget; the page is created by MainWindow's Designer form.
    explicit BitSyncPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~BitSyncPage() override;
    /// Refills the channel selector from Receiver::nav and redraws the selected channel.
    ///
    /// The selection survives the refresh: the channel with the same text (channel number and satellite) is chosen
    /// again, otherwise the same position, clamped to the new list. On a live stream channels come and go between
    /// snapshots, so matching by text keeps the user on the same satellite.
    void refresh() override;
    /// Returns Receiver::StageDecoded: the page shows the navigation decoder's results.
    int stage() const override { return gnss::Receiver::StageDecoded; }

public slots:
    /// Selects the channel that tracks the given satellite, which redraws the page.
    ///
    /// Called by MainWindow::selectPrnEverywhere when a satellite is picked on another page. Does nothing until the
    /// decode stage is readable, or when no channel tracks the satellite.
    /// @param prn satellite id: the GPS PRN, 100 + SVID for Galileo, 200 + frequency channel + 8 for GLONASS.
    void selectPrn(int prn);

private slots:
    /// Redraws every plot and table for the channel selected in the combo box.
    ///
    /// Triggered by a change of the channel selector and called by refresh(). Clears the page first, so that an
    /// unreadable stage or an out-of-range selection leaves it empty.
    void showChannel();

private:
    Ui::BitSyncPage* ui;    ///< Widgets of the Designer form; owned, deleted in the destructor.
};

} // namespace gui
