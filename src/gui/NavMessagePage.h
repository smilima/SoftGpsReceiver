/// @file NavMessagePage.h
/// @brief "Navigation message" tab: decoded subframes, words, bits and fields of one channel.
///
/// The page lets the user walk through the navigation message of one satellite exactly as the decoder saw it: the list
/// of received GPS subframes, Galileo I/NAV words or GLONASS strings, the words of the selected one with their parity
/// or CRC check, a bit map coloured by field, and every field with its raw bits, scale factor, value in ICD units and
/// interpretation. The field layouts come from the core library (gnss::nav::decodeFields for GPS LNAV,
/// gnss::inav::decodeFields for Galileo I/NAV, gnss::glo::decodeFields for GLONASS), so this page only lays them out.
///
/// The layout is the Qt Designer form NavMessagePage.ui. MainWindow creates the page through its own form and
/// refreshes it in the GUI thread when the decode stage completes, or on every live snapshot while it is visible.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class NavMessagePage; }
QT_END_NAMESPACE

namespace gui {

/// Inspection page for the decoded navigation message of one channel.
///
/// Reads gnss::Receiver::nav (gnss::NavChannel): for GPS its subframes (gnss::Subframe, 300 bits in ten 30-bit words),
/// for Galileo its I/NAV words (gnss::InavWord, 128 bits each) and for GLONASS its strings (gnss::GlonassString,
/// 85 bits each), plus the channel's word counts and status.
///
/// Layout (NavMessagePage.ui): the Channel combo box and a header line with the parity summary on top; on the left
/// subframesTable lists the received units; on the right, top to bottom, wordsTable, bitmapTable and fieldsTable
/// show the unit selected on the left. The tables and their group titles change with the satellite system:
///
/// - GPS LNAV (IS-GPS-200): a subframe of 10 words. Word 1 is the TLM word (preamble 10001011, TLM message, ISF),
///   word 2 the HOW (17-bit TOW count, alert and anti-spoof flags, subframe ID 1..5); each word ends in six parity
///   bits D25..D30. Subframe 1 carries the week number, URA, health, IODC, T_GD and the clock terms t_oc, a_f0..a_f2;
///   subframes 2 and 3 the ephemeris (IODE, C_rs, Delta n, M_0, C_uc, e, C_us, sqrt(A), t_oe, fit flag, AODO;
///   C_ic, Omega_0, C_is, i_0, C_rc, omega, OMEGA DOT, IODE, IDOT); subframes 4 and 5 one of 25 pages each
///   (almanac, health, A-S/configuration, ionospheric and UTC parameters, special message, NMCT).
/// - Galileo I/NAV (OS SIS ICD): a 128-bit word, the payload of an even and an odd page part, checked by CRC-24Q.
///   Word types 1 to 4 carry the ephemeris and clock (IODnav, t0e, M0, e, sqrt(A), Omega0, i0, omega, IDOT,
///   OMEGA DOT, Delta n, the harmonic terms, SISA, SVID, t0c, a_f0..a_f2), type 5 the ionosphere (a_i0..a_i2), BGDs,
///   health, WN and TOW, type 6 the GST-UTC parameters, types 7 to 10 the almanac (10 also GST-GPS), type 0 spare.
/// - GLONASS L1OF: an 85-bit string, b85 first, checked by an 8-bit Hamming code (b8..b1). Strings 1 to 3 carry the
///   X, Y and Z position, velocity and acceleration (with tk, Bn, tb, gamma n), string 4 tau n, the day and the
///   slot, string 5 the GLONASS time correction tau c and tau GPS; strings 6 to 15 the almanac or spare data, which
///   the page shows without field breakdown.
///
/// The user picks a channel in the combo box (or another page does, through selectPrn()) and a row of the left
/// table; hovering over a bit map cell names the field that bit belongs to. Both choices stay
/// usable while a live run updates the page, which keeps showing the unit chosen until the run drops it.
class NavMessagePage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the initial (GPS) table columns and connects the channel selector and the row
    /// selection of the left table.
    /// @param parent parent widget; the page is created by MainWindow's Designer form.
    explicit NavMessagePage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~NavMessagePage() override;
    /// Refills the channel selector from Receiver::nav and redraws the selected channel.
    ///
    /// The channel with the same satellite as before is selected again (channels come and go on a live stream),
    /// otherwise the same position, clamped to the new list.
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
    /// Fills the left table with the selected channel's subframes, I/NAV words or GLONASS strings and shows one.
    ///
    /// Triggered by a change of the channel selector and called by refresh(). Sets the columns and group titles for
    /// the channel's system, writes the header line (units passing their check, channel status) and selects a row
    /// (selectUnit()).
    void showChannel();
    /// Fills the words, bit map and fields tables for one received unit of the selected channel.
    ///
    /// Triggered when the current row of the left table changes (through the row's key) and called by
    /// showChannel(). Hands GLONASS and Galileo channels to showGlonassString() and showInavWord(); for GPS shows
    /// the ten words with their parity check, the 10 x 30 bit map of source data bits and the decoded fields.
    /// @param index position of the unit in NavChannel::subframes, inavWords or gloStrings; out of range does nothing.
    void showSubframe(int index);
    /// Sets the columns of the left and words tables and the group titles for GPS subframes or Galileo I/NAV words.
    ///
    /// showChannel() calls it for every channel but those of GLONASS, whose texts it sets itself.
    /// @param galileo true for the I/NAV layout, false for the GPS LNAV layout.
    void setSubframeColumns(bool galileo);
    /// Fills the words, bit map and fields tables for one Galileo I/NAV word.
    ///
    /// The words table gets one row (type, content, the 128 bits, hex, CRC result); the bit map shows the 128 bits
    /// 30 to a row; the fields table lists the fields of that word type.
    /// @param n the selected channel (a Galileo channel).
    /// @param index position of the word in n.inavWords; out of range does nothing.
    void showInavWord(const gnss::NavChannel& n, int index);
    /// Fills the words, bit map and fields tables for one GLONASS string.
    ///
    /// The words table gets one row (bits b85..b1, check bits b8..b1, Hamming result); the bit map shows the 85
    /// bits, b85 first, 30 to a row; the fields table lists the fields of that string number.
    /// @param n the selected channel (a GLONASS channel).
    /// @param index position of the string in n.gloStrings; out of range does nothing.
    void showGlonassString(const gnss::NavChannel& n, int index);

private:
    /// Returns the channel chosen in the selector, or nullptr when the decode stage is not readable or the satellite
    /// has no channel any more.
    const gnss::NavChannel* chosenChannel() const;
    /// Selects a row of the left table and shows its unit: the first one, or in live mode the one shown last
    /// (unitSample_), or the nearest to it in time.
    /// @param n the selected channel, whose units the table lists.
    void selectUnit(const gnss::NavChannel& n);
    qint64 unitSample_ = -1;   ///< First sample of the unit shown last, by which a live run finds it again; -1 for none.
    Ui::NavMessagePage* ui;    ///< Widgets of the Designer form; owned, deleted in the destructor.
};

} // namespace gui
