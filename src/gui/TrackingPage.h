/// @file TrackingPage.h
/// @brief The Tracking tab: the carrier and code loops of every channel, epoch by epoch.
///
/// TrackingPage shows what gnss::Tracking recorded in each gnss::TrackingChannel (Receiver::trk): correlator outputs,
/// discriminators, NCO frequencies, C/N0, phase lock and accumulated Doppler against time for one channel; the main
/// quantities of all channels together; the correlation function around the prompt re-computed from the samples for
/// a chosen epoch (Tracking::correlationShape); and a summary per channel with the loop filter design. It is refreshed
/// when the tracking stage completes, and from each live snapshot while it is the visible page. GUI thread only.

#pragma once

#include "GuiUtil.h"

#include <QVector>

QT_BEGIN_NAMESPACE
namespace Ui { class TrackingPage; }
QT_END_NAMESPACE

namespace gui {

class PlotWidget;

/// Tracking results of all channels, in four tabs.
///
/// Layout (TrackingPage.ui), a QTabWidget with:
/// - "Channel detail": a channel selector, "Link time axes", the number of ms to leave out of the constellation plot,
///   and twelve plots: iqPlot (prompt I/Q scatter) and the eleven time plots of timePlots_.
/// - "All channels": C/N0, Doppler, phase lock indicator and smoothed DLL discriminator of every valid channel.
/// - "Correlator shape": channel, epoch (slider and spin box in ms), span, number of correlators, averaging, Compute;
///   the re-computed correlation function (shapePlot) and its values (shapeTable).
/// - "Summary & loop design": one row per channel (summaryTable) and the loop filter parameters (loopTable).
///
/// While a live run updates the page, the channels, the epoch and the other controls can still be set; only the views
/// of the plots are locked (PageBase::setPlotsLocked()).
///
/// The x axis of every time plot is the time since the channel started tracking, in seconds: entry index times the
/// code period (1 ms for GPS C/A, 4 ms for Galileo E1).
class TrackingPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, fixes the PLI plot ranges, links the time axes, sets the table columns and connects the
    /// controls.
    /// @param parent Owning widget (MainWindow's tab), or nullptr.
    explicit TrackingPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~TrackingPage() override;
    /// Refills both channel selectors from Receiver::trk (each keeping its satellite when it still has a channel), sets
    /// the epoch of the correlator tab (placeShapeEpoch()) and redraws the tabs in view (fillTabsInView()). The other tabs are only
    /// marked out of date, and redrawn when chosen: drawing all four, the correlator shape included, took several
    /// times as long, on every refresh and every live snapshot.
    void refresh() override;
    /// Returns the stage whose results the page shows.
    /// @return Receiver::StageTracked: MainWindow refreshes the page when tracking completes.
    int stage() const override { return gnss::Receiver::StageTracked; }

public slots:
    /// Selects the channel tracking a satellite in both channel selectors. Called by MainWindow::selectPrnEverywhere().
    /// @param prn Satellite id (GPS PRN, 100 + SVID for Galileo, 200 + channel + 8 for GLONASS); ignored when no
    ///            channel tracks it.
    void selectPrn(int prn);

private slots:
    /// Redraws the "Channel detail" plots for the channel in the channel selector. Triggered by the channel selector,
    /// the constellation skip spin box and refresh().
    void showChannel();
    /// Re-computes the correlation function around the prompt for the channel and epoch of the "Correlator shape" tab
    /// and draws it with the tracking loop's own early, prompt and late values. Triggered by Compute, by choosing a
    /// channel in its selector, by releasing the epoch slider, by finishing an edit of the epoch spin box, and by
    /// refresh().
    void computeShape();

private:
    /// Draws the "All channels" plots: C/N0, Doppler, PLI and the DLL discriminator averaged over 100 entries, one
    /// line per valid channel.
    void fillAllChannels();
    /// Fills the channel summary (statistics from ReceiverSettings::bitSyncStartMs on, after the pull-in) and the loop
    /// filter design table.
    void fillSummary();
    /// Connects the time plots so that zooming or panning one sets the same time range on the others while
    /// "Link time axes" is checked.
    void linkPlots();
    /// Returns every plot of the "Channel detail" tab.
    /// @return iqPlot followed by the plots of timePlots_.
    QVector<PlotWidget*> channelPlots() const;
    /// Redraws one tab and marks it up to date: Channel detail (showChannel()), All channels (fillAllChannels()),
    /// Correlator shape (emptied, then computeShape() when there is a channel) or Summary (fillSummary()).
    /// @param tab Index of the tab in `tabs`.
    void fillTab(int tab);
    /// Redraws the tabs in view that are out of date since refresh(): the current tab, and any tab with a plot open
    /// in a window of its own (PopOutWindow). Also connected to the tabs' currentChanged.
    void fillTabsInView();
    /// Returns the channel chosen in a selector.
    /// @param selector channelCombo or shapeChannelCombo; the data of their entries is the satellite id.
    /// @return Index into Receiver::trk, or -1 when nothing is readable or the satellite has no channel any more.
    int chosenChannel(const QComboBox* selector) const;
    /// Sets the range and the value of the correlator tab's epoch for its channel, without a signal. In live mode the
    /// epoch is the moment the user chose (shapeSample_), or follows the run; it is left alone while the user drags the
    /// slider or types. The range leaves out what a stream's buffer no longer holds.
    void placeShapeEpoch();
    /// Remembers the moment the user chose for the correlator shape during a live run: what a time since the channel's
    /// first entry stands for changes as old entries are dropped. The last kShapeLagMs mean following the run.
    /// @param ms Epoch in the selector.
    void holdShapeEpoch(int ms);

    /// How far behind the newest entry the correlator shape follows a live run, in ms: samples that recent are still in
    /// the buffer, and there are enough after them to average.
    static constexpr int kShapeLagMs = 500;

    Ui::TrackingPage* ui;            ///< Widgets of the Designer form, owned (deleted in the destructor).
    /// The eleven "Channel detail" plots against time since tracking start, whose x ranges are linked.
    QVector<PlotWidget*> timePlots_;
    qint64 shapeSample_ = -1;        ///< First sample of the epoch chosen for the correlator shape in a live run; -1 to follow it.
    bool syncing_ = false;           ///< True while linkPlots() passes one plot's x range on to the others.
    QVector<bool> stale_;            ///< Per tab: refresh() has new results that the tab does not show yet.
    /// The plots of each tab, recorded when the form is built: a plot open in a window of its own is no longer a
    /// child of its tab.
    QVector<QVector<PlotWidget*>> tabPlots_;
};

} // namespace gui
