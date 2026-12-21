/// @file TrackingPage.cpp
/// @brief Implementation of the Tracking tab.
///
/// The page only draws what the tracking loops recorded in each TrackingChannel, one entry per code period, except
/// the "Correlator shape" tab: computeShape() calls Tracking::correlationShape(), which reads the samples of the chosen
/// epochs again and correlates them with replicas at many offsets around the prompt, using the NCO state stored during
/// tracking. The summary statistics leave out the pull-in, i.e. the entries before ReceiverSettings::bitSyncStartMs.

#include "TrackingPage.h"
#include "ui_TrackingPage.h"
#include "DataTable.h"
#include "PlotWidget.h"
#include "PopOutWindow.h"
#include "core/Constants.h"

#include <QApplication>
#include <QSignalBlocker>
#include <algorithm>
#include <cmath>

using namespace gnss;

namespace gui {

TrackingPage::TrackingPage(QWidget* parent) : PageBase(parent), ui(new Ui::TrackingPage)
{
    ui->setupUi(this);
    // The phase lock indicator lies within -1..1: fixed axes just beyond that
    ui->pliPlot->setFixedYRange(-1.05, 1.1);
    ui->allPliPlot->setFixedYRange(-1.05, 1.1);
    // Correlator tab: the plot gets four times the width of its table
    ui->shapeSplitter->setStretchFactor(0, 4);
    ui->shapeSplitter->setStretchFactor(1, 1);
    // The "Channel detail" plots against time since tracking start (all but the I/Q scatter)
    timePlots_ = {ui->promptPlot, ui->eplPlot, ui->pllPlot, ui->dopplerPlot, ui->fllPlot, ui->dllPlot,
                  ui->codePlot, ui->cn0Plot, ui->pliPlot, ui->adrPlot, ui->driftPlot};
    linkPlots();
    // Tabs are redrawn when they come into view (fillTabsInView())
    for (int i = 0; i < ui->tabs->count(); ++i)
        tabPlots_ << ui->tabs->widget(i)->findChildren<PlotWidget*>().toVector();
    stale_ = QVector<bool>(ui->tabs->count(), false);
    connect(ui->tabs, &QTabWidget::currentChanged, this, &TrackingPage::fillTabsInView);

    // Correlator shape values: replica offset (chips, + = early), mean |R|, and I and Q sign-normalised to the prompt
    ui->shapeTable->setColumns({tr("Offset (chips)"), tr("|R|"), tr("I"), tr("Q")});
    // Channel summary: start sample = first sample tracked; initial freq = carrier NCO frequency at the start (Hz),
    // the Doppler columns that minus the IF; Doppler rate = mean slope after pull-in; C/N0 in dB-Hz; RMS errors from
    // the PLL and DLL discriminators
    ui->summaryTable->setColumns({tr("Channel"), tr("PRN"), tr("Status"), tr("Start sample"), tr("ms tracked"),
                                  tr("Initial freq (Hz)"), tr("Initial Doppler (Hz)"), tr("Final Doppler (Hz)"),
                                  tr("Doppler rate (Hz/s)"), tr("Mean C/N0"), tr("Min C/N0"), tr("Phase lock %"),
                                  tr("RMS PLL error (deg)"), tr("RMS DLL error (chips)"), tr("Processing time (s)")});
    ui->loopTable->setColumns({tr("Loop"), tr("Parameter"), tr("Value"), tr("Comment")});

    // ---- correlator tab: compute when asked, when the epoch slider is let go, when an epoch has been typed (the
    // form ties slider and spin box together) and when a channel is chosen. A new channel limits the epoch to its
    // length in ms
    connect(ui->computeButton, &QPushButton::clicked, this, &TrackingPage::computeShape);
    connect(ui->shapeMsSlider, &QSlider::sliderReleased, this, &TrackingPage::computeShape);
    connect(ui->shapeMsSpin, &QSpinBox::editingFinished, this, &TrackingPage::computeShape);
    connect(ui->shapeChannelCombo, &QComboBox::currentIndexChanged, this, &TrackingPage::placeShapeEpoch);
    // placeShapeEpoch() moves the spin box silently, so a change that arrives here is the user's
    connect(ui->shapeMsSpin, &QSpinBox::valueChanged, this, &TrackingPage::holdShapeEpoch);
    // activated(), not currentIndexChanged(): only the user's choice computes, not the refills of refresh() or a
    // channel selected from another page, which fillTabsInView() draws when the tab is on view. Choosing the channel
    // already shown computes again, like Compute.
    connect(ui->shapeChannelCombo, &QComboBox::activated, this, &TrackingPage::computeShape);
    // ---- a double-click on a summary row (its key is the satellite) shows that channel in "Channel detail"
    connect(ui->summaryTable, &QTableWidget::cellDoubleClicked, this, [this](int r, int) {
        const QVariant k = ui->summaryTable->keyOfRow(r);
        const int i = k.isValid() ? ui->channelCombo->findData(k) : -1;
        if (i < 0) return;
        ui->channelCombo->setCurrentIndex(i);
        ui->tabs->setCurrentIndex(0);
    });
    connect(ui->channelCombo, &QComboBox::currentIndexChanged, this, &TrackingPage::showChannel);
    connect(ui->skipSpin, &QSpinBox::valueChanged, this, &TrackingPage::showChannel);
}

TrackingPage::~TrackingPage()
{
    delete ui;
}

QVector<PlotWidget*> TrackingPage::channelPlots() const
{
    QVector<PlotWidget*> v{ui->iqPlot};
    v += timePlots_;
    return v;
}

void TrackingPage::linkPlots()
{
    for (PlotWidget* p : timePlots_) {
        connect(p, &PlotWidget::xViewChanged, this, [this, p](double a, double b) {
            // syncing_ keeps the other plots' changes from being passed on again
            if (!ui->linkCheck->isChecked() || syncing_) return;
            syncing_ = true;
            for (PlotWidget* q : timePlots_)
                if (q != p) q->setXView(a, b);
            syncing_ = false;
        });
    }
}

void TrackingPage::refresh()
{
    // ---- refill both channel selectors; each keeps its own satellite, though channels come and go on a live stream
    QVector<ComboItem> channels;
    if (readable(Receiver::StageTracked))
        for (const TrackingChannel& t : rx_->trk) channels.push_back({channelLabel(t), t.prn});
    fillCombo(ui->channelCombo, channels);
    fillCombo(ui->shapeChannelCombo, channels);
    // ---- the epoch of the correlator tab: by default 5 s in, past the pull-in
    if (!liveMode()) {
        shapeSample_ = -1;
        const int ci = chosenChannel(ui->shapeChannelCombo);
        if (ci >= 0 && ui->shapeMsSpin->value() == 0) {
            const QSignalBlocker a(ui->shapeMsSpin), b(ui->shapeMsSlider);
            ui->shapeMsSpin->setMaximum(5000);
            ui->shapeMsSpin->setValue(5000);        // placeShapeEpoch() brings it into the channel
        }
    }
    placeShapeEpoch();
    // ---- redraw the tabs in view now, the others when they are chosen
    stale_.fill(true);
    fillTabsInView();
}

int TrackingPage::chosenChannel(const QComboBox* selector) const
{
    return readable(Receiver::StageTracked) ? channelIndex(rx_->trk, selector->currentData().toInt()) : -1;
}

void TrackingPage::placeShapeEpoch()
{
    const int ci = chosenChannel(ui->shapeChannelCombo);
    if (ci < 0) return;
    QSpinBox* spin = ui->shapeMsSpin;
    // Not under the user's hand: a slider being dragged, or a number half typed into the spin box
    if (liveMode() && (ui->shapeMsSlider->isSliderDown() || isHalfTyped(spin))) return;
    const TrackingChannel& t = rx_->trk[size_t(ci)];
    const auto msOf = [&t](qint64 sample) {         // time in the channel of the first entry from that sample on
        return int(std::lower_bound(t.blockStart.begin(), t.blockStart.end(), sample) - t.blockStart.begin()) * t.periodMs;
    };
    const int n = std::max(1, t.numMs * t.periodMs);
    // A stream's buffer has let go of the older samples: only epochs from 0.1 s after its oldest sample can be shown,
    // as more of them go while the user chooses
    int first = 0;
    if (rx_->source.isLive())
        first = std::min(msOf(rx_->source.oldestSample() + qint64(rx_->settings.samplingFreq / 10)), n - 1);
    int value = spin->value();
    if (liveMode()) value = shapeSample_ >= 0 ? msOf(shapeSample_) : n - kShapeLagMs;
    const QSignalBlocker a(spin), b(ui->shapeMsSlider);
    spin->setRange(first, n - 1);
    ui->shapeMsSlider->setRange(first, n - 1);
    spin->setValue(std::clamp(value, first, n - 1));
    ui->shapeMsSlider->setValue(spin->value());
}

void TrackingPage::holdShapeEpoch(int ms)
{
    const int ci = liveMode() ? chosenChannel(ui->shapeChannelCombo) : -1;
    if (ci < 0) return;
    const TrackingChannel& t = rx_->trk[size_t(ci)];
    const int k = ms / t.periodMs;
    // At the newest end the epoch follows the run again
    shapeSample_ = k < t.numMs && ms < t.numMs * t.periodMs - kShapeLagMs ? t.blockStart[size_t(k)] : -1;
}

void TrackingPage::fillTab(int tab)
{
    stale_[tab] = false;
    QWidget* w = ui->tabs->widget(tab);
    if (w == ui->channelTab) {
        showChannel();
    } else if (w == ui->allTab) {
        fillAllChannels();
    } else if (w == ui->shapeTab) {
        ui->shapePlot->clear();
        ui->shapeTable->beginFill(0);
        ui->shapeTable->endFill();
        ui->shapeInfoLabel->clear();
        if (ui->shapeChannelCombo->count() > 0) computeShape();   // so the correlator tab is not empty after tracking
    } else if (w == ui->summaryTab) {
        fillSummary();
    }
}

void TrackingPage::fillTabsInView()
{
    for (int i = 0; i < stale_.size(); ++i) {
        if (!stale_[i]) continue;
        bool inView = i == ui->tabs->currentIndex();
        for (PlotWidget* p : tabPlots_[i]) inView = inView || PopOutWindow::of(p);
        if (inView) fillTab(i);
    }
}

void TrackingPage::selectPrn(int prn)
{
    if (!readable(Receiver::StageTracked)) return;
    for (QComboBox* c : {ui->channelCombo, ui->shapeChannelCombo}) {
        const int i = c->findData(prn);
        if (i >= 0) c->setCurrentIndex(i);
    }
}

void TrackingPage::showChannel()
{
    for (PlotWidget* p : channelPlots()) p->clear();
    const int ci = chosenChannel(ui->channelCombo);
    if (ci < 0) return;
    const TrackingChannel& t = rx_->trk[size_t(ci)];
    if (!t.valid) return;
    const ReceiverSettings& s = rx_->settings;
    const int n = t.numMs;
    // Time axis: entry k at k code periods since tracking start, in seconds
    const QVector<double> x = range(n, t.periodMs * 1e-3);
    const QColor cI = ink::blue, cQ = ink::red, cG = ink::green, cP = ink::violet, cO = ink::orange;

    // ---- constellation: prompt I against Q per entry, leaving out the first "skip" entries (the pull-in). Locked to
    // the carrier, the points form two clusters on the I axis, one per data bit sign
    const int skip = std::min(n, ui->skipSpin->value());
    QVector<double> ix, qy;
    ix.reserve(n - skip);
    qy.reserve(n - skip);
    for (int k = skip; k < n; ++k) { ix << t.IP[size_t(k)]; qy << t.QP[size_t(k)]; }
    PlotWidget* iq = ui->iqPlot;
    iq->addSeries(tr("prompt"), ix, qy, PlotWidget::Points, cI);
    iq->series(0).pointSize = 2;
    iq->series(0).sorted = false;
    iq->setTitle(tr("Prompt (I, Q) scatter, %1 (%2 points)").arg(satName(t.prn)).arg(ix.size()));
    iq->autoScale();

    // ---- prompt correlator outputs: once the PLL is locked the navigation bits show in I and Q stays near zero
    ui->promptPlot->addSeries(tr("I_P"), x, toQ(t.IP), PlotWidget::Lines, cI, 1.0);
    ui->promptPlot->addSeries(tr("Q_P"), x, toQ(t.QP), PlotWidget::Lines, cQ, 1.0);

    // ---- early, prompt and late envelopes sqrt(I^2 + Q^2): balanced E and L mean the code is aligned
    QVector<double> e(n), p(n), l(n);
    for (int k = 0; k < n; ++k) {
        e[k] = std::hypot(t.IE[size_t(k)], t.QE[size_t(k)]);
        p[k] = std::hypot(t.IP[size_t(k)], t.QP[size_t(k)]);
        l[k] = std::hypot(t.IL[size_t(k)], t.QL[size_t(k)]);
    }
    ui->eplPlot->addSeries(tr("|P|"), x, p, PlotWidget::Lines, cG, 1.0);
    ui->eplPlot->addSeries(tr("|E|"), x, e, PlotWidget::Lines, cI, 1.0);
    ui->eplPlot->addSeries(tr("|L|"), x, l, PlotWidget::Lines, cQ, 1.0);

    // ---- carrier loop: Costas discriminator (rad), Doppler = carrier NCO frequency minus the satellite's carrier IF
    // (Hz), FLL discriminator (Hz); a vertical line where the FLL assist of the pull-in ends (fllAssistMs)
    const double fllOff = s.fllAssistMs * 1e-3;
    ui->pllPlot->addSeries(tr("raw"), x, toQ(t.pllDisc), PlotWidget::Lines, cP, 1.0);
    ui->pllPlot->addVLine(fllOff, cO, tr("FLL assist off"));
    ui->dopplerPlot->addSeries(tr("carrier - IF"), x, toQ(t.carrFreq, 1.0, -s.carrierIf(t.prn)), PlotWidget::Lines, cI, 1.2);
    ui->dopplerPlot->addVLine(fllOff, cO, tr("FLL off"));
    ui->fllPlot->addSeries(tr("FLL error"), x, toQ(t.fllDisc), PlotWidget::Lines, cO, 1.0);
    ui->fllPlot->addVLine(fllOff, cP, tr("assist off"));
    // ---- code loop: DLL discriminator (chips), code NCO frequency minus the nominal 1.023 Mchip/s and the DLL loop
    // filter output (both chips/s)
    ui->dllPlot->addSeries(tr("raw"), x, toQ(t.dllDisc), PlotWidget::Lines, cG, 1.0);
    ui->codePlot->addSeries(tr("code freq - 1.023 MHz"), x, toQ(t.codeFreq, 1.0, -kCaChipRate), PlotWidget::Lines, cI, 1.2);
    ui->codePlot->addSeries(tr("DLL filter output"), x, toQ(t.codeNco), PlotWidget::Lines, cO, 1.0);
    // ---- C/N0 (dB-Hz) with the minimum a channel needs to be used in a fix (ReceiverSettings::minCn0)
    ui->cn0Plot->addSeries(tr("C/N0"), x, toQ(t.cn0), PlotWidget::Lines, cG, 1.2);
    ui->cn0Plot->addHLine(s.minCn0, cQ, tr("min for navigation"));
    // ---- phase lock indicator and the 0/1 lock flag; the tracker sets the flag when the PLI exceeds 0.6
    ui->pliPlot->addSeries(tr("PLI"), x, toQ(t.pli), PlotWidget::Lines, cP, 1.0);
    ui->pliPlot->addSeries(tr("lock flag"), x, toQ(t.lock), PlotWidget::Steps, cO, 1.0);
    ui->pliPlot->addHLine(0.6, cQ, tr("lock threshold"));
    ui->pliPlot->autoScale();
    // ---- accumulated Doppler: carrier phase relative to the IF (cycles)
    ui->adrPlot->addSeries(tr("ADR"), x, toQ(t.adr), PlotWidget::Lines, cI, 1.2);
    // ---- code epoch drift: where each prompt code epoch fell, against a clock that counts exactly one code period
    // of samples per entry, converted to chips (samples / samples per chip). This is the integrated code Doppler
    QVector<double> dr(n);
    const double spms = s.samplingFreq / 1000.0, spc = s.samplingFreq / kCaChipRate;   // samples per ms, per chip
    for (int k = 0; k < n; ++k) dr[k] = (t.codeEpochSample[size_t(k)] - t.codeEpochSample[0] - k * t.periodMs * spms) / spc;
    ui->driftPlot->addSeries(tr("code epoch drift"), x, dr, PlotWidget::Lines, cG, 1.2);
}

void TrackingPage::fillAllChannels()
{
    for (PlotWidget* p : {ui->allCn0Plot, ui->allDopplerPlot, ui->allPliPlot, ui->allDllPlot}) p->clear();
    if (!readable(Receiver::StageTracked)) return;
    // One line per valid channel, coloured by channel index and named after its satellite
    for (size_t i = 0; i < rx_->trk.size(); ++i) {
        const TrackingChannel& t = rx_->trk[i];
        if (!t.valid) continue;
        const QVector<double> x = range(t.numMs, t.periodMs * 1e-3);
        const QColor c = seriesColor(int(i));
        const QString name = satName(t.prn);
        ui->allCn0Plot->addSeries(name, x, toQ(t.cn0), PlotWidget::Lines, c, 1.2);
        ui->allDopplerPlot->addSeries(name, x, toQ(t.carrFreq, 1.0, -rx_->settings.carrierIf(t.prn)), PlotWidget::Lines, c, 1.2);
        ui->allPliPlot->addSeries(name, x, toQ(t.pli), PlotWidget::Lines, c, 1.0);
        // DLL discriminator averaged over consecutive blocks of 100 entries, plotted at each block's centre
        QVector<double> bx, by;
        for (int k = 0; k + 100 <= t.numMs; k += 100) {
            double a = 0;
            for (int j = 0; j < 100; ++j) a += t.dllDisc[size_t(k + j)];
            bx << (k + 50) * t.periodMs * 1e-3;
            by << a / 100.0;
        }
        ui->allDllPlot->addSeries(name, bx, by, PlotWidget::Lines, c, 1.2);
    }
    ui->allPliPlot->autoScale();
}

void TrackingPage::fillSummary()
{
    DataTable* sum = ui->summaryTable;
    DataTable* loop = ui->loopTable;
    sum->beginFill(0);
    sum->endFill();
    loop->beginFill(0);
    loop->endFill();
    if (!readable(Receiver::StageTracked) || rx_->trk.empty()) return;
    const ReceiverSettings& s = rx_->settings;
    // ---- channel summary, one row per channel; the key is its satellite
    sum->beginFill(int(rx_->trk.size()));
    for (int i = 0; i < int(rx_->trk.size()); ++i) {
        const TrackingChannel& t = rx_->trk[size_t(i)];
        sum->setNum(i, 0, t.channel, 0);
        sum->setKey(i, t.prn);
        sum->setText(i, 1, satLabel(t.prn));
        sum->setText(i, 2, t.status, t.lockFraction > 0.9 ? goodColor() : warnColor());
        sum->setNum(i, 3, double(t.startSample), 0);
        sum->setNum(i, 4, t.numMs * t.periodMs, 0);
        sum->setNum(i, 5, t.initCarrFreq, 2);
        sum->setNum(i, 6, t.initCarrFreq - s.carrierIf(t.prn), 2);
        sum->setNum(i, 7, t.finalDoppler, 2);
        // Statistics over the entries from bitSyncStartMs on (the pull-in left out). The Doppler rate is the slope
        // of the carrier frequency from there to the end, given at least one second of it
        const int from = std::min(t.numMs - 1, std::max(0, s.bitSyncStartMs / t.periodMs));
        double rate = 0, mn = 1e9, ep = 0, ed = 0;
        int cnt = 0;
        if (t.numMs > from + 1000 / t.periodMs) rate = (t.carrFreq.back() - t.carrFreq[size_t(from)]) / ((t.numMs - 1 - from) * t.periodMs * 1e-3);
        for (int k = std::max(0, from); k < t.numMs; ++k) {
            mn = std::min(mn, double(t.cn0[size_t(k)]));
            ep += double(t.pllDisc[size_t(k)]) * t.pllDisc[size_t(k)];
            ed += double(t.dllDisc[size_t(k)]) * t.dllDisc[size_t(k)];
            ++cnt;
        }
        sum->setNum(i, 8, rate, 3);
        sum->setNum(i, 9, t.meanCn0, 1);
        sum->setNum(i, 10, cnt ? mn : NAN, 1);   // NAN shows as an empty cell
        sum->setNum(i, 11, t.lockFraction * 100, 1, t.lockFraction > 0.9 ? goodColor() : badColor());
        // RMS of the discriminator outputs: PLL phase error converted from rad to degrees, DLL error in chips
        sum->setNum(i, 12, cnt ? std::sqrt(ep / cnt) * 180 / kPi : NAN, 2);
        sum->setNum(i, 13, cnt ? std::sqrt(ed / cnt) : NAN, 4);
        sum->setNum(i, 14, t.elapsedSec, 2);
    }
    sum->endFill();

    // ---- loop filter design: the settings and the coefficients ChannelTracker derived from them, which are the
    // same for every channel, so the first channel's are shown. T, Bn * T and the early/late offset are the GPS C/A
    // values (Galileo E1 integrates 4 ms and uses its own early/late offset, ReceiverSettings::galDllSpacing)
    const TrackingChannel& t0 = rx_->trk.front();
    loop->beginFill(0);
    auto row = [&](const QString& a, const QString& b, double v, const QString& c) {
        const int r = loop->rowCount();
        loop->setRowCount(r + 1);
        loop->setText(r, 0, a);
        loop->setText(r, 1, b);
        loop->setSci(r, 2, v, 6);
        loop->setText(r, 3, c);
    };
    row(tr("PLL"), tr("Noise bandwidth Bn (Hz)"), s.pllBandwidth, tr("2nd order Costas loop"));
    row(tr("PLL"), tr("Damping ratio zeta"), s.pllDamping, QString());
    row(tr("PLL"), tr("Natural frequency wn (rad/s)"), t0.pllWn, tr("wn = 8 zeta Bn / (4 zeta^2 + 1)"));
    row(tr("PLL"), tr("Proportional gain K1 = 2 zeta wn"), t0.pllK1, tr("rad/s per rad"));
    row(tr("PLL"), tr("Integral gain K2 = wn^2"), t0.pllK2, tr("rad/s^2 per rad"));
    row(tr("PLL"), tr("Bn * T"), s.pllBandwidth * 1e-3, tr("must be << 1 for the analogue design to hold"));
    row(tr("FLL"), tr("Noise bandwidth (Hz)"), s.fllBandwidth, tr("1st-order FLL assisting the PLL integrator"));
    row(tr("FLL"), tr("w0f = Bn / 0.25 (rad/s)"), t0.fllW0, QString());
    row(tr("FLL"), tr("Assist duration (ms)"), s.fllAssistMs, tr("cross/dot discriminator, insensitive to data bits"));
    row(tr("DLL"), tr("Noise bandwidth Bn (Hz)"), s.dllBandwidth, tr("2nd order, normalised early-minus-late envelope"));
    row(tr("DLL"), tr("Damping ratio zeta"), s.dllDamping, QString());
    row(tr("DLL"), tr("Natural frequency wn (rad/s)"), t0.dllWn, QString());
    row(tr("DLL"), tr("K1 = 2 zeta wn"), t0.dllK1, tr("chips/s per chip"));
    row(tr("DLL"), tr("K2 = wn^2"), t0.dllK2, QString());
    row(tr("DLL"), tr("Early/late offset (chips)"), s.dllSpacing, tr("total E-L spacing = %1 chip").arg(2 * s.dllSpacing));
    row(tr("DLL"), tr("Carrier aiding"), s.carrierAiding ? 1 : 0, s.carrierAiding ? tr("on") : tr("off"));
    row(tr("Common"), tr("Pre-detection integration T (ms)"), 1.0, tr("one C/A code period"));
    row(tr("Common"), tr("C/N0 estimator window (ms)"), s.cn0WindowMs, tr("M2M4 moments of |P|^2"));
    loop->endFill();
}

void TrackingPage::computeShape()
{
    const int ci = chosenChannel(ui->shapeChannelCombo);
    if (ci < 0) return;
    // ---- the epoch (ms) and the averaging (ms) converted to tracking entries of periodMs each
    const TrackingChannel& t = rx_->trk[size_t(ci)];
    // A channel without entries (a live channel just adopted, or one whose tracking failed) has no epoch to show;
    // clamping to 0 .. numMs - 1 would then be undefined and the reads below would run off the arrays
    if (t.numMs <= 0) {
        ui->shapePlot->clear();
        ui->shapeTable->beginFill(0);
        ui->shapeTable->endFill();
        ui->shapeInfoLabel->clear();   // it described the channel shown before
        return;
    }
    const int ms = std::clamp(ui->shapeMsSpin->value() / t.periodMs, 0, t.numMs - 1);   // tracking index
    const int avg = std::max(1, ui->avgSpin->value() / t.periodMs);
    // ---- re-correlate the samples of those entries with "Correlators" replicas spread over +/- span chips; this
    // reads the input synchronously (no busy cursor during a live run, where it runs on every refresh)
    if (!liveMode()) QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto pts = Tracking::correlationShape(rx_->source, rx_->settings, t, ms, ui->spanSpin->value(), ui->tapsSpin->value(), avg);
    if (!liveMode()) QApplication::restoreOverrideCursor();
    PlotWidget* sp = ui->shapePlot;
    DataTable* st = ui->shapeTable;
    sp->clear();
    st->beginFill(int(pts.size()));
    QVector<double> x, m, ii, qq;
    for (int i = 0; i < int(pts.size()); ++i) {
        const auto& p = pts[size_t(i)];
        x << p.offset; m << p.magnitude; ii << p.inPhase; qq << p.quadrature;
        st->setNum(i, 0, p.offset, 3);
        st->setNum(i, 1, p.magnitude, 1);
        st->setNum(i, 2, p.inPhase, 1);
        st->setNum(i, 3, p.quadrature, 1);
    }
    st->endFill();
    sp->addSeries(tr("|R| (non-coherent mean)"), x, m, PlotWidget::LinesPoints, ink::blue, 1.5);
    sp->addSeries(tr("I (sign-normalised)"), x, ii, PlotWidget::Lines, ink::green, 1.0);
    sp->addSeries(tr("Q"), x, qq, PlotWidget::Lines, ink::red, 1.0);
    // ---- the tracking loop's own early, prompt and late magnitudes over the same entries, drawn at -d (late), 0 and
    // +d (early), d being the early/late offset of that system
    const int last = std::min(t.numMs, ms + avg);
    double e = 0, p = 0, l = 0;
    for (int k = ms; k < last; ++k) {
        e += std::hypot(t.IE[size_t(k)], t.QE[size_t(k)]);
        p += std::hypot(t.IP[size_t(k)], t.QP[size_t(k)]);
        l += std::hypot(t.IL[size_t(k)], t.QL[size_t(k)]);
    }
    const int cnt = std::max(1, last - ms);
    const double d = isGalileo(t.prn) ? rx_->settings.galDllSpacing : rx_->settings.dllSpacing;
    sp->addSeries(tr("tracking E / P / L"), {-d, 0.0, d}, {l / cnt, p / cnt, e / cnt}, PlotWidget::Points, ink::orange);
    sp->series(sp->seriesCount() - 1).pointSize = 9;
    sp->addVLine(0, ink::grey, tr("prompt"), Qt::DotLine);
    sp->setTitle(tr("%1 correlation function at t = %2 s (averaged over %3 ms)").arg(satName(t.prn))
                     .arg(ms * t.periodMs * 1e-3, 0, 'f', 3).arg(cnt * t.periodMs));
    // ---- the NCO state of the first entry used, as stored during tracking
    ui->shapeInfoLabel->setText(tr("Carrier %1 Hz, code %2 chips/s, code phase at block start %3 chips, carrier phase %4 cycles, "
                                   "block of %5 samples starting at sample %6. The asymmetry |E| - |L| drives the DLL; "
                                   "the rounded peak reflects the front-end bandwidth.")
                                    .arg(t.carrFreq[size_t(ms)], 0, 'f', 3).arg(t.codeFreq[size_t(ms)], 0, 'f', 4)
                                    .arg(t.remCodePhase[size_t(ms)], 0, 'f', 5).arg(t.remCarrPhase[size_t(ms)], 0, 'f', 5)
                                    .arg(t.blockSize[size_t(ms)]).arg(t.blockStart[size_t(ms)]));
}

} // namespace gui
