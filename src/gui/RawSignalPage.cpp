/// @file RawSignalPage.cpp
/// @brief Implementation of the Raw signal tab.
///
/// analyse() reads one block of samples and fills the time plot, the histogram with a Gaussian of the same mean and
/// standard deviation, the statistics table (analysis::computeStats), the Welch power spectral density
/// (analysis::welchPsd) with the IF and the C/A main-lobe edges marked, an estimate of the front-end bandwidth, and a
/// spectrogram of the block (analysis::spectrogram). analyseSpectrogram() redraws the spectrogram over the whole input.

#include "RawSignalPage.h"
#include "ui_RawSignalPage.h"
#include "DataTable.h"
#include "PlotWidget.h"
#include "core/Constants.h"
#include "core/SignalAnalysis.h"

#include <QApplication>
#include <QSignalBlocker>
#include <algorithm>
#include <cmath>

using namespace gnss;

namespace gui {

RawSignalPage::RawSignalPage(QWidget* parent) : PageBase(parent), ui(new Ui::RawSignalPage)
{
    ui->setupUi(this);
    // The plots get four times the width of the statistics table
    ui->splitter->setStretchFactor(0, 4);
    ui->splitter->setStretchFactor(1, 1);
    // Statistics table: name, value and a hint at what to expect
    ui->statsTable->setColumns({tr("Statistic"), tr("Value"), tr("Comment")});
    connect(ui->analyseButton, &QPushButton::clicked, this, &RawSignalPage::analyse);
    connect(ui->wholeFileButton, &QPushButton::clicked, this, &RawSignalPage::analyseSpectrogram);
    // During a live run a Start the user chooses holds the block there (placeStart() sets it silently); the next
    // refresh analyses it, as it does when "Newest" is ticked again
    connect(ui->startSpin, &QDoubleSpinBox::valueChanged, this, [this] {
        if (!liveMode()) return;
        ui->newestCheck->setChecked(false);
        done_ = false;
    });
}

RawSignalPage::~RawSignalPage()
{
    delete ui;
}

void RawSignalPage::refresh()
{
    if (!rx_ || !rx_->source.isOpen()) return;
    placeStart();
    // A different file in the settings needs a new analysis; the same one keeps what is shown
    if (lastFile_ != rx_->settings.fileName) { done_ = false; lastFile_ = rx_->settings.fileName; }
    // Only a page on view is analysed: the work is synchronous and reads up to "Length" ms of samples. During a live
    // run the newest samples change every time; those of a chosen Start do not
    if ((!done_ || (liveMode() && ui->newestCheck->isChecked())) && onView()) analyse();
}

void RawSignalPage::placeStart()
{
    const bool live = liveMode();
    ui->newestCheck->setEnabled(live);
    if (!live) ui->newestCheck->setChecked(true);
    // The samples that can be read, in ms from the start of the input: all of a file, or what a stream's buffer holds
    const double msPerSample = 1000.0 / rx_->settings.samplingFreq;
    const double first = double(rx_->source.oldestSample()) * msPerSample;
    double last = rx_->fileDurationSec() * 1000.0;
    if (live) last = std::max(first, double(rx_->source.numSamples()) * msPerSample - ui->lengthSpin->value());
    const QSignalBlocker block(ui->startSpin);
    ui->startSpin->setRange(first, last);
    if (live && ui->newestCheck->isChecked() && !ui->startSpin->hasFocus()) {
        ui->startSpin->setValue(last);
        startFollowed_ = true;
    }
}

void RawSignalPage::clearContents()
{
    PageBase::clearContents();
    done_ = false;
    lastFile_.clear();
    // A Start that a live run has moved means nothing to the next input
    if (startFollowed_) {
        const QSignalBlocker block(ui->startSpin);
        ui->startSpin->setMinimum(0);
        ui->startSpin->setValue(0);
        startFollowed_ = false;
    }
}

void RawSignalPage::showEvent(QShowEvent* e)
{
    PageBase::showEvent(e);
    // The analysis put off while the page was hidden (see refresh()) happens now
    if (!done_ && rx_ && rx_->source.isOpen()) analyse();
}

void RawSignalPage::analyse()
{
    if (!rx_ || !rx_->source.isOpen()) return;
    // No busy cursor during a live run: the page is analysed on every refresh and the cursor would flicker
    const bool wait = !liveMode();
    if (wait) QApplication::setOverrideCursor(Qt::WaitCursor);
    done_ = true;
    // ---- the block analysed, in samples: from "Start" ms for "Length" ms, or during a live run the newest "Length"
    // ms while "Newest" is ticked. A live stream only holds its newest samples, so it starts no earlier than those
    const ReceiverSettings& s = rx_->settings;
    const double fs = s.samplingFreq;
    qint64 start = qint64(ui->startSpin->value() * fs / 1000.0);
    const qint64 count = qint64(ui->lengthSpin->value() * fs / 1000.0);
    if (liveMode() && ui->newestCheck->isChecked()) start = rx_->source.numSamples() - count;
    start = std::max(start, rx_->source.oldestSample());
    PlotWidget* tp = ui->timePlot;
    PlotWidget* hp = ui->histPlot;
    PlotWidget* pp = ui->psdPlot;
    DataTable* st_ = ui->statsTable;

    // ---- time domain: the first "Time plot samples" samples of the block against time in microseconds from its
    // start; I and Q for complex input
    const int nt = ui->samplesSpin->value();
    std::vector<float> bi(static_cast<size_t>(nt)), bq(static_cast<size_t>(nt));
    const int got = rx_->source.read(start, nt, bi.data(), bq.data());
    QVector<double> t(got), yi(got), yq(got);
    for (int i = 0; i < got; ++i) { t[i] = i / fs * 1e6; yi[i] = bi[size_t(i)]; yq[i] = bq[size_t(i)]; }
    tp->clear();
    tp->addSeries(rx_->source.isComplex() ? tr("I") : tr("samples"), t, yi, PlotWidget::LinesPoints, ink::blue, 1.0);
    tp->series(0).pointSize = 2;
    if (rx_->source.isComplex()) tp->addSeries(tr("Q"), t, yq, PlotWidget::LinesPoints, ink::red, 1.0);

    // ---- statistics & histogram: share of the samples at each integer level of the (I) values over the whole block
    const RawStats st = analysis::computeStats(rx_->source, start, count);
    QVector<double> hx, hy;
    for (const auto& kv : st.histogram) { hx << kv.first; hy << double(kv.second) / std::max<qint64>(1, st.count); }
    hp->clear();
    hp->addSeries(tr("measured"), hx, hy, PlotWidget::Bars, ink::green);
    // Gaussian density with the measured mean and sigma, from one count below the lowest level to one above the
    // highest, in steps of 1/400 of that range but no finer than 0.05. With levels one count apart, the density at a
    // level is comparable to that level's share in the histogram
    QVector<double> gx, gy;
    const double gaussStep = std::max(0.05, (st.maxV - st.minV) / 400.0);
    if (st.stddev > 0)
        for (double x = st.minV - 1; x <= st.maxV + 1; x += gaussStep) {
            gx << x;
            gy << std::exp(-0.5 * std::pow((x - st.mean) / st.stddev, 2)) / (st.stddev * std::sqrt(2 * kPi));
        }
    hp->addSeries(tr("Gaussian (same mean, sigma)"), gx, gy, PlotWidget::Lines, ink::red, 1.5);

    // ---- statistics table, one row() per value. Noise-like front-end output should look Gaussian: mean near 0,
    // skewness 0, kurtosis 3, few samples at the extreme levels
    st_->beginFill(0);
    auto row = [&](const QString& a, const QString& b, const QString& c = QString()) {
        const int r = st_->rowCount();
        st_->setRowCount(r + 1);
        st_->setText(r, 0, a);
        st_->setText(r, 1, b);
        st_->setText(r, 2, c);
    };
    row(tr("Samples analysed"), QString::number(st.count),
        tr("%1 ms from %2 ms").arg(ui->lengthSpin->value()).arg(double(start) * 1000.0 / fs, 0, 'f', 1));
    row(tr("Mean (DC offset)"), QString::number(st.mean, 'f', 5), tr("should be ~0"));
    row(tr("Standard deviation"), QString::number(st.stddev, 'f', 5), tr("AGC / quantiser loading"));
    row(tr("RMS"), QString::number(st.rms, 'f', 5));
    row(tr("Min / max"), QStringLiteral("%1 / %2").arg(st.minV).arg(st.maxV));
    // Effective bits = log2 of the number of distinct levels in use
    row(tr("Distinct levels"), QString::number(st.distinctLevels), tr("%1 effective bits").arg(st.bitsUsed, 0, 'f', 2));
    row(tr("Samples at extreme levels"), QStringLiteral("%1 %").arg(st.clipFraction * 100, 0, 'f', 3), tr("clipping indicator"));
    // Largest magnitude in units of sigma: how much headroom the quantiser leaves above the noise
    row(tr("Max level / sigma"), QString::number(std::max(std::fabs(st.minV), std::fabs(st.maxV)) / std::max(1e-9, st.stddev), 'f', 2),
        tr("~2.5-3.5 typical for a multi-bit ADC"));
    row(tr("Skewness"), QString::number(st.skewness, 'f', 4), tr("0 for a symmetric distribution"));
    row(tr("Kurtosis"), QString::number(st.kurtosis, 'f', 4), tr("3 for Gaussian noise; deviations indicate interference/clipping"));
    if (st.hasQ) {
        // Complex input: Q statistics, I/Q correlation (0 for balanced quadrature) and the I/Q amplitude ratio (1)
        row(tr("Q mean / sigma"), QStringLiteral("%1 / %2").arg(st.meanQ, 0, 'f', 4).arg(st.stddevQ, 0, 'f', 4));
        row(tr("I/Q correlation"), QString::number(st.iqCorrelation, 'f', 5), tr("quadrature balance"));
        row(tr("I/Q amplitude ratio"), QString::number(st.stddev / std::max(1e-9, st.stddevQ), 'f', 5));
    }
    row(tr("Sampling frequency"), QStringLiteral("%1 MHz").arg(fs / 1e6, 0, 'f', 6));
    row(tr("Intermediate frequency"), QStringLiteral("%1 MHz").arg(s.ifFreq / 1e6, 0, 'f', 6));
    row(tr("Signal at IF"), tr("GPS L1 C/A is ~20 dB below the noise floor"), tr("the PSD shows the front-end filter shape"));

    // ---- PSD: Welch estimate of the block with the chosen FFT size, in dB/Hz relative to one sample unit squared;
    // frequency in MHz (0..fs/2 for real input, -fs/2..fs/2 for complex). Marked: the IF and IF +/- 1.023 MHz, the
    // first nulls of the C/A code spectrum
    const int nfft = ui->fftCombo->currentText().toInt();
    const Psd p = analysis::welchPsd(rx_->source, fs, start, count, nfft);
    pp->clear();
    pp->addSeries(tr("PSD"), toQ(p.freq, 1e-6), toQ(p.powerDb), PlotWidget::Lines, ink::blue, 1.0);
    pp->addVLine(s.ifFreq / 1e6, ink::red, tr("IF"));
    pp->addVLine((s.ifFreq - kCaChipRate) / 1e6, ink::orange, tr("IF-1.023"), Qt::DotLine);
    pp->addVLine((s.ifFreq + kCaChipRate) / 1e6, ink::orange, tr("IF+1.023"), Qt::DotLine);
    row(tr("PSD resolution"), QStringLiteral("%1 kHz").arg(p.resolution / 1e3, 0, 'f', 3), tr("%1 averaged segments").arg(p.segments));
    if (!p.powerDb.empty()) {
        // ---- front-end pass band: smooth the PSD with a moving average over +/- k bins (k about 1/200 of the bins),
        // find its maximum and widen to both sides while within 3 dB of it
        std::vector<double> sm(p.powerDb.size());
        const int k = std::max(1, int(p.powerDb.size() / 200));
        for (size_t i = 0; i < sm.size(); ++i) {
            double a = 0;
            int c = 0;
            for (int j = -k; j <= k; ++j) {
                const int q = int(i) + j;
                if (q >= 0 && q < int(sm.size())) { a += p.powerDb[size_t(q)]; ++c; }
            }
            sm[i] = a / c;
        }
        const size_t im = size_t(std::max_element(sm.begin(), sm.end()) - sm.begin());
        size_t lo = im, hi = im;
        while (lo > 0 && sm[lo] > sm[im] - 3) --lo;
        while (hi + 1 < sm.size() && sm[hi] > sm[im] - 3) ++hi;
        row(tr("Spectrum peak"), QStringLiteral("%1 MHz").arg(p.freq[im] / 1e6, 0, 'f', 3));
        row(tr("3-dB bandwidth (front-end)"), QStringLiteral("%1 MHz").arg((p.freq[hi] - p.freq[lo]) / 1e6, 0, 'f', 3),
            QStringLiteral("%1 - %2 MHz").arg(p.freq[lo] / 1e6, 0, 'f', 3).arg(p.freq[hi] / 1e6, 0, 'f', 3));
    }
    st_->endFill();

    // ---- spectrogram of the same block: "time slices" spectra, each the mean of 4 FFTs of at most 4096 points.
    // x = frequency (MHz), y = time (s from the start of the input), colour = power (dB)
    const Spectrogram sg = analysis::spectrogram(rx_->source, fs, start, count, std::min(nfft, 4096), ui->slicesSpin->value(), 4);
    ui->specPlot->clear();
    ui->specPlot->setHeatmap(QVector<float>(sg.db.begin(), sg.db.end()), sg.nf, sg.nt, sg.f0 / 1e6, sg.f1 / 1e6, sg.t0, sg.t1, tr("dB"));
    ui->specPlot->setTitle(tr("Spectrogram (%1 - %2 s)").arg(sg.t0, 0, 'f', 3).arg(sg.t1, 0, 'f', 3));
    if (wait) QApplication::restoreOverrideCursor();
}

void RawSignalPage::analyseSpectrogram()
{
    if (!rx_ || !rx_->source.isOpen()) return;
    QApplication::setOverrideCursor(Qt::WaitCursor);
    // Everything still readable: the whole file, or what a live stream's buffer holds. Each slice averages 8 FFTs
    // of 2048 points
    const double fs = rx_->settings.samplingFreq;
    const qint64 first = rx_->source.oldestSample();
    const Spectrogram sg = analysis::spectrogram(rx_->source, fs, first, rx_->source.numSamples() - first, 2048, ui->slicesSpin->value(), 8);
    ui->specPlot->clear();
    ui->specPlot->setHeatmap(QVector<float>(sg.db.begin(), sg.db.end()), sg.nf, sg.nt, sg.f0 / 1e6, sg.f1 / 1e6, sg.t0, sg.t1, tr("dB"));
    ui->specPlot->setTitle(tr("Spectrogram of the whole recording"));
    QApplication::restoreOverrideCursor();
}

} // namespace gui
