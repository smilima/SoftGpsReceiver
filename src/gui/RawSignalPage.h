/// @file RawSignalPage.h
/// @brief The Raw signal tab: time samples, histogram, statistics, power spectrum and spectrogram of the input.
///
/// RawSignalPage looks at the samples themselves, before any GNSS processing, to check the front end: whether the
/// ADC levels are used well (histogram, clipping, effective bits), whether there is a DC offset or I/Q imbalance, and
/// where the front-end filter puts the signal band (Welch PSD, spectrogram). It reads the Receiver's SignalSource with
/// the analysis functions of core/SignalAnalysis.h, in the GUI thread.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class RawSignalPage; }
QT_END_NAMESPACE

namespace gui {

/// Front-end check of the raw samples of the open recording or live stream.
///
/// Layout (RawSignalPage.ui): a row of controls (start of the analysed block in ms, "Newest", its length in ms, samples
/// in the time plot, FFT size, Analyse, spectrogram time slices, "Spectrogram of whole file"), then a splitter with four plots
/// (timePlot, histPlot, psdPlot, specPlot) on the left and the statistics table on the right. The analysis reads the
/// file synchronously, so it runs only when the user asks for it, when the page is first shown for a file, and on
/// every refresh during a live run while the page is on view and shows the newest samples. Choosing a start during a
/// live run unticks "Newest" and holds the page on that block.
class RawSignalPage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the statistics table columns and connects the two buttons.
    /// @param parent Owning widget (MainWindow's tab), or nullptr.
    explicit RawSignalPage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~RawSignalPage() override;
    /// Limits the start spin box to the samples that can be read (placeStart()) and, while the page is on view,
    /// analyses the input if this file or the chosen start has not been analysed yet, or always while a live run's
    /// newest samples are shown.
    void refresh() override;
    /// Returns the stage whose results the page shows.
    /// @return 0: the page needs only an open input, no processing stage.
    int stage() const override { return 0; }
    /// Clears the plots and table (PageBase) and forgets which file was analysed, so the next showing analyses again.
    void clearContents() override;

protected:
    /// Analyses the open input the first time the page becomes visible after a file was opened.
    /// @param e Qt show event, passed on to the base class.
    void showEvent(QShowEvent* e) override;

private slots:
    /// Analyses one block of samples and redraws all four plots and the statistics table. The block starts at the
    /// "Start" spin box (ms) and lasts "Length" ms; during a live run it is the newest "Length" ms while "Newest" is
    /// ticked, and never starts before the oldest sample still in the buffer. Triggered by the Analyse button, refresh() and showEvent().
    void analyse();
    /// Redraws only the spectrogram, over the whole recording (or all the samples a live stream still holds), with
    /// 2048-point FFTs averaged 8 at a time per slice. Triggered by the "Spectrogram of whole file" button.
    void analyseSpectrogram();

private:
    /// Sets the range of the start spin box to what can be read, and during a live run its value to the start of the
    /// newest block while "Newest" is ticked and the spin box is not being edited. Emits nothing.
    void placeStart();
    bool startFollowed_ = false;   ///< A live run has moved the start spin box since the last clearContents().
    Ui::RawSignalPage* ui;   ///< Widgets of the Designer form, owned (deleted in the destructor).
    bool done_ = false;      ///< The current file has been analysed once, so refresh() need not do it again.
    QString lastFile_;       ///< File name the analysis belongs to; a different one in the settings resets done_.
};

} // namespace gui
