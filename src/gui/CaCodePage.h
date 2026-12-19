/// @file CaCodePage.h
/// @brief The C/A codes tab: the GPS L1 C/A Gold codes, their generation and correlation properties.
///
/// CaCodePage is a teaching and verification page that needs no recording: it generates the 32 GPS C/A codes with
/// gnss::CaCode, checks them against IS-GPS-200 Table 3-Ia, and plots one code's chips, its autocorrelation, its
/// cross-correlation with a second code, its correlation peak as the receiver samples it and its power spectrum. Only
/// the last two use the Receiver: its sampling frequency and early/late spacing. GUI thread only.

#pragma once

#include "GuiUtil.h"

QT_BEGIN_NAMESPACE
namespace Ui { class CaCodePage; }
QT_END_NAMESPACE

namespace gui {

/// Properties of the GPS C/A codes, independent of any recording.
///
/// Layout (CaCodePage.ui): spin boxes for the PRN shown, the PRN it is cross-correlated with and the number of chips
/// shown, five plots (sequencePlot, autoPlot, crossPlot, trianglePlot, spectrumPlot) and a table of all 32 PRNs
/// (codeTable). Clicking a table row shows that PRN in the plots.
class CaCodePage : public PageBase
{
    Q_OBJECT
public:
    /// Builds the form, sets the table columns and connects the table and the spin boxes.
    /// @param parent Owning widget (MainWindow's tab), or nullptr.
    explicit CaCodePage(QWidget* parent = nullptr);
    /// Deletes the form.
    ~CaCodePage() override;
    /// Builds the code table the first time, then redraws the plots (the sampled correlation peak and spectrum
    /// depend on the sampling frequency in the settings).
    void refresh() override;
    /// Returns the stage whose results the page shows.
    /// @return 0: the page needs no processing stage.
    int stage() const override { return 0; }
    /// Does nothing: the codes do not come from a recording, so the plots and table stay when one is closed.
    void clearContents() override {}

private slots:
    /// Redraws the five plots for the PRNs and chip count in the spin boxes. Triggered by any of the three spin boxes
    /// and by refresh().
    void updatePlots();

private:
    /// Fills the table of all 32 PRNs: G2 taps and delay, first ten chips in octal against IS-GPS-200 Table 3-Ia, the
    /// tap and delay generation methods compared, the balance of ones and zeros, and the largest autocorrelation
    /// sidelobe and cross-correlation of each code (from FFT circular correlations of all pairs). Runs once.
    void buildTable();
    Ui::CaCodePage* ui;          ///< Widgets of the Designer form, owned (deleted in the destructor).
    bool tableBuilt_ = false;    ///< buildTable() has run; the table depends on nothing that changes.
};

} // namespace gui
