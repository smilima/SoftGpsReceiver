/// @file GuiUtil.h
/// @brief Base class of the pages, the GUI-thread state shared by MainWindow and the pages, and small GUI helpers.
///
/// PageBase is the base of every tab page (OverviewPage, LivePage, AcquisitionPage, ...). The global state below
/// (readable stage, worker running, live mode) is set by MainWindow and read by the pages, all in the GUI thread, so
/// it needs no locking. The helpers give the pages the same colours, satellite names and number formats everywhere.

#pragma once

#include "core/Receiver.h"

#include <QColor>
#include <QGroupBox>
#include <QLabel>
#include <QSlider>
#include <QSpinBox>
#include <QString>
#include <QVector>
#include <QWidget>
#include <vector>

namespace gui {

class DataTable;
class PlotWidget;
class SkyPlotWidget;

/// Base class of every inspection page. Pages are laid out in Qt Designer
/// (.ui files) and promoted into MainWindow.ui, so they only take a parent;
/// the receiver is attached afterwards with setReceiver(). 'refresh' is called
/// (in the GUI thread) whenever the results it depends on have changed.
///
/// A page reads the receiver's results directly, but only those of stages up to readableStage() (see readable()):
/// during a batch run the worker thread is writing the later ones. MainWindow refreshes a page when its stage()
/// completes, refreshes every page when the recording or the settings change, and in live mode refreshes the page on
/// view after each snapshot. PageBase also remembers the texts of the form, so that clearContents() can put back the
/// empty page.
class PageBase : public QWidget
{
    Q_OBJECT
public:
    /// Creates the page; the subclass builds its form (setupUi) in its own constructor.
    /// @param parent Parent widget (the tab widget of MainWindow.ui).
    explicit PageBase(QWidget* parent = nullptr) : QWidget(parent) {}
    /// Attaches the receiver whose results the page shows, and records the page's texts as the form has them.
    ///
    /// Call once the form is built: clearContents() returns the text on the page to what it is now. Records the
    /// title and axis labels of every PlotWidget, every SkyPlotWidget, the column headers of every DataTable, the
    /// text of every QLabel and the title of every QGroupBox on the page.
    /// @param rx The receiver; owned by MainWindow, which outlives the page.
    void setReceiver(gnss::Receiver* rx);
    /// Brings the page up to date with the receiver's results. Called in the GUI thread whenever the results it
    /// depends on have changed. A page shows only what readable() allows and stays empty otherwise.
    virtual void refresh() = 0;
    /// Stage whose results this page shows (refreshed when that stage completes).
    /// @return A gnss::Receiver::Stage; 0 for a page that shows no stage's results (refreshed only with every page).
    virtual int stage() const = 0;
    /// Forgets everything shown from a recording: plots, tables and epoch selectors, and the labels, group titles, plot
    /// titles and table columns that pages rewrite to describe their data. Follow it with refresh().
    ///
    /// Sky plots lose their satellites and elevation mask; an epoch selector named `epochSpin` (with its slider
    /// `epochSlider`) gets an empty range. Pages override it to clear what they keep themselves, calling this too.
    virtual void clearContents();
    /// While a live run updates the pages they are read-only, unless they are frozen (see MainWindow). A page with
    /// controls that must stay usable meanwhile overrides this to switch off only the rest.
    /// @param on true to let the user work the page's controls; false to switch the page off.
    virtual void setInteractive(bool on) { setEnabled(on); }

protected:
    /// Tells whether the results of a stage may be read now: the receiver is attached and the stage is no later than
    /// readableStage().
    /// @param stage A gnss::Receiver::Stage.
    /// @return true if the page may read that stage's results.
    bool readable(int stage) const;
    gnss::Receiver* rx_ = nullptr;     ///< The receiver whose results the page shows; nullptr until setReceiver().

private:
    /// A plot with the title and axis labels it had in the form.
    struct PlotLabels { PlotWidget* plot; QString title, x, y; };
    /** @var PlotLabels::plot
        The plot. */
    /** @var PlotLabels::title
        Its title in the form. */
    /** @var PlotLabels::x
        Its x-axis label in the form. */
    /** @var PlotLabels::y
        Its y-axis label in the form. */
    /// A table with the column headers it had in the form.
    struct TableColumns { DataTable* table; QStringList headers; };
    /** @var TableColumns::table
        The table. */
    /** @var TableColumns::headers
        Its column headers in the form. */
    /// A label with the text it had in the form.
    struct LabelText { QLabel* label; QString text; };
    /** @var LabelText::label
        The label. */
    /** @var LabelText::text
        Its text in the form. */
    /// A group box with the title it had in the form.
    struct GroupTitle { QGroupBox* group; QString title; };
    /** @var GroupTitle::group
        The group box. */
    /** @var GroupTitle::title
        Its title in the form. */
    QVector<PlotLabels> plotLabels_;        ///< Every plot of the page, recorded by setReceiver().
    /// Every sky plot of the page, recorded by setReceiver(). Kept, rather than found when clearing, because a plot
    /// open in a window of its own (PopOutWindow) is no longer a child of the page.
    QVector<SkyPlotWidget*> skyPlots_;
    QVector<TableColumns> tableColumns_;    ///< Every table of the page, recorded by setReceiver().
    QVector<LabelText> labelTexts_;         ///< Every label of the page, recorded by setReceiver().
    QVector<GroupTitle> groupTitles_;       ///< Every group box of the page, recorded by setReceiver().
};

/// Returns the highest pipeline stage whose results may be read from the GUI thread.
/// Only ever touched from the GUI thread (see MainWindow).
/// @return A gnss::Receiver::Stage (0 = none).
int readableStage();
/// Sets the highest readable stage. MainWindow lowers it before a batch run rewrites stages, raises it as each stage
/// completes, and in live mode sets it to the stage of each snapshot shown.
/// @param s A gnss::Receiver::Stage.
void setReadableStage(int s);
/// True while a processing stage runs on the worker thread.
/// Pages use it to hold back the reason for a missing position solution until the run has ended.
/// @return true between MainWindow::startRun() and the end of the run.
bool workerRunning();
/// Sets whether a batch run is going on (MainWindow only).
/// @param on true when the worker thread starts, false once it has finished.
void setWorkerRunning(bool on);
/// True while the receiver runs on a live stream and the pages show its latest snapshot.
/// Pages then keep a selected epoch or row at the newest data and show the newest samples.
/// @return true from MainWindow::startLive() until the live run has ended.
bool liveMode();
/// Sets live mode (MainWindow only).
/// @param on true when a live run starts, false when it has ended.
void setLiveMode(bool on);

/// Returns a colour of a fixed palette for the i-th series of a plot: the ten "tab10" colours of matplotlib, then
/// navy and olive. Wraps round after twelve; any integer, negative too, is accepted.
/// @param i Series index.
/// @return The colour.
QColor seriesColor(int i);
/// Returns the colour of a satellite, the same on every page: hue (47 x id) mod 360 degrees, so consecutive ids
/// are 47 degrees of hue apart, at saturation and value 200 of 255.
/// @param prn Satellite id (GPS PRN, 100 + Galileo SVID, or a GLONASS id).
/// @return The colour.
QColor prnColor(int prn);
/// Satellite label for tables and plots: the number for a GPS PRN, "E30" for Galileo, "R-7" or "R+6" (the frequency
/// channel) for GLONASS.
/// @param id Satellite id (see core/Constants.h).
/// @return The short label.
QString satLabel(int id);
/// Name of the satellite's system: "GPS", "Galileo" or "GLONASS".
/// @param id Satellite id.
/// @return The system name.
QString satSystem(int id);
/// Name that says which system it is: "GPS PRN 3", "Galileo E30", "GLONASS R+1".
/// @param id Satellite id.
/// @return The full name.
QString satFullName(int id);
/// Position on a per-satellite bar chart: GPS at its PRN, Galileo after a gap (E01 at 36), GLONASS channels -7..+6
/// at 73..86.
/// @param id Satellite id.
/// @return The x position on the chart.
double satAxis(int id);
/// Tick text of such a chart: the PRN for GPS, "E05" for Galileo, "R-3" for GLONASS, nothing in the gaps.
/// Given to PlotWidget::setXTickText() by the pages with such charts.
/// @param x Position on the axis; only whole numbers get a text.
/// @return The tick text, or an empty string.
QString satAxisText(double x);
/// Background colour marking something good (pale green), mostly in table cells.
QColor goodColor();
/// Background colour marking something bad (pale red), mostly in table cells.
QColor badColor();
/// Background colour marking something that needs attention (pale yellow).
QColor warnColor();
/// Background colour for something neither good nor bad (light grey).
QColor neutralColor();

/// Converts a vector of numbers to the QVector<double> PlotWidget takes, as v[i] * scale + offset.
/// @param v The values; any type convertible to double.
/// @param scale Factor applied to every value (e.g. a unit conversion).
/// @param offset Added after scaling.
/// @return The converted values.
template <typename T>
QVector<double> toQ(const std::vector<T>& v, double scale = 1.0, double offset = 0.0)
{
    QVector<double> r(int(v.size()));
    for (int i = 0; i < int(v.size()); ++i) r[i] = double(v[size_t(i)]) * scale + offset;
    return r;
}

/// Returns the values i * scale + offset for i = 0 .. n-1, e.g. the time axis of a series sampled at a fixed rate.
/// @param n Number of values.
/// @param scale Step between values.
/// @param offset First value.
/// @return The n values.
QVector<double> range(int n, double scale = 1.0, double offset = 0.0);
/// Formats a number with a fixed number of decimals; "-" for NaN or infinity.
/// @param v The value.
/// @param prec Decimals.
/// @return The text.
QString fmt(double v, int prec);
/// Formats a number with prec significant digits, in scientific notation when that is shorter ('g' format); "-" for
/// NaN or infinity. No caller in the tree at present.
/// @param v The value.
/// @param prec Significant digits.
/// @return The text.
QString fmtSci(double v, int prec = 6);
/// Converts an angle in radians to degrees, as text with prec decimals. No caller in the tree at present.
/// @param rad The angle in radians.
/// @param prec Decimals.
/// @return The text, in degrees.
QString deg(double rad, int prec = 6);

/// Puts a widget in a new group box with the given title and 4-pixel margins. No caller in the tree at present.
/// @param title Group box title.
/// @param content Widget to put inside; the group box becomes its parent.
/// @return The new group box, without a parent.
QGroupBox* group(const QString& title, QWidget* content);
/// Returns a new label for a value, showing "-" until set, whose text can be selected with the mouse.
/// No caller in the tree at present.
/// @return The new label, without a parent.
QLabel* valueLabel();
/// Name of a tracking channel for selectors and plot titles: "Ch 3 - PRN 7".
/// @param ch The channel.
/// @return The text.
QString channelLabel(const gnss::TrackingChannel& ch);
/// Sets the range of an epoch selector to 0 .. count-1. In live mode a selector left at the newest epoch stays there.
/// @param spin The selector's spin box.
/// @param slider The slider that goes with it; must not be nullptr.
/// @param count Number of epochs; 0 leaves a range of 0 .. 0 (Qt raises a maximum below the minimum to it).
void setEpochRange(QSpinBox* spin, QSlider* slider, int count);

} // namespace gui
