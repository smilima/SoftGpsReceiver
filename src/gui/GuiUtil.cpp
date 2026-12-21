/// @file GuiUtil.cpp
/// @brief PageBase's record and restore of the empty form, the GUI-thread global state and the GUI helpers.
///
/// The global state (readable stage, worker running, live mode) is a set of file-local variables behind the
/// functions declared in GuiUtil.h. They are plain variables, not atomics: only the GUI thread reads or writes them.

#include "GuiUtil.h"
#include "DataTable.h"
#include "PlotWidget.h"
#include "PopOutWindow.h"
#include "SkyPlotWidget.h"
#include "core/Constants.h"

#include <QApplication>
#include <QComboBox>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace gui {

/// Highest gnss::Receiver::Stage the pages may read (readableStage()); GUI thread only.
static int g_readableStage = 0;

/// A batch run is going on (workerRunning()); GUI thread only.
static bool g_workerRunning = false;

int readableStage() { return g_readableStage; }
void setReadableStage(int s) { g_readableStage = s; }
bool workerRunning() { return g_workerRunning; }
void setWorkerRunning(bool on) { g_workerRunning = on; }

/// A live run is going on (liveMode()); GUI thread only.
static bool g_liveMode = false;

bool liveMode() { return g_liveMode; }
void setLiveMode(bool on) { g_liveMode = on; }

bool PageBase::readable(int stage) const { return rx_ && g_readableStage >= stage; }

void PageBase::setReceiver(gnss::Receiver* rx)
{
    rx_ = rx;
    // Record the form's texts. findChildren() searches the whole page, sub-tabs included.
    for (PlotWidget* p : findChildren<PlotWidget*>()) plotLabels_.push_back({p, p->title(), p->xLabel(), p->yLabel()});
    skyPlots_ = findChildren<SkyPlotWidget*>().toVector();
    for (DataTable* t : findChildren<DataTable*>()) {
        QStringList headers;                // a column without a header item counts as empty
        for (int c = 0; c < t->columnCount(); ++c)
            headers << (t->horizontalHeaderItem(c) ? t->horizontalHeaderItem(c)->text() : QString());
        tableColumns_.push_back({t, headers});
    }
    for (QLabel* l : findChildren<QLabel*>()) labelTexts_.push_back({l, l->text()});
    for (QGroupBox* g : findChildren<QGroupBox*>()) groupTitles_.push_back({g, g->title()});
}

void PageBase::clearContents()
{
    for (const PlotLabels& l : plotLabels_) {
        l.plot->clear();
        l.plot->setLabels(l.title, l.x, l.y);
    }
    // Tables keep no rows and get back the columns of the form
    for (const TableColumns& c : tableColumns_) {
        c.table->beginFill(0);
        c.table->setColumns(c.headers);
        c.table->endFill();
        c.table->forgetScroll();
    }
    // Sky plots have no texts to restore, only satellites, tracks and the mask to drop
    for (SkyPlotWidget* s : skyPlots_) {
        s->setData({}, {});
        s->setElevationMask(0);
    }
    for (const LabelText& l : labelTexts_) l.label->setText(l.text);
    for (const GroupTitle& g : groupTitles_) g.group->setTitle(g.title);
    setEpochs({});
}

bool PageBase::onView() const
{
    bool view = isVisible();
    for (const PlotLabels& l : plotLabels_) view = view || PopOutWindow::of(l.plot);
    for (const SkyPlotWidget* s : skyPlots_) view = view || PopOutWindow::of(s);
    return view;
}

void PageBase::setPlotsLocked(bool on)
{
    // The recorded plots, not the page's children: one in a window of its own is no longer a child
    for (const PlotLabels& l : plotLabels_) l.plot->setLocked(on);
}

void PageBase::setEpochs(const std::vector<gnss::NavSolution>& sols)
{
    // By their object names in the .ui form
    auto* spin = findChild<QSpinBox*>(QStringLiteral("epochSpin"));
    auto* slider = findChild<QSlider*>(QStringLiteral("epochSlider"));
    if (!spin || !slider) return;
    const int last = std::max(0, int(sols.size()) - 1);
    const int old = spin->value();
    int value = std::min(old, last);
    if (g_liveMode && !sols.empty()) {
        if (epochFixes_.isEmpty() || old >= spin->maximum()) {
            value = last;                                   // the first fixes, or at the newest one: stay there
        } else if (old < epochFixes_.size()) {
            // The first fix not older than the one selected. The indices grow along the list.
            const auto it = std::lower_bound(sols.begin(), sols.end(), epochFixes_[old],
                                             [](const gnss::NavSolution& s, int index) { return s.index < index; });
            value = std::min(int(it - sols.begin()), last);
        }
    }
    epochFixes_.resize(int(sols.size()));
    for (int i = 0; i < epochFixes_.size(); ++i) epochFixes_[i] = sols[size_t(i)].index;

    const QSignalBlocker a(spin), b(slider);
    const bool typing = isHalfTyped(spin);
    spin->setRange(0, last);
    if (!typing && spin->value() != value) spin->setValue(value);
    slider->setRange(0, last);
    slider->setValue(spin->value());
}

QColor seriesColor(int i)
{
    // The colours in the order that keeps neighbours apart, then navy and olive
    static const QColor c[] = {ink::blue, ink::orange, ink::aqua, ink::yellow, ink::magenta, ink::green, ink::violet,
                               ink::red, ink::brown, ink::grey, QColor(0, 0, 128), QColor(128, 128, 0)};
    const int n = int(sizeof(c) / sizeof(c[0]));
    return c[((i % n) + n) % n];      // the C++ remainder of a negative i is negative: brought into 0 .. n-1
}

QColor prnColor(int prn)
{
    return QColor::fromHsv((prn * 47) % 360, 200, 200);     // hue in degrees, saturation and value out of 255
}

QString satLabel(int id)
{
    // satName() gives "E30" and "R-7"; for GPS it gives "PRN 3", so GPS takes the bare number
    return gnss::isGalileo(id) || gnss::isGlonass(id) ? gnss::satName(id) : QString::number(id);
}

QString satSystem(int id)
{
    return gnss::isGlonass(id) ? QStringLiteral("GLONASS") : gnss::isGalileo(id) ? QStringLiteral("Galileo") : QStringLiteral("GPS");
}
QString satFullName(int id)
{
    return satSystem(id) + QLatin1Char(' ') + gnss::satName(id);
}
double satAxis(int id)
{
    if (gnss::isGlonass(id)) return 80.0 + gnss::svidOf(id);        // channels -7..+6 at 73..86
    return gnss::isGalileo(id) ? 35.0 + gnss::svidOf(id) : double(id);   // E01..E36 at 36..71, PRN 1..32 at 1..32
}
QString satAxisText(double x)
{
    // The inverse of satAxis(): only whole positions name a satellite
    const int n = int(std::lround(x));
    if (std::fabs(x - n) > 1e-6) return QString();
    if (n >= 73 && n <= 86) return gnss::satName(gnss::glonassId(n - 80));
    if (n >= 36 && n <= 71) return gnss::satName(gnss::kGalileoIdBase + n - 35);
    return n >= 1 && n <= 32 ? QString::number(n) : QString();
}

QColor goodColor() { return QColor(170, 230, 170); }
QColor badColor() { return QColor(245, 170, 170); }
QColor warnColor() { return QColor(250, 225, 150); }
QColor neutralColor() { return QColor(225, 225, 225); }

QVector<double> range(int n, double scale, double offset)
{
    QVector<double> r(n);
    for (int i = 0; i < n; ++i) r[i] = i * scale + offset;
    return r;
}

QString fmt(double v, int prec)
{
    if (!std::isfinite(v)) return QStringLiteral("-");
    return QString::number(v, 'f', prec);
}

QString fmtSci(double v, int prec)
{
    if (!std::isfinite(v)) return QStringLiteral("-");
    return QString::number(v, 'g', prec);
}

QString deg(double rad, int prec)
{
    return QString::number(rad * 180.0 / gnss::kPi, 'f', prec);
}

QGroupBox* group(const QString& title, QWidget* content)
{
    auto* g = new QGroupBox(title);
    auto* l = new QVBoxLayout(g);
    l->setContentsMargins(4, 4, 4, 4);
    l->addWidget(content);
    return g;
}

QLabel* valueLabel()
{
    auto* l = new QLabel(QStringLiteral("-"));
    l->setTextInteractionFlags(Qt::TextSelectableByMouse);
    return l;
}

bool isHalfTyped(const QSpinBox* spin)
{
    bool number = false;
    const int typed = spin->locale().toInt(spin->cleanText(), &number);
    return spin->hasFocus() && (!number || typed != spin->value());
}

bool fillCombo(QComboBox* combo, const QVector<ComboItem>& items)
{
    bool same = combo->count() == items.size();
    for (int i = 0; same && i < items.size(); ++i)
        same = combo->itemText(i) == items[i].text && combo->itemData(i) == items[i].data;
    if (same) return false;
    // The open list is a popup window that belongs to the selector
    for (QWidget* w = QApplication::activePopupWidget(); w; w = w->parentWidget()) {
        if (w != combo) continue;
        if (!items.isEmpty()) return false;
        combo->hidePopup();
        break;
    }
    const QVariant chosen = combo->currentData();
    const int old = combo->currentIndex();
    const QSignalBlocker block(combo);
    combo->clear();
    for (const ComboItem& i : items) combo->addItem(i.text, i.data);
    int now = chosen.isValid() ? combo->findData(chosen) : -1;
    if (now < 0) now = std::min(std::max(old, 0), combo->count() - 1);      // -1 for an empty list
    combo->setCurrentIndex(now);
    return combo->currentData() != chosen;
}

QString channelLabel(const gnss::TrackingChannel& ch)
{
    return QStringLiteral("Ch %1 - %2").arg(ch.channel).arg(gnss::satName(ch.prn));
}

} // namespace gui
