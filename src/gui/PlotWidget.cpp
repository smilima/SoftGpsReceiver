/// @file PlotWidget.cpp
/// @brief Implementation of PlotWidget: automatic scaling, tick choice, drawing with decimation, mouse handling.
///
/// Everything is drawn with QPainter in paintEvent(). Large series stay fast because only the visible index range
/// of a sorted series is drawn (found by binary search), and with more than three points per pixel column each
/// column is drawn as its first, minimum, maximum and last value, which draws the same envelope as every point.
/// The heat map is rendered into an image with no more pixels than cells or screen pixels in view, each pixel
/// taking the largest cell it covers (max pooling).

#include "PlotWidget.h"
#include "Theme.h"
#include "PopOutWindow.h"

#include <QApplication>
#include <QClipboard>
#include <QFile>
#include <QFileDialog>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QTextStream>
#include <QWheelEvent>

#include <algorithm>
#include <climits>
#include <cmath>
#include <limits>
#include <vector>

namespace gui {

namespace {

/// Returns the i-th colour of the default series palette, wrapping after ten.
/// @param i Series index, 0 or more.
/// @return The colour.
QColor defaultColor(int i)
{
    static const QColor c[] = {ink::blue,  ink::orange, ink::aqua, ink::yellow, ink::magenta,
                               ink::green, ink::violet, ink::red,  ink::brown,  ink::grey};
    return c[i % 10];
}

/// Clamps a pixel coordinate to +/-1e6 pixels, far outside any widget, so that QPainter is not given huge
/// coordinates when a point lies far outside a zoomed-in view.
/// @param v Pixel coordinate.
/// @return The clamped coordinate.
inline double clampPx(double v) { return std::clamp(v, -1.0e6, 1.0e6); }

/// Formats a number with 9 significant digits, for the hover read-out and the CSV export.
/// @param v The value.
/// @return The text.
QString num(double v) { return QString::number(v, 'g', 9); }

/// Keep a view the user zoomed or panned to when a plot is refilled (setKeepUserView()). One flag for every plot,
/// set by MainWindow for a live run; GUI thread only.
bool g_keepUserView = false;

} // namespace

void PlotWidget::setKeepUserView(bool on)
{
    g_keepUserView = on;
}

void PlotWidget::setLocked(bool on)
{
    if (locked_ == on) return;
    locked_ = on;
    drag_ = None;           // a box zoom under way would otherwise go through on release
    update();
}

PlotWidget::PlotWidget(QWidget* parent) : QWidget(parent)
{
    setMouseTracking(true);   // move events without a button too, for the hover read-out
    setFocusPolicy(Qt::ClickFocus);
}

void PlotWidget::clear()
{
    series_.clear();
    lines_.clear();
    circles_.clear();
    texts_.clear();
    spans_.clear();
    hz_ = QVector<float>();    // a clear() keeps the memory (Qt 6); assigning an empty vector frees it
    hnx_ = hny_ = 0;
    // Live updates refill the plots at every snapshot: a view the user chose stays
    if (g_keepUserView && userView_) {
        invalidate();
        return;
    }
    // Otherwise forget the view: the next add or paint fits it to the new data
    userView_ = false;
    hasView_ = false;
    invalidate();
}

bool PlotWidget::isEmpty() const
{
    return hz_.isEmpty() && lines_.empty() && circles_.empty() && texts_.empty() && spans_.empty()
           && std::all_of(series_.begin(), series_.end(), [](const Series& s) { return s.x.isEmpty(); });
}

int PlotWidget::addSeries(const QString& name, const QVector<double>& x, const QVector<double>& y, Style style,
                          const QColor& color, double width)
{
    Series s;
    s.name = name;
    // Only points that have both coordinates
    const int n = std::min(x.size(), y.size());
    s.x = x.mid(0, n);
    s.y = y.mid(0, n);
    s.style = style;
    s.color = color.isValid() ? color : defaultColor(int(series_.size()));
    s.width = width;
    // Increasing x allows the binary searches and the decimation in drawSeries() and hoverText()
    s.sorted = std::is_sorted(s.x.begin(), s.x.end());
    series_.push_back(s);
    autoScale();
    return int(series_.size()) - 1;
}

void PlotWidget::addVLine(double x, const QColor& c, const QString& label, Qt::PenStyle s)
{
    lines_.push_back({true, x, c, label, s});
    invalidate();
}

void PlotWidget::addHLine(double y, const QColor& c, const QString& label, Qt::PenStyle s)
{
    lines_.push_back({false, y, c, label, s});
    invalidate();
}

void PlotWidget::addCircle(double cx, double cy, double r, const QColor& c, const QString& label)
{
    circles_.push_back({cx, cy, r, c, label});
    autoScale();
}

void PlotWidget::addText(double x, double y, const QString& text, const QColor& c)
{
    texts_.push_back({x, y, text, c.isValid() ? c : QColor(ink::black)});
    invalidate();
}

void PlotWidget::addSpan(double x0, double x1, const QColor& c)
{
    spans_.push_back({x0, x1, c});
    invalidate();
}

void PlotWidget::setHeatmap(const QVector<float>& z, int nx, int ny, double x0, double x1, double y0, double y1,
                            const QString& zLabel, bool logScale)
{
    hz_ = z;
    hnx_ = nx;
    hny_ = ny;
    hx0_ = x0; hx1_ = x1; hy0_ = y0; hy1_ = y1;
    hLabel_ = zLabel;
    hlog_ = logScale;
    // Range of the finite values: the ends of the colour scale. A constant map gets a range of 1.
    hmin_ = std::numeric_limits<float>::max();
    hmax_ = -std::numeric_limits<float>::max();
    for (float v : hz_)
        if (std::isfinite(v)) { hmin_ = std::min(hmin_, v); hmax_ = std::max(hmax_, v); }
    if (hmax_ <= hmin_) hmax_ = hmin_ + 1;
    autoScale();
}

void PlotWidget::dataBounds(double& x0, double& x1, double& y0, double& y1) const
{
    // Start from an empty extent (min above max) and widen it
    x0 = y0 = std::numeric_limits<double>::max();
    x1 = y1 = -std::numeric_limits<double>::max();
    for (const Series& s : series_) {
        for (int i = 0; i < s.x.size(); ++i) {
            const double x = s.x[i], y = s.y[i];
            if (!std::isfinite(x) || !std::isfinite(y)) continue;
            x0 = std::min(x0, x); x1 = std::max(x1, x);
            y0 = std::min(y0, y); y1 = std::max(y1, y);
        }
        // Bars and sticks rise from y = 0, which must be in view; bars also need room for their width at both ends
        if (s.style == Bars || s.style == Sticks) { y0 = std::min(y0, 0.0); y1 = std::max(y1, 0.0); }
        if (s.style == Bars && !s.x.isEmpty()) { x0 -= 0.6; x1 += 0.6; }
    }
    for (const Circle& c : circles_) {
        x0 = std::min(x0, c.cx - c.r); x1 = std::max(x1, c.cx + c.r);
        y0 = std::min(y0, c.cy - c.r); y1 = std::max(y1, c.cy + c.r);
    }
    if (!hz_.isEmpty()) {
        x0 = std::min(x0, hx0_); x1 = std::max(x1, hx1_);
        y0 = std::min(y0, hy0_); y1 = std::max(y1, hy1_);
    }
    // Nothing finite to show: a default extent
    if (x0 > x1) { x0 = 0; x1 = 1; }
    if (y0 > y1) { y0 = 0; y1 = 1; }
}

void PlotWidget::autoScale()
{
    if (g_keepUserView && userView_) {
        invalidate();
        return;
    }
    // During a live run a view the user chose is kept (above); otherwise fit the data
    double x0, x1, y0, y1;
    dataBounds(x0, x1, y0, y1);
    // A heat map alone fills the frame exactly; anything else gets a margin: 2 % of the range on each side of x,
    // 6 % on y. A fixed range replaces the data range; the zero line is added before the margin.
    const bool heatOnly = !hz_.isEmpty() && series_.empty();
    if (fixX_) { x0 = fx0_; x1 = fx1_; }
    else if (!heatOnly) {
        const double p = (x1 - x0) * 0.02;
        x0 -= p; x1 += p;
    }
    if (yZero_) { y0 = std::min(y0, 0.0); y1 = std::max(y1, 0.0); }
    if (fixY_) { y0 = fy0_; y1 = fy1_; }
    else if (!heatOnly) {
        const double p = (y1 - y0) * 0.06;
        y0 -= p; y1 += p;
    }
    // A range of (nearly) zero width, as for constant data, is widened: x by 0.5 each side, y by 1 % of its value
    // but at least 0.5
    if (x1 - x0 < 1e-12 * std::max(1.0, std::fabs(x0))) { x0 -= 0.5; x1 += 0.5; }
    if (y1 - y0 < 1e-12 * std::max(1.0, std::fabs(y0))) {
        const double d = std::max(0.5, std::fabs(y0) * 0.01);
        y0 -= d; y1 += d;
    }
    vx0_ = x0; vx1_ = x1; vy0_ = y0; vy1_ = y1;
    hasView_ = true;
    applyAspect();
    invalidate();
}

void PlotWidget::setView(double x0, double x1, double y0, double y1)
{
    if (x1 > x0) { vx0_ = x0; vx1_ = x1; }
    if (y1 > y0) { vy0_ = y0; vy1_ = y1; }
    applyAspect();
    invalidate();
}

void PlotWidget::setXView(double x0, double x1)
{
    if (!(x1 > x0)) return;   // also rejects NaN
    userView_ = true;
    vx0_ = x0;
    vx1_ = x1;
    invalidate();
}

void PlotWidget::applyAspect()
{
    if (!aspect_) return;
    const QRect r = plotRect();
    if (r.width() <= 0 || r.height() <= 0) return;
    // Data units per pixel on each axis. The larger applies to both, widening the other range about its centre.
    const double ux = (vx1_ - vx0_) / r.width();
    const double uy = (vy1_ - vy0_) / r.height();
    const double u = std::max(ux, uy);
    const double cx = 0.5 * (vx0_ + vx1_), cy = 0.5 * (vy0_ + vy1_);
    vx0_ = cx - u * r.width() / 2; vx1_ = cx + u * r.width() / 2;
    vy0_ = cy - u * r.height() / 2; vy1_ = cy + u * r.height() / 2;
}

QVector<double> PlotWidget::ticks(double a, double b, int approx, double* step)
{
    QVector<double> t;
    *step = 1;
    if (!(b > a) || !std::isfinite(a) || !std::isfinite(b)) return t;
    // Raw step for 'approx' ticks, rounded to 1, 2, 5 or 10 times its power of ten (mantissa below 1.5 -> 1,
    // below 3 -> 2, below 7 -> 5, else 10)
    const double raw = (b - a) / std::max(1, approx);
    const double mag = std::pow(10.0, std::floor(std::log10(raw)));
    const double nrm = raw / mag;
    const double st = (nrm < 1.5 ? 1 : nrm < 3 ? 2 : nrm < 7 ? 5 : 10) * mag;
    *step = st;
    // The multiples of the step inside [a, b], at most 200. A tolerance of 1e-9 step keeps an end tick that rounding
    // pushed out, and rounding noise around zero is shown as 0.
    const double first = std::ceil(a / st) * st;
    for (int i = 0; i < 200; ++i) {
        double v = first + i * st;
        if (v > b + st * 1e-9) break;
        if (std::fabs(v) < st * 1e-9) v = 0;
        t.append(v);
    }
    return t;
}

QString PlotWidget::tickLabel(double v, double step)
{
    // Very large values, or tiny ones with a tiny step, in 'g' format
    if (std::fabs(v) >= 1e9 || (std::fabs(v) > 0 && std::fabs(v) < 1e-5 && step < 1e-5))
        return QString::number(v, 'g', 6);
    // As many decimals as the step needs (0.5 -> 1, 0.05 -> 2, 10 -> 0); more than 9 falls back to the 'g' format
    const int dec = std::max(0, int(std::ceil(-std::log10(step) - 1e-9)));
    if (dec > 9) return QString::number(v, 'g', 6);
    return QString::number(v, 'f', dec);
}

QRect PlotWidget::plotRect() const
{
    const QFontMetrics fm(font());
    double st;
    // Left margin: the widest y tick label of the view, 10 px, and a line for the rotated y label. The ticks are
    // counted on the widget height here (one per 45 px) but on the frame height in drawAxes(), so the two can differ.
    const QVector<double> yt = ticks(vy0_, vy1_, std::max(3, height() / 45), &st);
    int lw = fm.horizontalAdvance(QStringLiteral("0.0"));
    for (double v : yt) lw = std::max(lw, fm.horizontalAdvance(tickLabel(v, st)));
    const int left = lw + 14 + (yLabel_.isEmpty() ? 0 : fm.height() + 4);
    // Top: the title line; bottom: the tick labels and the x label; right: 16 px, or 112 px for the colour bar and its
    // labels. The frame keeps at least 10 x 10 pixels.
    const int top = title_.isEmpty() ? 10 : fm.height() + 14;
    const int bottom = fm.height() + 11 + (xLabel_.isEmpty() ? 0 : fm.height() + 2);
    const int right = hz_.isEmpty() ? 16 : 112;
    return QRect(left, top, std::max(10, width() - left - right), std::max(10, height() - top - bottom));
}

QPointF PlotWidget::toPx(double x, double y) const
{
    const QRect r = plotRect();
    // Linear map of the view onto the frame; y grows upwards on screen
    return QPointF(clampPx(r.left() + (x - vx0_) / (vx1_ - vx0_) * r.width()),
                   clampPx(r.bottom() - (y - vy0_) / (vy1_ - vy0_) * r.height()));
}

QPointF PlotWidget::toData(const QPointF& p) const
{
    const QRect r = plotRect();
    return QPointF(vx0_ + (p.x() - r.left()) / r.width() * (vx1_ - vx0_),
                   vy0_ + (r.bottom() - p.y()) / r.height() * (vy1_ - vy0_));
}

QColor PlotWidget::colormap(double t) const
{
    // Six anchor colours (dark violet, blue, teal, green, orange, red), linear in between: t picks one of the five
    // intervals (i) and the fraction across it (f)
    static const int anchors[6][3] = {{48, 18, 59}, {50, 101, 212}, {30, 186, 171}, {140, 222, 60}, {250, 186, 40}, {200, 30, 20}};
    t = std::clamp(t, 0.0, 1.0) * 5.0;
    const int i = std::min(4, int(t));
    const double f = t - i;
    return QColor(int(anchors[i][0] + f * (anchors[i + 1][0] - anchors[i][0])),
                  int(anchors[i][1] + f * (anchors[i + 1][1] - anchors[i][1])),
                  int(anchors[i][2] + f * (anchors[i + 1][2] - anchors[i][2])));
}

void PlotWidget::drawHeatmap(QPainter& p, const QRect& r) const
{
    if (hz_.isEmpty() || hnx_ <= 0 || hny_ <= 0) return;
    // Cell size in data units, and the cells in view: columns c0 .. c1-1, rows r0 .. r1-1
    const double dx = (hx1_ - hx0_) / hnx_, dy = (hy1_ - hy0_) / hny_;
    const int c0 = std::clamp(int(std::floor((vx0_ - hx0_) / dx)), 0, hnx_);
    const int c1 = std::clamp(int(std::ceil((vx1_ - hx0_) / dx)), 0, hnx_);
    const int r0 = std::clamp(int(std::floor((vy0_ - hy0_) / dy)), 0, hny_);
    const int r1 = std::clamp(int(std::ceil((vy1_ - hy0_) / dy)), 0, hny_);
    if (c1 <= c0 || r1 <= r0) return;
    // Their rectangle on screen (the top row, r1, at the top)
    const QPointF tl = toPx(hx0_ + c0 * dx, hy0_ + r1 * dy);
    const QPointF br = toPx(hx0_ + c1 * dx, hy0_ + r0 * dy);
    const QRectF target(tl, br);
    // Image size: one pixel per cell in view, but no more pixels than the rectangle covers on screen (plus one)
    const int outW = std::max(1, std::min(c1 - c0, int(target.width()) + 1));
    const int outH = std::max(1, std::min(r1 - r0, int(target.height()) + 1));
    QImage img(outW, outH, QImage::Format_RGB32);
    // Colour scale ends, as log10 on a log scale (values below 1e-12 count as 1e-12)
    const double lmin = hlog_ ? std::log10(std::max(1e-12f, hmin_)) : hmin_;
    const double lmax = hlog_ ? std::log10(std::max(1e-12f, hmax_)) : hmax_;
    // Each image pixel takes the largest value of the cells it covers (max pooling), so that a narrow peak such as
    // the correlation peak of the acquisition search does not vanish when zoomed out. Image row 0 is the top, the
    // highest y. Products of indices are computed in 64 bits.
    for (int oy = 0; oy < outH; ++oy) {
        const int rb0 = r0 + int((long long)(outH - 1 - oy) * (r1 - r0) / outH);
        const int rb1 = std::max(rb0 + 1, r0 + int((long long)(outH - oy) * (r1 - r0) / outH));
        QRgb* line = reinterpret_cast<QRgb*>(img.scanLine(oy));
        for (int ox = 0; ox < outW; ++ox) {
            const int cb0 = c0 + int((long long)ox * (c1 - c0) / outW);
            const int cb1 = std::max(cb0 + 1, c0 + int((long long)(ox + 1) * (c1 - c0) / outW));
            float m = -std::numeric_limits<float>::max();
            for (int rr = rb0; rr < rb1; ++rr)
                for (int cc = cb0; cc < cb1; ++cc) m = std::max(m, hz_[rr * hnx_ + cc]);
            double v = hlog_ ? std::log10(std::max(1e-12f, m)) : m;
            line[ox] = colormap((v - lmin) / (lmax - lmin)).rgb();
        }
    }
    p.save();
    p.setClipRect(r);
    p.drawImage(target, img);
    p.restore();

    // colour bar: 14 px wide, 14 px right of the frame, highest value at the top; the maximum and minimum are
    // written beside its ends and the z label runs down its right side
    const QRect cb(r.right() + 14, r.top(), 14, r.height());
    for (int y = 0; y < cb.height(); ++y) {
        p.setPen(colormap(1.0 - double(y) / std::max(1, cb.height() - 1)));
        p.drawLine(cb.left(), cb.top() + y, cb.right(), cb.top() + y);
    }
    p.setPen(Theme::current().muted);
    const QFontMetrics fm(font());
    p.drawText(QPointF(cb.right() + 3, cb.top() + fm.ascent()), QString::number(hmax_, 'g', 3));
    p.drawText(QPointF(cb.right() + 3, cb.bottom()), QString::number(hmin_, 'g', 3));
    if (!hLabel_.isEmpty()) {
        p.save();
        p.translate(width() - 6 - fm.height(), cb.center().y());
        p.rotate(90);
        p.drawText(QRectF(-cb.height() / 2.0, -fm.height(), cb.height(), fm.height()), Qt::AlignCenter, hLabel_);
        p.restore();
    }
}

void PlotWidget::drawSeries(QPainter& p, const Series& s, const QRect& r) const
{
    const int n = int(s.x.size());
    if (n == 0) return;
    // Pixels per data unit, and the data-to-pixel maps for this frame (clamped, see clampPx())
    const double sx = r.width() / (vx1_ - vx0_), sy = r.height() / (vy1_ - vy0_);
    auto X = [&](double x) { return clampPx(r.left() + (x - vx0_) * sx); };
    auto Y = [&](double y) { return clampPx(r.bottom() - (y - vy0_) * sy); };
    // Index range to draw. For a sorted series: from one point before the view to one after it, so that lines run to
    // the frame edges.
    int i0 = 0, i1 = n;
    if (s.sorted && n > 2) {
        i0 = std::max(0, int(std::lower_bound(s.x.begin(), s.x.end(), vx0_) - s.x.begin()) - 1);
        i1 = std::min(n, int(std::upper_bound(s.x.begin(), s.x.end(), vx1_) - s.x.begin()) + 1);
    }
    if (i1 <= i0) return;
    const QColor color = Theme::mark(s.color);       // the page's colour, fitted to the light or the dark theme
    QPen pen(color, s.width);
    pen.setJoinStyle(Qt::RoundJoin);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);

    switch (s.style) {
    case Lines:
    case LinesPoints:
    case Steps: {
        const int count = i1 - i0;
        QPolygonF poly;
        // Decimation: with more than three points per pixel column, each column gets its first, minimum, maximum and
        // last value, joined in that order, which draws the same envelope as all the points. The columns are screen
        // pixels (not device-independent ones), so that the one-pixel lines strokeLine() draws touch and fill the band.
        const qreal dpr = p.device()->devicePixelRatioF();
        const int columns = int(std::ceil(r.width() * dpr));
        if (s.style != Steps && s.sorted && count > 3 * columns) {
            poly.reserve(4 * columns + 8);
            int col = INT_MIN;
            double mn = 0, mx = 0, first = 0, last = 0, cx = 0;
            // Columns of the line in hand, and how many of them span more than 6 screen pixels: when most do, the line
            // is a band of noise, drawn one screen pixel wide, which looks the same; a lower band or a smooth line
            // keeps its width, which shows
            int cols = 0, tall = 0;
            auto band = [&] { return tall * 2 > cols; };
            // Ends the column in hand: first, then min and max if they differ from it, then last
            auto flush = [&] {
                if (col == INT_MIN) return;
                ++cols;
                const double span = std::fabs(Y(mx) - Y(mn)) * dpr;   // in screen pixels
                if (span > 6) ++tall;
                // A column within half a screen pixel needs only one point (the envelope is the same to the eye), which
                // makes a smooth line far quicker to draw
                if (span < 0.5) {
                    poly << QPointF(cx, Y(0.5 * (mn + mx)));
                    return;
                }
                poly << QPointF(cx, Y(first));
                if (mn != first || mx != first) { poly << QPointF(cx, Y(mn)) << QPointF(cx, Y(mx)); }
                poly << QPointF(cx, Y(last));
            };
            for (int i = i0; i < i1; ++i) {
                const double y = s.y[i];
                // A non-finite y leaves a gap: draw the line so far and start a new one
                if (!std::isfinite(y)) {
                    flush();
                    strokeLine(p, poly, color, s.width, band());
                    poly.clear();
                    col = INT_MIN;
                    cols = tall = 0;
                    continue;
                }
                const int c = int(std::floor(X(s.x[i]) * dpr));
                // A new pixel column starts, or the point joins the current one
                if (c != col) {
                    flush();
                    col = c; cx = (c + 0.5) / dpr;
                    mn = mx = first = last = y;
                } else {
                    mn = std::min(mn, y); mx = std::max(mx, y); last = y;
                }
            }
            flush();
            strokeLine(p, poly, color, s.width, band());
        } else {
            // Every point: a polyline broken at non-finite values. Steps add the horizontal run to each new x first.
            poly.reserve(count * (s.style == Steps ? 2 : 1));
            for (int i = i0; i < i1; ++i) {
                if (!std::isfinite(s.y[i]) || !std::isfinite(s.x[i])) {
                    strokeLine(p, poly, color, s.width, false);
                    poly.clear();
                    continue;
                }
                const QPointF pt(X(s.x[i]), Y(s.y[i]));
                if (s.style == Steps && !poly.isEmpty()) poly << QPointF(pt.x(), poly.last().y());
                poly << pt;
            }
            // Steps: the last value gets a step as wide as the one before, when the end of the data is in view
            if (s.style == Steps && !poly.isEmpty() && i1 == n && n > 1)
                poly << QPointF(X(s.x[n - 1] + (s.x[n - 1] - s.x[n - 2])), poly.last().y());
            strokeLine(p, poly, color, s.width, false);
            // Dots only while fewer than 5000 points are in view: the size of a circle of radius pointSize outlined
            // with the series' pen
            if (s.style == LinesPoints && count < 5000) {
                QVector<QPointF> dots;
                dots.reserve(count);
                for (int i = i0; i < i1; ++i)
                    if (std::isfinite(s.y[i])) dots << QPointF(X(s.x[i]), Y(s.y[i]));
                drawDots(p, dots, color, s.pointSize + s.width / 2, r);
            }
        }
        break;
    }
    case Points: {
        // A dot pointSize pixels across at each point (drawDots() leaves out those far outside the frame)
        QVector<QPointF> pts;
        pts.reserve(i1 - i0);
        for (int i = i0; i < i1; ++i)
            if (std::isfinite(s.x[i]) && std::isfinite(s.y[i])) pts << QPointF(X(s.x[i]), Y(s.y[i]));
        drawDots(p, pts, color, s.pointSize / 2, r);
        break;
    }
    case Bars: {
        double bw = s.barWidth;
        // Automatic width: 80 % of the smallest x spacing (all points), or 0.8 for a single bar
        if (bw <= 0) {
            double md = std::numeric_limits<double>::max();
            for (int i = 1; i < n; ++i) md = std::min(md, std::fabs(s.x[i] - s.x[i - 1]));
            bw = (md < std::numeric_limits<double>::max() && md > 0) ? md * 0.8 : 0.8;
        }
        // Each bar from y = 0 to its value; no outline, which would close the gaps between narrow bars
        p.setPen(Qt::NoPen);
        p.setBrush(color);
        for (int i = i0; i < i1; ++i) {
            if (!std::isfinite(s.y[i])) continue;
            const QRectF b(QPointF(X(s.x[i] - bw / 2), Y(s.y[i])), QPointF(X(s.x[i] + bw / 2), Y(0)));
            p.drawRect(b.normalized());
        }
        break;
    }
    case Sticks: {
        // All the sticks in one call; one screen pixel wide (Qt's fast lines) unless the pen is wider than 1.25
        QVector<QLineF> sticks;
        QVector<QPointF> tops;
        sticks.reserve(i1 - i0);
        for (int i = i0; i < i1; ++i) {
            if (!std::isfinite(s.y[i])) continue;
            sticks << QLineF(QPointF(X(s.x[i]), Y(0)), QPointF(X(s.x[i]), Y(s.y[i])));
            tops << sticks.last().p2();
        }
        if (s.width * p.device()->devicePixelRatioF() <= 1.25) p.setPen(QPen(color, 0));
        p.drawLines(sticks);
        // A dot on top of each stick while fewer than 600 are in view: a circle of radius 2 outlined with the pen
        if (i1 - i0 < 600) drawDots(p, tops, color, 2.0 + s.width / 2, r);
        break;
    }
    }
}

void PlotWidget::strokeLine(QPainter& p, const QPolygonF& poly, const QColor& c, double width, bool dense)
{
    if (poly.size() < 2) return;
    if (dense || width * p.device()->devicePixelRatioF() <= 1.25) {
        // Width 0: a cosmetic pen one screen pixel wide, which Qt draws with its fast line rasteriser
        p.setPen(QPen(c, 0));
        p.drawPolyline(poly);
        return;
    }
    // A see-through colour as one outline, as overlapping segment ends would show darker
    if (c.alpha() < 255) {
        QPen pen(c, width);
        pen.setJoinStyle(Qt::RoundJoin);
        p.setPen(pen);
        p.drawPolyline(poly);
        return;
    }
    // Wider: separate segments, each a simple shape, are far quicker to fill than one long outline that crosses
    // itself at every zigzag. Their round caps meet like round joins.
    QVector<QLineF> segments;
    segments.reserve(poly.size() - 1);
    for (int i = 1; i < poly.size(); ++i) segments << QLineF(poly[i - 1], poly[i]);
    p.setPen(QPen(c, width, Qt::SolidLine, Qt::RoundCap));
    p.drawLines(segments);
}

void PlotWidget::drawDots(QPainter& p, const QVector<QPointF>& pts, const QColor& c, double radius, const QRect& r)
{
    if (pts.isEmpty() || radius <= 0) return;
    // The dot, drawn once at the screen's resolution with a pixel of room around it
    const qreal dpr = p.device()->devicePixelRatioF();
    const int side = int(std::ceil((2 * radius + 2) * dpr));
    QPixmap dot(side, side);
    dot.fill(Qt::transparent);
    {
        QPainter dp(&dot);
        dp.setRenderHint(QPainter::Antialiasing, true);
        dp.setPen(Qt::NoPen);
        dp.setBrush(c);
        dp.drawEllipse(QPointF(side / 2.0, side / 2.0), radius * dpr, radius * dpr);
    }
    dot.setDevicePixelRatio(dpr);
    // One dot per screen pixel within 5 pixels of the frame, copied to whole screen pixels (the fastest copy)
    const QRectF lim = QRectF(r).adjusted(-5, -5, 5, 5);
    const int x0 = int(std::floor(lim.left() * dpr)), y0 = int(std::floor(lim.top() * dpr));
    const int w = int(std::ceil(lim.width() * dpr)) + 2, h = int(std::ceil(lim.height() * dpr)) + 2;
    std::vector<bool> taken(size_t(w) * size_t(h), false);
    for (const QPointF& q : pts) {
        if (!lim.contains(q)) continue;
        const int dx = int(std::lround(q.x() * dpr)), dy = int(std::lround(q.y() * dpr));
        const int ix = dx - x0, iy = dy - y0;
        if (ix < 0 || iy < 0 || ix >= w || iy >= h || taken[size_t(iy) * size_t(w) + size_t(ix)]) continue;
        taken[size_t(iy) * size_t(w) + size_t(ix)] = true;
        p.drawPixmap(QPointF((dx - side / 2) / dpr, (dy - side / 2) / dpr), dot);
    }
}

void PlotWidget::drawGrid(QPainter& p, const QRect& r) const
{
    // Thin lines a little off the surface; on a heat map, which would hide those, a trace of the text's colour
    const Theme& theme = Theme::current();
    p.setPen(QPen(hz_.isEmpty() ? theme.grid : ink::sheer(theme.text, 40), 1));
    double step;
    for (double x : ticks(vx0_, vx1_, std::max(3, r.width() / 95), &step)) {
        const double px = std::round(toPx(x, 0).x());
        p.drawLine(QPointF(px, r.top()), QPointF(px, r.bottom()));
    }
    for (double y : ticks(vy0_, vy1_, std::max(3, r.height() / 45), &step)) {
        const double py = std::round(toPx(0, y).y());
        p.drawLine(QPointF(r.left(), py), QPointF(r.right(), py));
    }
}

void PlotWidget::drawAxes(QPainter& p, const QRect& r) const
{
    const QFontMetrics fm(font());
    const Theme& theme = Theme::current();
    double xs, ys;
    // About one x tick per 95 pixels of frame and one y tick per 45, at least three each
    const QVector<double> xt = ticks(vx0_, vx1_, std::max(3, r.width() / 95), &xs);
    const QVector<double> yt = ticks(vy0_, vy1_, std::max(3, r.height() / 45), &ys);
    // The axes along the bottom and the left, each with 4-pixel tick marks on its outside
    p.setPen(theme.axis);
    p.drawLine(r.bottomLeft(), r.bottomRight());
    p.drawLine(r.topLeft(), r.bottomLeft());
    for (double x : xt) {
        const double px = std::round(toPx(x, 0).x());
        p.drawLine(QPointF(px, r.bottom()), QPointF(px, r.bottom() + 4));
    }
    for (double y : yt) {
        const double py = std::round(toPx(0, y).y());
        p.drawLine(QPointF(r.left() - 4, py), QPointF(r.left(), py));
    }
    // Each tick's label: centred under it on the x axis, right-aligned before it on the y axis
    p.setPen(theme.muted);
    for (double x : xt) {
        const QString lab = xTickText_ ? xTickText_(x) : tickLabel(x, xs);
        p.drawText(QPointF(toPx(x, 0).x() - fm.horizontalAdvance(lab) / 2.0, r.bottom() + 5 + fm.ascent()), lab);
    }
    for (double y : yt) {
        const QString lab = tickLabel(y, ys);
        p.drawText(QPointF(r.left() - 6 - fm.horizontalAdvance(lab), toPx(0, y).y() + fm.ascent() / 2.0 - 1), lab);
    }
    // x label under the tick labels; y label rotated to read upwards; title in the middle at the top of the widget
    if (!xLabel_.isEmpty())
        p.drawText(QRect(r.left(), r.bottom() + 6 + fm.height(), r.width(), fm.height() + 2), Qt::AlignCenter, xLabel_);
    if (!yLabel_.isEmpty()) {
        p.save();
        p.translate(6 + fm.ascent(), r.center().y());
        p.rotate(-90);
        p.drawText(QRectF(-r.height() / 2.0, -fm.ascent(), r.height(), fm.height()), Qt::AlignCenter, yLabel_);
        p.restore();
    }
    if (!title_.isEmpty()) {
        QFont f = font();
        f.setWeight(QFont::DemiBold);
        p.setFont(f);
        p.setPen(theme.text);
        p.drawText(QRect(0, 5, width(), fm.height() + 4), Qt::AlignCenter, title_);
        p.setFont(font());
    }
}

void PlotWidget::drawLegend(QPainter& p, const QRect& r) const
{
    if (!legend_) return;
    QStringList names;
    std::vector<const Series*> items;
    // Named series that ask to be listed; no legend at all for more than 16
    for (const Series& s : series_)
        if (s.legend && !s.name.isEmpty()) { names << s.name; items.push_back(&s); }
    if (items.empty() || items.size() > 16) return;
    const QFontMetrics fm(font());
    int w = 0;
    for (const QString& n : names) w = std::max(w, fm.horizontalAdvance(n));
    const int lh = fm.height();
    // One line per series in a translucent box at the top right of the frame
    const QRect box(r.right() - w - 38, r.top() + 4, w + 34, lh * int(items.size()) + 6);
    const Theme& theme = Theme::current();
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(theme.border);
    p.setBrush(ink::sheer(theme.card, 220));
    p.drawRoundedRect(QRectF(box).adjusted(0.5, 0.5, -0.5, -0.5), 4, 4);
    for (size_t i = 0; i < items.size(); ++i) {
        const int y = box.top() + 3 + int(i) * lh + lh / 2;
        const QColor color = Theme::mark(items[i]->color);
        // Swatch: a dot for points, a small box for bars, a short line for the others
        if (items[i]->style == Points || items[i]->style == Bars) {
            p.setPen(Qt::NoPen);
            p.setBrush(color);
            if (items[i]->style == Points) p.drawEllipse(QPointF(box.left() + 14, y), 4, 4);
            else p.drawRoundedRect(QRectF(box.left() + 9, y - 5, 10, 10), 2, 2);
        } else {
            p.setPen(QPen(color, 2.5, Qt::SolidLine, Qt::RoundCap));
            p.drawLine(box.left() + 8, y, box.left() + 21, y);
        }
        p.setPen(theme.text);
        p.drawText(QPointF(box.left() + 28, y + fm.ascent() / 2.0 - 1), names[int(i)]);
    }
    p.setRenderHint(QPainter::Antialiasing, false);
}

QString PlotWidget::hoverText(const QPointF& pos) const
{
    const QPointF d = toData(pos);
    // First line: the cursor in data units (the custom x text is not used here), and the heat-map value under it
    QString t = QStringLiteral("x = %1   y = %2").arg(num(d.x()), num(d.y()));
    if (!hz_.isEmpty() && d.x() >= hx0_ && d.x() < hx1_ && d.y() >= hy0_ && d.y() < hy1_) {
        const int c = std::clamp(int((d.x() - hx0_) / (hx1_ - hx0_) * hnx_), 0, hnx_ - 1);
        const int rr = std::clamp(int((d.y() - hy0_) / (hy1_ - hy0_) * hny_), 0, hny_ - 1);
        t += QStringLiteral("   z = %1").arg(num(hz_[rr * hnx_ + c]));
    }
    // Nearest point of any series within 9 pixels: best holds the squared distance in pixels
    double best = 81.0;
    const Series* bs = nullptr;
    int bi = -1;
    const QRect r = plotRect();
    const double sx = r.width() / (vx1_ - vx0_), sy = r.height() / (vy1_ - vy0_);
    auto px = [&](double x, double y) { return QPointF(r.left() + (x - vx0_) * sx, r.bottom() - (y - vy0_) * sy); };
    for (const Series& s : series_) {
        const int n = int(s.x.size());
        auto test = [&](int i) {
            if (!std::isfinite(s.x[i]) || !std::isfinite(s.y[i])) return;
            const QPointF q = px(s.x[i], s.y[i]);
            const double dd = (q.x() - pos.x()) * (q.x() - pos.x()) + (q.y() - pos.y()) * (q.y() - pos.y());
            if (dd < best) { best = dd; bs = &s; bi = i; }
        };
        // Sorted: only the indices within about 10 pixels of the cursor's x (at least 4, at most 2000 either side),
        // from the average pixels per index. Unsorted: every point, up to 60000; larger unsorted series are skipped.
        if (s.sorted && n > 64) {
            const int c = int(std::lower_bound(s.x.begin(), s.x.end(), d.x()) - s.x.begin());
            const double pxPerIdx = n > 1 ? std::max(1e-9, std::fabs(px(s.x[n - 1], 0).x() - px(s.x[0], 0).x()) / n) : 1;
            const int span = std::min(2000, std::max(4, int(10.0 / pxPerIdx) + 2));
            for (int i = std::max(0, c - span); i < std::min(n, c + span); ++i) test(i);
        } else if (n <= 60000) {
            for (int i = 0; i < n; ++i) test(i);
        }
    }
    // Second line: that point, with its series name ("point" if it has none)
    if (bs) t += QStringLiteral("\n%1:  x = %2   y = %3").arg(bs->name.isEmpty() ? QStringLiteral("point") : bs->name,
                                                            xTickText_ ? xTickText_(bs->x[bi]) : num(bs->x[bi]), num(bs->y[bi]));
    return t;
}

void PlotWidget::invalidate()
{
    cacheValid_ = false;
    update();
}

void PlotWidget::hideEvent(QHideEvent* e)
{
    // A page full of plots would otherwise keep an image of each, a few megabytes apiece
    cache_ = QPixmap();
    cacheValid_ = false;
    QWidget::hideEvent(e);
}

void PlotWidget::changeEvent(QEvent* e)
{
    if (e->type() == QEvent::PaletteChange || e->type() == QEvent::FontChange || e->type() == QEvent::StyleChange)
        invalidate();
    QWidget::changeEvent(e);
}

void PlotWidget::drawPlot(QPainter& p)
{
    const Theme& theme = Theme::current();
    theme.drawCard(p, rect());
    const QRect r = plotRect();
    if (!hasView_) autoScale();   // first paint since clear(): fit the view

    // The heat map (an image) and the grid without antialiasing; then the data and markers antialiased, clipped to the
    // inside of the axis lines
    drawHeatmap(p, r);
    if (grid_) drawGrid(p, r);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.save();
    p.setClipRect(r.adjusted(1, 1, 0, 0));
    for (const Span& s : spans_) {
        const double a = toPx(s.x0, 0).x(), b = toPx(s.x1, 0).x();
        p.fillRect(QRectF(QPointF(a, r.top()), QPointF(b, r.bottom())), Theme::mark(s.c));
    }
    for (const Series& s : series_) drawSeries(p, s, r);
    const QFontMetrics fm(font());
    // Writes a marker's label in its colour, made strong enough to read, on a strip of the surface that keeps the data
    // behind it from running into the letters. A label that would lie on an earlier one moves on until it is clear of
    // them all: along its line, or for a circle upwards; one cut off by the top of the frame starts there and moves
    // downwards.
    QVector<QRectF> taken;
    const auto label = [&](QPointF at, const QString& text, const QColor& c, Qt::Edge towards) {
        QRectF strip(at.x() - 2, at.y() - fm.ascent(), fm.horizontalAdvance(text) + 4, fm.height());
        if (towards == Qt::TopEdge && strip.top() < r.top()) {
            at.ry() += r.top() - strip.top();
            strip.moveTop(r.top());
            towards = Qt::BottomEdge;
        }
        // Each move goes past at least one label, always the same way, so there are never more moves than labels
        for (qsizetype moves = taken.size(); moves > 0; --moves) {
            const auto under = std::find_if(taken.cbegin(), taken.cend(), [&](const QRectF& t) { return strip.intersects(t); });
            if (under == taken.cend()) break;
            const QPointF by = towards == Qt::RightEdge    ? QPointF(under->right() + 4 - strip.left(), 0)
                               : towards == Qt::BottomEdge ? QPointF(0, under->bottom() - strip.top())
                                                           : QPointF(0, under->top() - strip.bottom());
            strip.translate(by);
            at += by;
        }
        taken << strip;
        p.fillRect(strip, ink::sheer(theme.card, 190));
        p.setPen(Theme::standingOut(QColor(Theme::mark(c).rgb()), theme.card, 4.5));
        p.drawText(at, text);
    };
    // Marker lines across the frame, labels at the top (vertical) or the left (horizontal)
    for (const Line& l : lines_) {
        p.setPen(QPen(Theme::mark(l.c), 1.2, l.style));
        if (l.vertical) {
            const double x = toPx(l.v, 0).x();
            p.drawLine(QPointF(x, r.top()), QPointF(x, r.bottom()));
            if (!l.label.isEmpty()) label(QPointF(x + 4, r.top() + fm.ascent() + 2), l.label, l.c, Qt::BottomEdge);
        } else {
            const double y = toPx(0, l.v).y();
            p.drawLine(QPointF(r.left(), y), QPointF(r.right(), y));
            if (!l.label.isEmpty()) label(QPointF(r.left() + 5, y - 3), l.label, l.c, Qt::RightEdge);
        }
    }
    // Dashed circles with their label centred above
    for (const Circle& c : circles_) {
        p.setPen(QPen(Theme::mark(c.c), 1.5, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        const QPointF a = toPx(c.cx - c.r, c.cy + c.r), b = toPx(c.cx + c.r, c.cy - c.r);
        p.drawEllipse(QRectF(a, b));
        if (!c.label.isEmpty())
            label(QPointF(0.5 * (a.x() + b.x() - fm.horizontalAdvance(c.label)), a.y() - 3), c.label, c.c, Qt::TopEdge);
    }
    // Texts 3 px right of and above their point
    for (const Text& t : texts_) {
        p.setPen(Theme::standingOut(Theme::mark(t.c), theme.card, 4.5));
        p.drawText(toPx(t.x, t.y) + QPointF(3, -3), t.text);
    }
    p.restore();
    p.setRenderHint(QPainter::Antialiasing, false);
    // Axes and legend on top, without antialiasing
    drawAxes(p, r);
    drawLegend(p, r);
}

void PlotWidget::paintEvent(QPaintEvent*)
{
    // The plot is drawn into its image only when it has changed (invalidate()) or the widget's size or screen has;
    // every other repaint, such as one for the hover read-out, copies the image
    const qreal dpr = devicePixelRatioF();
    const QSize pixels = size() * dpr;
    if (!cacheValid_ || cache_.size() != pixels || cache_.devicePixelRatio() != dpr) {
        if (cache_.size() != pixels) cache_ = QPixmap(pixels);
        cache_.setDevicePixelRatio(dpr);
        cache_.fill(Qt::transparent);        // what is behind the widget shows at the card's round corners
        QPainter cp(&cache_);
        cp.setFont(font());   // a painter on a widget takes its font; one on an image does not
        drawPlot(cp);
        cacheValid_ = true;
    }
    QPainter p(this);
    p.drawPixmap(0, 0, cache_);
    const QRect r = plotRect();
    const QFontMetrics fm(font());

    // Box zoom in progress: a translucent highlight rectangle
    if (drag_ == Zoom) {
        p.setPen(QPen(palette().color(QPalette::Highlight), 1, Qt::DashLine));
        QColor f = palette().color(QPalette::Highlight);
        f.setAlpha(40);
        p.setBrush(f);
        p.drawRect(QRect(pressPos_, lastPos_).normalized());
    }
    // Hover read-out: a tooltip-coloured box in the top left corner of the frame, and a dotted crosshair
    if (hovering_ && r.contains(hover_) && drag_ == None) {
        const QString t = hoverText(hover_);
        const QStringList lines = t.split('\n');
        int w = 0;
        for (const QString& l : lines) w = std::max(w, fm.horizontalAdvance(l));
        const QRect box(r.left() + 4, r.top() + 4, w + 10, fm.height() * int(lines.size()) + 6);
        const Theme& theme = Theme::current();
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setPen(theme.control);
        p.setBrush(ink::sheer(theme.card, 235));
        p.drawRoundedRect(QRectF(box).adjusted(0.5, 0.5, -0.5, -0.5), 4, 4);
        p.setRenderHint(QPainter::Antialiasing, false);
        p.setPen(theme.text);
        for (int i = 0; i < lines.size(); ++i)
            p.drawText(QPointF(box.left() + 5, box.top() + 3 + fm.ascent() + i * fm.height()), lines[i]);
        p.setPen(QPen(ink::sheer(theme.text, 90), 1, Qt::DotLine));
        p.drawLine(hover_.x(), r.top(), hover_.x(), r.bottom());
        p.drawLine(r.left(), hover_.y(), r.right(), hover_.y());
    }
}

void PlotWidget::mousePressEvent(QMouseEvent* e)
{
    pressPos_ = lastPos_ = e->pos();
    moved_ = false;
    // Left: box zoom. Right or middle: pan (a right click that does not move opens the menu on release).
    if (locked_) drag_ = Click;
    else if (e->button() == Qt::LeftButton) drag_ = Zoom;
    else if (e->button() == Qt::RightButton || e->button() == Qt::MiddleButton) drag_ = Pan;
}

void PlotWidget::mouseMoveEvent(QMouseEvent* e)
{
    hover_ = e->pos();
    hovering_ = true;
    if (drag_ == Pan) {
        const QRect r = plotRect();
        // Shift the view by the mouse movement in data units; dragging up moves the data up. More than 3 px from
        // the press (Manhattan distance) counts as a pan, not a click.
        const QPoint d = e->pos() - lastPos_;
        if ((e->pos() - pressPos_).manhattanLength() > 3) moved_ = true;
        const double dx = -d.x() * (vx1_ - vx0_) / r.width();
        const double dy = d.y() * (vy1_ - vy0_) / r.height();
        vx0_ += dx; vx1_ += dx; vy0_ += dy; vy1_ += dy;
        lastPos_ = e->pos();
        userView_ = true;
        emit xViewChanged(vx0_, vx1_);
        invalidate();
        return;
    }
    // Only the read-out, the crosshair or the zoom box move: the image of the plot is copied again
    if (drag_ == Zoom) lastPos_ = e->pos();
    update();
}

void PlotWidget::mouseReleaseEvent(QMouseEvent* e)
{
    if (drag_ == Zoom && e->button() == Qt::LeftButton) {
        // A box more than 5 px wide zooms: both axes if it is also more than 5 px tall, else x only. Anything
        // narrower is a click.
        const QRect sel = QRect(pressPos_, e->pos()).normalized();
        drag_ = None;
        if (sel.width() > 5) userView_ = true;
        if (sel.width() > 5 && sel.height() > 5) {
            const QPointF a = toData(sel.topLeft()), b = toData(sel.bottomRight());
            vx0_ = a.x(); vx1_ = b.x(); vy0_ = b.y(); vy1_ = a.y();   // the top left corner holds the largest y
            applyAspect();
            emit xViewChanged(vx0_, vx1_);
        } else if (sel.width() > 5) {
            const QPointF a = toData(sel.topLeft()), b = toData(sel.bottomRight());
            vx0_ = a.x(); vx1_ = b.x();
            emit xViewChanged(vx0_, vx1_);
        } else {
            const QPointF d = toData(e->pos());
            emit clicked(d.x(), d.y());
        }
        invalidate();
        return;
    }
    if (drag_ == Pan) {
        drag_ = None;
        // A right press and release without movement opens the menu
        if (!moved_ && e->button() == Qt::RightButton) showMenu(e->globalPosition().toPoint());
        update();
        return;
    }
    if (drag_ == Click && (e->pos() - pressPos_).manhattanLength() <= 5) {
        // The same clicks as on a plot that is not locked: select, or open the menu
        if (e->button() == Qt::LeftButton) {
            const QPointF d = toData(e->pos());
            emit clicked(d.x(), d.y());
        } else if (e->button() == Qt::RightButton) {
            drag_ = None;
            showMenu(e->globalPosition().toPoint());
        }
    }
    drag_ = None;
}

void PlotWidget::mouseDoubleClickEvent(QMouseEvent*)
{
    if (locked_) return;
    userView_ = false;
    autoScale();
    emit xViewChanged(vx0_, vx1_);
}

void PlotWidget::wheelEvent(QWheelEvent* e)
{
    if (locked_) { e->ignore(); return; }       // on to the page's scroll area
    // One wheel notch is 120 units; each zooms in by 0.8 (out by 1 / 0.8 backwards) about the point under the cursor.
    // Shift keeps x (y only), Ctrl keeps y (x only).
    const double steps = e->angleDelta().y() / 120.0;
    if (steps == 0) return;
    const double f = std::pow(0.8, steps);
    const QPointF c = toData(e->position());
    const bool zx = !(e->modifiers() & Qt::ShiftModifier);
    const bool zy = !(e->modifiers() & Qt::ControlModifier);
    if (zx) { vx0_ = c.x() + (vx0_ - c.x()) * f; vx1_ = c.x() + (vx1_ - c.x()) * f; }
    if (zy) { vy0_ = c.y() + (vy0_ - c.y()) * f; vy1_ = c.y() + (vy1_ - c.y()) * f; }
    userView_ = true;
    applyAspect();
    emit xViewChanged(vx0_, vx1_);
    invalidate();
    e->accept();
}

void PlotWidget::leaveEvent(QEvent*)
{
    hovering_ = false;
    update();
}

void PlotWidget::showMenu(const QPoint& global)
{
    QMenu m(this);
    PopOutWindow::addMenuAction(m, this);
    m.addSeparator();
    if (!locked_) {
        m.addAction(tr("Reset view (double-click)"), this, [this] { userView_ = false; autoScale(); emit xViewChanged(vx0_, vx1_); });
        QAction* lg = m.addAction(tr("Show legend"), this, [this](bool on) { legend_ = on; invalidate(); });
        lg->setCheckable(true);
        lg->setChecked(legend_);
        QAction* gr = m.addAction(tr("Show grid"), this, [this](bool on) { grid_ = on; invalidate(); });
        gr->setCheckable(true);
        gr->setChecked(grid_);
        m.addSeparator();
    }
    m.addAction(tr("Copy image"), this, &PlotWidget::copyImage);
    m.addAction(tr("Save image as PNG..."), this, &PlotWidget::savePng);
    m.addAction(tr("Export data to CSV..."), this, &PlotWidget::exportCsv);
    m.addSeparator();
    // A disabled entry that reminds of the mouse controls, or says why there are none
    QAction* help = m.addAction(locked_ ? tr("Zoom and pan are off while the pages follow the receiver")
                                        : tr("Wheel: zoom (Ctrl = x only, Shift = y only); left-drag: box zoom; right-drag: pan"));
    help->setEnabled(false);
    m.exec(global);
}

void PlotWidget::copyImage()
{
    QApplication::clipboard()->setPixmap(grab());
}

void PlotWidget::savePng()
{
    // The default file name is the title; the image is the widget as drawn on screen
    const QString fn = QFileDialog::getSaveFileName(this, tr("Save plot"), title_.isEmpty() ? QStringLiteral("plot.png") : title_ + ".png",
                                                    tr("PNG images (*.png)"));
    if (!fn.isEmpty()) grab().save(fn, "PNG");
}

void PlotWidget::exportCsv()
{
    const QString fn = QFileDialog::getSaveFileName(this, tr("Export plot data"), QString(), tr("CSV files (*.csv)"));
    if (fn.isEmpty()) return;
    QFile f(fn);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) return;
    QTextStream ts(&f);
    // Every point of every series, the name in quotes; then the heat map, one row per cell at
    // its centre
    ts << "series,x,y\n";
    for (const Series& s : series_)
        for (int i = 0; i < s.x.size(); ++i)
            ts << '"' << s.name << "\"," << num(s.x[i]) << ',' << num(s.y[i]) << '\n';
    if (!hz_.isEmpty()) {
        ts << "\nheatmap x,y,z\n";
        for (int r = 0; r < hny_; ++r)
            for (int c = 0; c < hnx_; ++c)
                ts << num(hx0_ + (c + 0.5) * (hx1_ - hx0_) / hnx_) << ',' << num(hy0_ + (r + 0.5) * (hy1_ - hy0_) / hny_)
                   << ',' << num(hz_[r * hnx_ + c]) << '\n';
    }
}

} // namespace gui
