/// @file SkyPlotWidget.cpp
/// @brief Implementation of SkyPlotWidget: the polar projection, drawing and the mouse read-out.
///
/// The projection is the simple polar one of sky plots: the distance from the centre is proportional to the zenith
/// angle (90 degrees minus the elevation), the angle from "up" is the azimuth, clockwise.

#include "SkyPlotWidget.h"
#include "Theme.h"
#include "GuiUtil.h"
#include "PopOutWindow.h"

#include <QContextMenuEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QToolTip>
#include <cmath>

namespace gui {

SkyPlotWidget::SkyPlotWidget(QWidget* parent) : QWidget(parent)
{
    setMouseTracking(true);   // move events without a button too, for the tooltips
    setMinimumSize(240, 240);
}

void SkyPlotWidget::setData(const QVector<Sat>& sats, const QVector<Track>& tracks)
{
    sats_ = sats;
    tracks_ = tracks;
    update();
}

QPointF SkyPlotWidget::project(double az, double el) const
{
    // Zenith at the centre, horizon at radius_; azimuth 0 (north) up, 90 (east) to the right
    const double r = radius_ * (90.0 - el) / 90.0;
    const double a = az * 3.14159265358979323846 / 180.0;
    return QPointF(center_.x() + r * std::sin(a), center_.y() - r * std::cos(a));
}

int SkyPlotWidget::satAt(const QPoint& p) const
{
    // Backwards: the satellite drawn last is on top. 12 px is about the size of a symbol.
    for (int i = int(sats_.size()) - 1; i >= 0; --i) {
        const QPointF q = project(sats_[i].az, sats_[i].el);
        if (std::hypot(q.x() - p.x(), q.y() - p.y()) < 12) return i;
    }
    return -1;
}

void SkyPlotWidget::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const Theme& theme = Theme::current();
    theme.drawCard(p, rect());
    const QFontMetrics fm(font());
    // The disc fills the widget below the title, leaving a line of text plus 10 px around it for the azimuth labels.
    // Too small a widget draws nothing but the background.
    const int top = title_.isEmpty() ? 0 : fm.height() + 7;
    center_ = QPointF(width() / 2.0, top + (height() - top) / 2.0);
    radius_ = std::min(width(), height() - top) / 2.0 - fm.height() - 10;
    if (radius_ < 20) return;
    const QColor text = theme.text, grid = theme.axis;

    // Horizon disc
    p.setPen(QPen(grid, 1));
    p.setBrush(theme.alternate);
    p.drawEllipse(center_, radius_, radius_);
    // Elevation mask: a translucent red ring between the horizon and the mask elevation (two ellipses in one
    // path: the default odd-even fill leaves the inner one empty)
    if (mask_ > 0) {
        p.setBrush(ink::sheer(Theme::mark(ink::red), 40));
        p.setPen(Qt::NoPen);
        QPainterPath path;
        path.addEllipse(center_, radius_, radius_);
        const double rm = radius_ * (90.0 - mask_) / 90.0;
        path.addEllipse(center_, rm, rm);
        p.drawPath(path);
    }
    p.setBrush(Qt::NoBrush);
    // Elevation rings every 15 degrees (the horizon solid, the others dotted), each labelled at its top
    // (0 degrees is the horizon, the centre is 90)
    for (int el = 0; el < 90; el += 15) {
        const double r = radius_ * (90.0 - el) / 90.0;
        p.setPen(QPen(grid, 1, el == 0 ? Qt::SolidLine : Qt::DotLine));
        p.drawEllipse(center_, r, r);
        p.setPen(theme.muted);
        p.drawText(QPointF(center_.x() + 3, center_.y() - r + fm.ascent()), QStringLiteral("%1°").arg(el));
    }
    // Azimuth spokes every 30 degrees, labelled outside the horizon (at -8 degrees of elevation), with N, E, S
    // and W at the cardinal points
    for (int az = 0; az < 360; az += 30) {
        p.setPen(QPen(grid, 1, Qt::DotLine));
        p.drawLine(center_, project(az, 0));
        const QPointF q = project(az, -8);
        QString lab = QString::number(az);
        if (az == 0) lab = QStringLiteral("N");
        else if (az == 90) lab = QStringLiteral("E");
        else if (az == 180) lab = QStringLiteral("S");
        else if (az == 270) lab = QStringLiteral("W");
        p.setPen(theme.muted);
        const int w = fm.horizontalAdvance(lab);
        p.drawText(QPointF(q.x() - w / 2.0, q.y() + fm.ascent() / 2.0), lab);
    }
    // Tracks under the satellites
    for (const Track& t : tracks_) {
        if (t.azel.size() < 2) continue;
        QPolygonF poly;
        for (const QPointF& ae : t.azel) poly << project(ae.x(), ae.y());
        p.setPen(QPen(Theme::mark(t.color), 2));
        p.drawPolyline(poly);
    }
    // Satellites: GLONASS a triangle, Galileo a rounded square, GPS a circle, with the short label inside in bold
    // (black or white on a filled symbol, whichever reads better). Filled ones count towards the legend; those more than 5 degrees below the horizon
    // are left out. A hollow (predicted) symbol is filled with the background colour.
    int gps = 0, galileo = 0, glonass = 0;
    for (const Sat& s : sats_) {
        if (s.el < -5) continue;
        const QPointF q = project(s.az, s.el);
        const bool gal = gnss::isGalileo(s.prn);
        const bool glo = gnss::isGlonass(s.prn);
        if (s.filled) ++(glo ? glonass : gal ? galileo : gps);
        // An edge in the colour of the disc keeps symbols that overlap apart; a hollow one shows its colour there
        const QColor color = Theme::mark(s.color);
        p.setPen(QPen(s.filled ? theme.alternate : color, 1.5));
        p.setBrush(s.filled ? color : theme.alternate);
        if (glo) p.drawPolygon(QPolygonF({QPointF(q.x(), q.y() - 15), QPointF(q.x() + 16, q.y() + 11), QPointF(q.x() - 16, q.y() + 11)}));
        else if (gal) p.drawRoundedRect(QRectF(q.x() - 12, q.y() - 10, 24, 20), 3, 3);
        else p.drawEllipse(q, 10, 10);
        p.setPen(s.filled ? Theme::textOn(color) : text);
        QFont f = font();
        f.setBold(true);
        f.setPointSizeF(font().pointSizeF() * 0.85);
        p.setFont(f);
        p.drawText(QRectF(q.x() - 12, q.y() - 10, 24, 20), Qt::AlignCenter, satLabel(s.prn));
        p.setFont(font());
    }
    // Legend in the lower left corner, one line per system (GLONASS, GPS, Galileo): its symbol and the number of
    // filled satellites
    if (!sats_.isEmpty()) {
        const int lh = fm.height() + 4;
        const QPointF t(12, height() - 3 * lh), a(12, height() - 2 * lh), b(12, height() - lh);
        p.setPen(QPen(text, 1));
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(QPolygonF({t + QPointF(0, -6), t + QPointF(6, 5), t + QPointF(-6, 5)}));
        p.drawText(QPointF(24, t.y() + fm.ascent() / 2.0 - 1), tr("GLONASS: %1").arg(glonass));
        p.drawEllipse(a, 5, 5);
        p.drawRoundedRect(QRectF(b.x() - 6, b.y() - 5, 12, 10), 2, 2);
        p.drawText(QPointF(24, a.y() + fm.ascent() / 2.0 - 1), tr("GPS: %1").arg(gps));
        p.drawText(QPointF(24, b.y() + fm.ascent() / 2.0 - 1), tr("Galileo: %1").arg(galileo));
    }
    if (!title_.isEmpty()) {
        QFont f = font();
        f.setWeight(QFont::DemiBold);
        p.setFont(f);
        p.setPen(text);
        p.drawText(QRect(0, 5, width(), fm.height() + 2), Qt::AlignCenter, title_);
    }
}

void SkyPlotWidget::mouseMoveEvent(QMouseEvent* e)
{
    const int i = satAt(e->pos());
    if (i >= 0) {
        const Sat& s = sats_[i];
        // Name, azimuth and elevation with one decimal, then the caller's extra text
        QToolTip::showText(e->globalPosition().toPoint(),
                           QStringLiteral("%1\naz %2°  el %3°\n%4").arg(satFullName(s.prn)).arg(s.az, 0, 'f', 1)
                               .arg(s.el, 0, 'f', 1).arg(s.tip), this);
    } else {
        QToolTip::hideText();
    }
}

void SkyPlotWidget::mousePressEvent(QMouseEvent* e)
{
    const int i = satAt(e->pos());
    if (i >= 0) emit satelliteClicked(sats_[i].prn);
}

void SkyPlotWidget::contextMenuEvent(QContextMenuEvent* e)
{
    QMenu m(this);
    PopOutWindow::addMenuAction(m, this);
    m.exec(e->globalPos());
}

} // namespace gui
