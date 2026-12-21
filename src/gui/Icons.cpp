/// @file Icons.cpp
/// @brief Implementation of the line-drawn icons: the glyphs and the QIconEngine that paints them.

#include "Icons.h"

#include <QGuiApplication>
#include <QIconEngine>
#include <QPainter>
#include <QPainterPath>
#include <QPalette>
#include <QPixmap>

namespace gui::icons {

namespace {

/// Draws a glyph on a grid of 24 x 24, in lines 1.6 wide with round ends.
/// @param p The painter, scaled to the grid.
/// @param glyph What to draw.
/// @param color Its colour.
void draw(QPainter& p, Glyph glyph, const QColor& color)
{
    const auto line = [&p](qreal x1, qreal y1, qreal x2, qreal y2) { p.drawLine(QPointF(x1, y1), QPointF(x2, y2)); };
    const auto lines = [&p](std::initializer_list<QPointF> points) { p.drawPolyline(points.begin(), int(points.size())); };
    p.setPen(QPen(color, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(Qt::NoBrush);
    switch (glyph) {
    case Glyph::Open:
        lines({{3.5, 18.5}, {3.5, 5.5}, {9, 5.5}, {11, 8}, {20.5, 8}, {20.5, 18.5}, {3.5, 18.5}});
        break;
    case Glyph::Close:
        line(6.5, 6.5, 17.5, 17.5);
        line(17.5, 6.5, 6.5, 17.5);
        break;
    case Glyph::Settings:
        // Each slider's line stops at its knob
        for (const QPointF knob : {QPointF(9, 6.5), QPointF(15.5, 12), QPointF(7.5, 17.5)}) {
            line(4, knob.y(), knob.x() - 2.2, knob.y());
            line(knob.x() + 2.2, knob.y(), 20, knob.y());
            p.drawEllipse(knob, 2.2, 2.2);
        }
        break;
    case Glyph::Play: {
        const QPointF triangle[] = {{8, 5}, {19, 12}, {8, 19}};
        p.setBrush(color);
        p.drawPolygon(triangle, 3);
        break;
    }
    case Glyph::Pause:
        p.setBrush(color);
        p.drawRoundedRect(QRectF(7, 6, 3, 12), 0.8, 0.8);
        p.drawRoundedRect(QRectF(14, 6, 3, 12), 0.8, 0.8);
        break;
    case Glyph::Stop:
        p.setBrush(color);
        p.drawRoundedRect(QRectF(6.5, 6.5, 11, 11), 1, 1);
        break;
    case Glyph::Back:
        lines({{11.5, 6.5}, {6, 12}, {11.5, 17.5}});
        lines({{18, 6.5}, {12.5, 12}, {18, 17.5}});
        break;
    case Glyph::Forward:
        lines({{6, 6.5}, {11.5, 12}, {6, 17.5}});
        lines({{12.5, 6.5}, {18, 12}, {12.5, 17.5}});
        break;
    case Glyph::Search:
        p.drawEllipse(QPointF(10.5, 10.5), 6, 6);
        line(15, 15, 20, 20);
        break;
    case Glyph::Track:
        p.drawEllipse(QPointF(12, 12), 6.2, 6.2);
        line(12, 2.8, 12, 8.4);
        line(12, 15.6, 12, 21.2);
        line(2.8, 12, 8.4, 12);
        line(15.6, 12, 21.2, 12);
        break;
    case Glyph::Decode:
        // Three rows of long and short bits
        line(4, 7, 9, 7);
        line(13, 7, 13.4, 7);
        line(17.2, 7, 20, 7);
        line(4, 12, 4.4, 12);
        line(8.4, 12, 14, 12);
        line(18, 12, 20, 12);
        line(4, 17, 7, 17);
        line(11, 17, 11.4, 17);
        line(15.2, 17, 20, 17);
        break;
    case Glyph::Position: {
        QPainterPath pin;
        pin.moveTo(12, 21);
        pin.cubicTo(9, 17, 5.5, 13.5, 5.5, 9.5);
        pin.arcTo(QRectF(5.5, 3, 13, 13), 180, -180);
        pin.cubicTo(18.5, 13.5, 15, 17, 12, 21);
        p.drawPath(pin);
        p.drawEllipse(QPointF(12, 9.5), 2.3, 2.3);
        break;
    }
    case Glyph::Live:
        line(12, 12, 12, 20.5);
        p.setBrush(color);
        p.drawEllipse(QPointF(12, 10), 1.4, 1.4);
        p.setBrush(Qt::NoBrush);
        for (const qreal r : {5.0, 9.0}) {
            const QRectF around(12 - r, 10 - r, 2 * r, 2 * r);
            p.drawArc(around, -40 * 16, 80 * 16);       // angles in sixteenths of a degree
            p.drawArc(around, 140 * 16, 80 * 16);
        }
        break;
    case Glyph::Freeze:
        // Three lines through the middle, each with a fork at both ends
        for (int i = 0; i < 6; ++i) {
            p.save();
            p.translate(12, 12);
            p.rotate(60 * i);
            line(0, 0, 0, -9);
            lines({{-2.5, -7.8}, {0, -5.4}, {2.5, -7.8}});
            p.restore();
        }
        break;
    case Glyph::Float:
        p.drawRoundedRect(QRectF(4.5, 9, 10.5, 10.5), 1, 1);
        lines({{9, 5.5}, {9, 4.5}, {19.5, 4.5}, {19.5, 15}, {18.5, 15}});
        break;
    case Glyph::About:
        p.drawEllipse(QPointF(12, 12), 8.5, 8.5);
        line(12, 11, 12, 16.2);
        p.setBrush(color);
        p.drawEllipse(QPointF(12, 7.9), 0.4, 0.4);
        break;
    }
}

/// Paints a glyph at whatever size is asked for, in a colour looked up at that moment.
class Engine : public QIconEngine
{
public:
    /// Creates the engine of one icon.
    /// @param glyph What it shows.
    /// @param color Its colour; invalid for that of the text.
    explicit Engine(Glyph glyph, const QColor& color = QColor()) : glyph_(glyph), color_(color) {}

    /// Paints the glyph in the middle of a rectangle, as large as fits.
    void paint(QPainter* p, const QRect& rect, QIcon::Mode mode, QIcon::State) override
    {
        const QPalette palette = QGuiApplication::palette();
        const auto group = mode == QIcon::Disabled ? QPalette::Disabled : QPalette::Active;
        const qreal side = qMin(rect.width(), rect.height());
        p->save();
        p->setRenderHint(QPainter::Antialiasing);
        p->translate(rect.x() + (rect.width() - side) / 2, rect.y() + (rect.height() - side) / 2);
        p->scale(side / 24, side / 24);
        draw(*p, glyph_, color_.isValid() && mode != QIcon::Disabled ? color_ : palette.color(group, QPalette::WindowText));
        p->restore();
    }

    /// Returns a picture of the glyph on a transparent ground.
    QPixmap pixmap(const QSize& size, QIcon::Mode mode, QIcon::State state) override
    {
        QPixmap pixmap(size);
        pixmap.fill(Qt::transparent);
        QPainter p(&pixmap);
        paint(&p, QRect(QPoint(0, 0), size), mode, state);
        return pixmap;
    }

    /// Returns a copy, for a copied icon.
    QIconEngine* clone() const override { return new Engine(glyph_, color_); }

private:
    Glyph glyph_;      ///< What the icon shows.
    QColor color_;     ///< Its colour; invalid for that of the text.
};

} // namespace

QIcon icon(Glyph glyph)
{
    return QIcon(new Engine(glyph));
}

QIcon icon(Glyph glyph, const QColor& color)
{
    return QIcon(new Engine(glyph, color));
}

} // namespace gui::icons
