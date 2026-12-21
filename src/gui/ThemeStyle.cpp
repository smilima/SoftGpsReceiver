/// @file ThemeStyle.cpp
/// @brief Implementation of ThemeStyle.

#include "ThemeStyle.h"

#include "Icons.h"
#include "Theme.h"

#include <QPainter>
#include <QStyleOption>

namespace gui {

namespace {

/// Draws a round edge over the one Fusion has drawn: accented while the control has the keyboard focus, pale while it
/// is disabled.
/// @param painter Where to draw.
/// @param option The control, with its rectangle and state.
void drawEdge(QPainter* painter, const QStyleOption* option)
{
    const Theme& theme = Theme::current();
    const bool on = option->state & QStyle::State_Enabled;
    painter->save();
    painter->setRenderHint(QPainter::Antialiasing);
    painter->setBrush(Qt::NoBrush);
    painter->setPen(!on ? theme.border : option->state & QStyle::State_HasFocus ? theme.accent : theme.axis);
    painter->drawRoundedRect(QRectF(option->rect).adjusted(0.5, 0.5, -0.5, -0.5), 2.5, 2.5);
    painter->restore();
}

} // namespace

ThemeStyle::ThemeStyle() : QProxyStyle(QStringLiteral("Fusion")) {}

void ThemeStyle::drawPrimitive(PrimitiveElement element, const QStyleOption* option, QPainter* painter, const QWidget* widget) const
{
    QProxyStyle::drawPrimitive(element, option, painter, widget);
    if (element == PE_IndicatorCheckBox || element == PE_FrameLineEdit) drawEdge(painter, option);
}

void ThemeStyle::drawComplexControl(ComplexControl control, const QStyleOptionComplex* option, QPainter* painter, const QWidget* widget) const
{
    QProxyStyle::drawComplexControl(control, option, painter, widget);
    if (control == CC_SpinBox || control == CC_ComboBox) drawEdge(painter, option);
}

QIcon ThemeStyle::standardIcon(StandardPixmap icon, const QStyleOption* option, const QWidget* widget) const
{
    if (icon == SP_TitleBarCloseButton || icon == SP_DockWidgetCloseButton) return icons::icon(icons::Glyph::Close);
    if (icon == SP_TitleBarNormalButton) return icons::icon(icons::Glyph::Float);
    return QProxyStyle::standardIcon(icon, option, widget);
}

} // namespace gui
