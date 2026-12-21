/// @file ThemeStyle.h
/// @brief The style the controls are drawn in: Fusion, with edges that show in the dark theme too.

#pragma once

#include <QProxyStyle>

namespace gui {

/// Fusion, but for what it takes from the window's colour alone and so nearly loses on a dark window: the edges of
/// fields, lists and check boxes, and the buttons in the title of a dock. Those are drawn in the colours of the theme.
/// main() gives it to the application.
class ThemeStyle : public QProxyStyle
{
    Q_OBJECT
public:
    /// Creates the style on top of a Fusion style of its own.
    ThemeStyle();

    /// Draws a part of a control; the edges of check boxes and text fields in the theme's colours.
    void drawPrimitive(PrimitiveElement element, const QStyleOption* option, QPainter* painter,
                       const QWidget* widget = nullptr) const override;
    /// Draws a control of several parts; the edges of spin boxes and combo boxes in the theme's colours.
    void drawComplexControl(ComplexControl control, const QStyleOptionComplex* option, QPainter* painter,
                            const QWidget* widget = nullptr) const override;
    /// Returns an icon of the style; the buttons of a dock's title are line-drawn ones in the colour of the text.
    QIcon standardIcon(StandardPixmap icon, const QStyleOption* option = nullptr, const QWidget* widget = nullptr) const override;
};

} // namespace gui
