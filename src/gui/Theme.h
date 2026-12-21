/// @file Theme.h
/// @brief The light and the dark theme: their colours, the palette and the style sheet made of them, and how the
/// colours of plots and table cells are fitted to the theme in use.
///
/// The user chooses the theme in View > Theme; MainWindow passes the choice to Theme::choose(), which sets the
/// program's palette, and gives itself the theme's style sheet. The controls themselves are drawn by the Fusion style.
///
/// Pages know nothing of the theme. They give every plot and table cell the colour it has in the light theme (the
/// colours in namespace ink, prnColor(), goodColor(), ...); PlotWidget, SkyPlotWidget and DataTable turn it into the
/// theme's when they draw. So a change of theme needs no page to compute anything again.

#pragma once

#include <QColor>
#include <QPalette>
#include <QString>

class QPainter;

namespace gui {

/// Colours of the lines, bars and points in plots, as the light theme has them (see Theme::mark()).
///
/// The first eight are to be used in this order when only their number matters: neighbours then stay apart for
/// colour-blind readers too. Blue, green and red, which many plots use together, stay apart in any order.
namespace ink {
inline constexpr QColor blue(0x25, 0x7d, 0xe0);       ///< First choice; the in-phase signal, East.
inline constexpr QColor orange(0xf4, 0x72, 0x30);     ///< Second.
inline constexpr QColor aqua(0x00, 0xb8, 0x94);       ///< Third.
inline constexpr QColor yellow(0xf2, 0xa6, 0x00);     ///< Fourth.
inline constexpr QColor magenta(0xee, 0x7f, 0xac);    ///< Fifth.
inline constexpr QColor green(0x00, 0x8a, 0x17);      ///< Sixth; North, what has been found.
inline constexpr QColor violet(0x6a, 0x4c, 0xe2);     ///< Seventh.
inline constexpr QColor red(0xec, 0x46, 0x47);        ///< Eighth; the quadrature signal, Up, thresholds.
inline constexpr QColor brown(0x8c, 0x56, 0x4b);      ///< Ninth.
inline constexpr QColor grey(0x7f, 0x7f, 0x7f);       ///< Reference lines, and what is not used.
inline constexpr QColor paleGrey(0xb0, 0xb0, 0xb0);   ///< What is in the background: satellites not found, a map's grid.
inline constexpr QColor black(0x00, 0x00, 0x00);      ///< The colour of the text.

/// Returns a colour made translucent.
/// @param c The colour.
/// @param alpha Its opacity, 0 to 255.
constexpr QColor sheer(const QColor& c, int alpha) { return QColor(c.red(), c.green(), c.blue(), alpha); }
} // namespace ink

/// The colours of one theme, and the functions that apply it.
struct Theme
{
    /// What the user can choose.
    enum class Choice {
        System,    ///< Light or dark as the system has it, also when that changes.
        Light,     ///< Always light.
        Dark       ///< Always dark.
    };

    QColor window;        ///< Behind everything.
    QColor card;          ///< The surface of plots, tables and group boxes.
    QColor field;         ///< Inside the fields one types into.
    QColor border;        ///< Around cards.
    QColor control;       ///< Around buttons.
    QColor text;          ///< Text.
    QColor muted;         ///< Captions, axis labels and table headers.
    QColor disabled;      ///< Text of what is switched off.
    QColor accent;        ///< The tab chosen, the keyboard focus, a ticked box.
    QColor grid;          ///< Grid lines of plots.
    QColor axis;          ///< Axis lines of plots, scroll bar handles.
    QColor hover;         ///< Behind what the mouse is over.
    QColor alternate;     ///< Every other row of a table.
    QColor chosen;        ///< The selected row of a table, the done part of a progress bar.
    QColor good;          ///< Text of a state that is as it should be; always with its name.
    QColor warning;       ///< Text of a state to wait for or to look at.
    QColor critical;      ///< Text of a failure.
    QColor start;         ///< Buttons that start or follow the receiver, with white text.
    QColor startHover;    ///< The same under the mouse.
    QColor stop;          ///< Buttons that stop, and Freeze Pages while the pages are frozen, with white text.
    QColor stopHover;     ///< The same under the mouse.

    /// Applies a choice to the whole program: asks the system for light or dark window frames, then sets the
    /// application's palette. Call it again with choice() when the system changes between light and dark.
    /// @param c The user's choice.
    static void choose(Choice c);
    /// Returns the choice last applied; System until then.
    static Choice choice();
    /// Tells whether the program is dark now, by its palette, whatever has set it.
    static bool isDark();
    /// Returns the theme in use.
    static const Theme& current();
    /// Returns one of the two themes.
    /// @param dark true for the dark one.
    static const Theme& of(bool dark);

    /// Makes the palette of this theme for the Fusion style.
    QPalette palette() const;
    /// Makes the style sheet of this theme for the main window; its dialogs and pop-out windows inherit it.
    QString styleSheet() const;

    /// Draws the surface a plot stands on: a rectangle with round corners and a thin edge, as group boxes have.
    /// @param p The painter.
    /// @param rect The whole widget.
    void drawCard(QPainter& p, const QRect& rect) const;

    /// Fits the colour of a plot's line, bar or point to the theme in use. The colours of namespace ink have a step
    /// of their own on a dark surface, black is the colour of the text, and greys keep their distance from the surface.
    /// Any other colour, such as a satellite's (prnColor()), is darkened or lightened until it stands out
    /// (kMarkContrast).
    /// @param c The colour in the light theme; its opacity is kept.
    /// @return The colour to draw with.
    static QColor mark(const QColor& c);
    /// The same for a given theme, such as the dark one for the globe, whose sky is dark in both.
    /// @param c The colour in the light theme.
    /// @param dark true for the dark theme.
    /// @return The colour to draw with.
    static QColor mark(const QColor& c, bool dark);
    /// Fits the pale background of a table cell to the theme in use: in the dark theme a dark tint of the same hue, in
    /// which paler backgrounds stay closer to the table's surface.
    /// @param c The colour in the light theme.
    /// @return The colour to fill the cell with.
    static QColor cell(const QColor& c);
    /// Returns black or white, whichever reads better on a colour.
    /// @param fill The colour behind the text.
    static QColor textOn(const QColor& fill);
    /// Returns the contrast of two opaque colours as WCAG 2 defines it: 1 for the same, 21 for black on white.
    static double contrast(const QColor& a, const QColor& b);
    /// Darkens or lightens a colour, keeping its hue, until it has a contrast against a surface.
    /// @param c The colour.
    /// @param surface What it is drawn on.
    /// @param least The contrast to reach.
    /// @return The colour, unchanged if it already has the contrast.
    static QColor standingOut(const QColor& c, const QColor& surface, double least);

    /// Least contrast of lines, bars and points against their surface (WCAG 2.2 for graphics).
    static constexpr double kMarkContrast = 3.0;
};

} // namespace gui
