/// @file Icons.h
/// @brief The icons of the toolbar, the menus and the live panel.
///
/// They are drawn as lines rather than kept as pictures: sharp at any size and screen scaling, and in the colour of the
/// text around them, so that they follow the light and the dark theme.

#pragma once

#include <QColor>
#include <QIcon>

namespace gui::icons {

/// What an icon shows.
enum class Glyph {
    Open,          ///< A folder: open a recording.
    Close,         ///< A cross: close it.
    Settings,      ///< Three sliders.
    Play,          ///< A filled triangle: run everything, or play on.
    Pause,         ///< Two bars.
    Stop,          ///< A filled square.
    Back,          ///< Two arrow heads to the left: a step back.
    Forward,       ///< Two arrow heads to the right: a step forward.
    Search,        ///< A magnifying glass: acquisition.
    Track,         ///< Cross hairs: tracking.
    Decode,        ///< Lines of bits: the navigation message.
    Position,      ///< A place on the map: the position solution.
    Live,          ///< An antenna on the air: the real-time receiver.
    Freeze,        ///< A snowflake: hold the pages still.
    Float,         ///< Two windows, one over the other: take a panel out of the window.
    About          ///< An i in a circle.
};

/// Makes an icon in the colour of the text, grey while it is disabled.
/// @param glyph What to show.
/// @return The icon.
QIcon icon(Glyph glyph);
/// Makes an icon in one colour, for a button filled with another; still grey while it is disabled.
/// @param glyph What to show.
/// @param color Its colour.
/// @return The icon.
QIcon icon(Glyph glyph, const QColor& color);

} // namespace gui::icons
