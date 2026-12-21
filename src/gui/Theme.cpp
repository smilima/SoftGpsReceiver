/// @file Theme.cpp
/// @brief Implementation of Theme: the two sets of colours, the palette, the style sheet and the colour conversions.

#include "Theme.h"

#include <QApplication>
#include <QGuiApplication>
#include <QPainter>
#include <QStyleHints>

#include <algorithm>
#include <cmath>

namespace gui {

namespace {

/// The user's choice (Theme::choice()); GUI thread only.
Theme::Choice g_choice = Theme::Choice::System;

/// Relative luminance of an opaque colour (WCAG 2): 0 for black, 1 for white.
double luminance(const QColor& c)
{
    const auto linear = [](double v) { return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4); };
    return 0.2126 * linear(c.redF()) + 0.7152 * linear(c.greenF()) + 0.0722 * linear(c.blueF());
}

} // namespace

const Theme& Theme::of(bool dark)
{
    // In the order of the members
    static const Theme light{0xf4f4f6, 0xffffff, 0xffffff, 0xe1e1e4, 0xc6c6ca, 0x191919, 0x5f5f5f, 0x9c9c9c, 0x2370cd,
                             0xe9e9ec, 0xb8b8b8, 0xe9e9ec, 0xf7f7f9, 0xcce3fd, 0x0b7a1c, 0x8a5a00, 0xc42b2c, 0x107c24,
                             0x0d6a1f, 0xc42b2c, 0xa82324};
    static const Theme night{0x1f1f1f, 0x2b2b2b, 0x242424, 0x3d3d3d, 0x565656, 0xefefef, 0xa8a8a8, 0x7a7a7a, 0x519ced,
                             0x3a3a3a, 0x626262, 0x383838, 0x313131, 0x24456b, 0x53c556, 0xfbb315, 0xff8a8a, 0x1a7f2e,
                             0x1d8732, 0xc43a3b, 0xcd4243};
    return dark ? night : light;
}

bool Theme::isDark()
{
    return QGuiApplication::palette().color(QPalette::Window).lightness() < 128;
}

const Theme& Theme::current()
{
    return of(isDark());
}

Theme::Choice Theme::choice()
{
    return g_choice;
}

void Theme::choose(Choice c)
{
    g_choice = c;
    QStyleHints* hints = QGuiApplication::styleHints();
    // The system draws the window frames to match; Unknown leaves light or dark to it
    hints->setColorScheme(c == Choice::Light  ? Qt::ColorScheme::Light
                          : c == Choice::Dark ? Qt::ColorScheme::Dark
                                              : Qt::ColorScheme::Unknown);
    const bool dark = c == Choice::Dark || (c == Choice::System && hints->colorScheme() == Qt::ColorScheme::Dark);
    QApplication::setPalette(of(dark).palette());
}

QPalette Theme::palette() const
{
    QPalette p;
    const auto set = [&p](std::initializer_list<QPalette::ColorRole> roles, const QColor& c) {
        for (QPalette::ColorRole r : roles) p.setColor(QPalette::All, r, c);
    };
    set({QPalette::Window}, window);
    set({QPalette::Base}, field);
    set({QPalette::AlternateBase}, alternate);
    set({QPalette::Button}, card);
    set({QPalette::ToolTipBase}, card);
    set({QPalette::WindowText, QPalette::Text, QPalette::ButtonText, QPalette::ToolTipText}, text);
    set({QPalette::BrightText}, critical);
    set({QPalette::PlaceholderText}, muted);
    set({QPalette::Highlight, QPalette::Accent, QPalette::Link}, accent);
    set({QPalette::LinkVisited}, mark(ink::violet, window.lightness() < 128));
    set({QPalette::HighlightedText}, textOn(accent));
    // The shades Fusion draws edges with, from the lightest to the darkest
    set({QPalette::Light}, window.lightness() < 128 ? control : card);
    set({QPalette::Midlight}, border);
    set({QPalette::Mid}, axis);
    set({QPalette::Dark}, window.lightness() < 128 ? QColor(0x161616) : axis);
    set({QPalette::Shadow}, window.lightness() < 128 ? QColor(0x0c0c0c) : QColor(0x8a8a8a));
    for (QPalette::ColorRole r : {QPalette::WindowText, QPalette::Text, QPalette::ButtonText, QPalette::HighlightedText})
        p.setColor(QPalette::Disabled, r, disabled);
    for (QPalette::ColorRole r : {QPalette::Highlight, QPalette::Accent}) p.setColor(QPalette::Disabled, r, axis);
    return p;
}

QString Theme::styleSheet() const
{
    // Fields, lists, sliders, check boxes and menus are left to the style, which draws them from the palette
    QString sheet = QStringLiteral(R"(
QToolBar#toolBar { border: none; border-bottom: 1px solid @border; padding: 5px 8px; spacing: 4px; }
QToolBar#toolBar::separator { background: @border; width: 1px; margin: 5px 5px; }
QToolBar#toolBar QToolButton { border: 1px solid transparent; border-radius: 5px; padding: 4px 9px 4px 6px; color: @text; }
QToolBar#toolBar QToolButton:hover { background: @hover; }
QToolBar#toolBar QToolButton:pressed { background: @border; }
QToolBar#toolBar QToolButton:focus { border-color: @accent; }
QToolBar#toolBar QToolButton:disabled { color: @disabled; }
QToolBar#toolBar QToolButton#liveTool:enabled { background: @startFill; color: white; font-weight: 600; }
QToolBar#toolBar QToolButton#liveTool:enabled:hover { background: @startOver; }
QToolBar#toolBar QToolButton#stopTool:enabled { background: @stopFill; color: white; font-weight: 600; }
QToolBar#toolBar QToolButton#stopTool:enabled:hover { background: @stopOver; }
QToolBar#toolBar QToolButton#liveTool:focus, QToolBar#toolBar QToolButton#stopTool:focus { border-color: @text; }

QLabel#runState { border: 1px solid @border; border-radius: 11px; padding: 3px 12px; color: @muted; background: @card; font-weight: 600; }
QLabel#runState[state="busy"], QLabel#runState[state="held"] { color: @warning; border-color: @warning; }
QLabel#runState[state="live"] { color: @good; border-color: @good; }

QTabWidget::pane { border: none; }
QTabBar { background: transparent; }
QTabBar::tab { background: transparent; color: @muted; border: none; border-bottom: 3px solid transparent; padding: 7px 9px 5px 9px; margin: 0 1px; }
QTabBar::tab:hover { color: @text; border-bottom-color: @border; }
QTabBar::tab:selected { color: @text; border-bottom-color: @accent; }
QTabBar::tab:selected:focus { background: @hover; }
QTabBar::tab:disabled { color: @disabled; }

QGroupBox { background: @card; border: 1px solid @border; border-radius: 8px; margin: 0; padding: 26px 4px 2px 4px; font-weight: 600; }
QGroupBox::title { subcontrol-origin: border; subcontrol-position: top left; left: 12px; top: 8px; color: @text; }
QGroupBox::title:disabled { color: @disabled; }

QLabel[objectName$="Label"] { color: @muted; }
QLabel[objectName$="nfoLabel"], QLabel#headerLabel, QLabel#messageLabel, QLabel#stateLabel, QLabel#positionLabel { color: @text; }
QLabel:disabled { color: @disabled; }

QPushButton, QToolButton#stepBackButton, QToolButton#stepForwardButton { background: @card; color: @text; border: 1px solid @control; border-radius: 5px; padding: 5px 12px; }
QToolButton#stepBackButton, QToolButton#stepForwardButton { padding: 5px; }
QPushButton:hover, QToolButton#stepBackButton:hover, QToolButton#stepForwardButton:hover { background: @hover; }
QPushButton:pressed, QToolButton#stepBackButton:pressed, QToolButton#stepForwardButton:pressed { background: @border; }
QPushButton:focus, QToolButton#stepBackButton:focus, QToolButton#stepForwardButton:focus { border-color: @accent; }
QPushButton:default { border-color: @accent; }
QPushButton:disabled { color: @disabled; border-color: @border; }
QPushButton#freezeButton, QPushButton#startButton:enabled { background: @startFill; border-color: @startFill; color: white; font-weight: 600; }
QPushButton#freezeButton:hover, QPushButton#startButton:enabled:hover { background: @startOver; }
QPushButton#freezeButton:checked, QPushButton#stopLiveButton:enabled, QPushButton#stopButton:enabled { background: @stopFill; border-color: @stopFill; color: white; font-weight: 600; }
QPushButton#freezeButton:checked:hover, QPushButton#stopLiveButton:enabled:hover, QPushButton#stopButton:enabled:hover { background: @stopOver; }
QPushButton#freezeButton:focus, QPushButton#stopLiveButton:focus, QPushButton#startButton:focus, QPushButton#stopButton:focus { border-color: @text; }

QTableWidget { background: @card; alternate-background-color: @alternate; border: 1px solid @border; gridline-color: @border; outline: 0; selection-background-color: @chosen; selection-color: @text; }
QGroupBox QTableWidget { border: none; }
QHeaderView { background: @card; border: none; }
QHeaderView::section { background: @card; color: @muted; border: none; border-bottom: 1px solid @border; padding: 4px 6px; }
QHeaderView::section:vertical { border-bottom: none; border-right: 1px solid @border; }
QAbstractScrollArea::corner { background: transparent; border: none; }
QTableCornerButton::section { background: @card; border: none; }

QScrollBar:vertical { background: transparent; width: 12px; margin: 0; }
QScrollBar:horizontal { background: transparent; height: 12px; margin: 0; }
QScrollBar::handle { background: @axis; border-radius: 4px; margin: 2px; }
QScrollBar::handle:vertical { min-height: 28px; }
QScrollBar::handle:horizontal { min-width: 28px; }
QScrollBar::handle:hover { background: @muted; }
QScrollBar::add-line, QScrollBar::sub-line { width: 0; height: 0; }
QScrollBar::add-page, QScrollBar::sub-page { background: transparent; }

QProgressBar { background: @card; border: 1px solid @border; border-radius: 5px; text-align: center; color: @text; }
QProgressBar::chunk { background: @chosen; border-radius: 4px; }

QDockWidget#logDock { color: @muted; }
QDockWidget#logDock::title { background: transparent; padding: 5px 10px; }
QPlainTextEdit#logView { background: @card; color: @text; border: 1px solid @border; }
QScrollArea { border: none; }
QSplitter::handle { background: transparent; }
QSplitter::handle:hover { background: @border; }
QStatusBar::item { border: none; }
QFrame#popOutPlaceholder { background: @card; border: 1px dashed @control; border-radius: 8px; }
QToolTip { background: @card; color: @text; border: 1px solid @control; padding: 3px; }
)");
    const struct { const char* name; QColor color; } values[] = {
        {"@border", border}, {"@card", card}, {"@control", control}, {"@text", text}, {"@muted", muted},
        {"@accent", accent}, {"@axis", axis}, {"@hover", hover}, {"@alternate", alternate}, {"@chosen", chosen},
        {"@disabled", disabled}, {"@startFill", start}, {"@startOver", startHover}, {"@stopFill", stop},
        {"@stopOver", stopHover}, {"@good", good}, {"@warning", warning}};
    for (const auto& v : values) sheet.replace(QLatin1String(v.name), v.color.name());
    return sheet;
}

void Theme::drawCard(QPainter& p, const QRect& rect) const
{
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(border);
    p.setBrush(card);
    p.drawRoundedRect(QRectF(rect).adjusted(0.5, 0.5, -0.5, -0.5), 7, 7);
    p.restore();
}

double Theme::contrast(const QColor& a, const QColor& b)
{
    const double la = luminance(a), lb = luminance(b);
    return (std::max(la, lb) + 0.05) / (std::min(la, lb) + 0.05);
}

QColor Theme::textOn(const QColor& fill)
{
    return contrast(fill, Qt::white) >= contrast(fill, Qt::black) ? QColor(Qt::white) : QColor(Qt::black);
}

QColor Theme::standingOut(const QColor& c, const QColor& surface, double least)
{
    // In steps of 2 % of lightness away from the surface, up to black or white
    const float step = luminance(surface) < 0.2 ? 0.02f : -0.02f;
    float h, s, l, a;
    c.getHslF(&h, &s, &l, &a);
    QColor out = c;
    while (contrast(out, surface) < least && l > 0 && l < 1) {
        l = std::clamp(l + step, 0.0f, 1.0f);
        out = QColor::fromHslF(std::max(h, 0.0f), s, l, a);      // the hue of a grey is -1
    }
    return out;
}

QColor Theme::mark(const QColor& c)
{
    return mark(c, isDark());
}

QColor Theme::mark(const QColor& c, bool dark)
{
    if (!c.isValid()) return c;
    // Steps of the same hues chosen for a dark surface: as far apart as the light ones, also for colour-blind readers
    static const struct { QColor light, night; } steps[] = {
        {ink::blue, 0x338ced},    {ink::orange, 0xe76624}, {ink::aqua, 0x00a888},   {ink::yellow, 0xd28e05},
        {ink::magenta, 0xe24d8b}, {ink::green, 0x45b854},  {ink::violet, 0x9887ef}, {ink::red, 0xd9484a}};
    for (const auto& s : steps)
        if (c.rgb() == s.light.rgb()) return dark ? ink::sheer(s.night, c.alpha()) : c;    // rgb() leaves the opacity out
    QColor out(c.rgb());
    if (c.hslSaturation() >= 20) {
        out = standingOut(out, of(dark).card, kMarkContrast);
    } else if (dark) {
        // Greys: black turns into the text's white, and paler ones into darker ones
        const int v = std::clamp(265 - c.lightness(), 70, 239);
        out = QColor(v, v, v);
    }
    out.setAlpha(c.alpha());
    return out;
}

QColor Theme::cell(const QColor& c)
{
    if (!isDark() || !c.isValid()) return c;
    const Theme& t = of(true);
    if (c.rgb() == qRgb(255, 255, 255)) return t.card;
    float h, s, l;
    c.getHslF(&h, &s, &l);
    // Turned over, a little above the surface, and less colourful, as large areas of strong colour glare on black
    return QColor::fromHslF(std::max(h, 0.0f), std::min(s * 0.6f, 0.45f), std::clamp(1.1f - l, 0.24f, 0.5f));
}

} // namespace gui
