/// @file SkyPlotWidget.h
/// @brief Polar sky plot: satellites by azimuth and elevation as seen from the receiver.
///
/// Used by the Satellites page (satellites of the selected fix, their tracks over the recording, satellites predicted
/// from the almanac) and the Live page. Drawn with QPainter in the GUI thread.

#pragma once

#include <QColor>
#include <QPointF>
#include <QString>
#include <QVector>
#include <QWidget>

namespace gui {

/// Polar azimuth/elevation plot of satellite positions: circles for GPS, squares for Galileo, triangles for GLONASS.
///
/// The zenith is at the centre and the horizon on the outer circle, the radius linear in elevation; north is up and
/// azimuth runs clockwise (east to the right). Rings mark every 15 degrees of elevation and spokes every 30 degrees of
/// azimuth. An elevation mask is shaded, tracks are drawn as lines, and a legend in the lower left corner counts the
/// filled satellites of each system. Hovering over a satellite shows a tooltip; clicking it emits satelliteClicked().
/// The right-click menu opens the sky plot in a window of its own (PopOutWindow).
class SkyPlotWidget : public QWidget
{
    Q_OBJECT
    /// Title drawn above the sky plot (title(), setTitle()); editable in Qt Designer.
    Q_PROPERTY(QString title READ title WRITE setTitle)
public:
    /// One satellite to draw.
    struct Sat
    {
        int prn = 0;               ///< Satellite id (GPS PRN, 100 + Galileo SVID, GLONASS id); chooses the symbol.
        ///@{
        double az = 0, el = 0;     ///< Azimuth (clockwise from north) and elevation, both in degrees.
        ///@}
        QColor color;              ///< Its colour in the light theme (Theme::mark()).
        bool filled = true;        ///< tracked/used (filled) or predicted (hollow)
        QString tip;               ///< Extra tooltip lines, under the name, azimuth and elevation.
    };
    /// The path of one satellite across the sky.
    struct Track
    {
        int prn = 0;               ///< Satellite id.
        QVector<QPointF> azel;     ///< Points as (azimuth, elevation), in degrees.
        QColor color;              ///< Line colour in the light theme.
    };

    /// Creates an empty sky plot, at least 240 x 240 pixels, that tracks the mouse for the tooltips.
    /// @param parent Parent widget.
    explicit SkyPlotWidget(QWidget* parent = nullptr);
    /// Replaces the satellites and tracks shown and repaints. Satellites more than 5 degrees below the horizon are
    /// not drawn.
    /// @param sats Satellites; later ones are drawn on top.
    /// @param tracks Tracks; drawn under the satellites, only those with two points or more.
    void setData(const QVector<Sat>& sats, const QVector<Track>& tracks);
    /// Returns the satellites set by setData().
    const QVector<Sat>& satellites() const { return sats_; }
    /// Shades the ring between the horizon and the given elevation; 0 for none.
    /// @param deg Elevation mask in degrees.
    void setElevationMask(double deg) { mask_ = deg; update(); }
    /// Returns the title drawn above the plot.
    QString title() const { return title_; }
    /// Sets the title drawn in bold above the plot; an empty title takes no room.
    void setTitle(const QString& t) { title_ = t; update(); }
    /// Preferred size: 380 x 380 pixels.
    QSize sizeHint() const override { return QSize(380, 380); }

signals:
    /// Emitted when a satellite is clicked (any mouse button; the one drawn on top when symbols overlap).
    /// The Satellites page selects that satellite on its own tables and plots.
    /// @param prn The satellite's id.
    void satelliteClicked(int prn);

protected:
    /// Draws the plot: background disc, mask, elevation rings, azimuth spokes and labels, tracks, satellites, the
    /// legend and the title. Also sets center_ and radius_ for the size of the widget.
    void paintEvent(QPaintEvent*) override;
    /// Shows a tooltip (full name, azimuth, elevation and Sat::tip) while the mouse is over a satellite.
    void mouseMoveEvent(QMouseEvent* e) override;
    /// Emits satelliteClicked() for a satellite under the mouse.
    void mousePressEvent(QMouseEvent* e) override;
    /// Shows the right-click menu: open the sky plot in a window of its own, or put it back (PopOutWindow).
    /// @param e The event, with the menu's screen position.
    void contextMenuEvent(QContextMenuEvent* e) override;

private:
    /// Converts azimuth and elevation to widget pixels, with center_ and radius_ from the last paint. Elevations below
    /// 0 fall outside the horizon circle (used to place the azimuth labels).
    /// @param azDeg Azimuth in degrees, clockwise from north.
    /// @param elDeg Elevation in degrees.
    /// @return The point in widget pixels.
    QPointF project(double azDeg, double elDeg) const;
    /// Finds the satellite whose symbol is under a point: the last drawn (topmost) within 12 pixels.
    /// @param p Point in widget pixels.
    /// @return Index into sats_, or -1 if none.
    int satAt(const QPoint& p) const;

    QVector<Sat> sats_;         ///< Satellites to draw.
    QVector<Track> tracks_;     ///< Tracks to draw.
    double mask_ = 0;           ///< Elevation mask in degrees; 0 = none.
    QString title_;             ///< Title above the plot; empty for none.
    QPointF center_;            ///< Centre of the plot in widget pixels, set by paintEvent().
    double radius_ = 100;       ///< Radius of the horizon circle in pixels, set by paintEvent().
};

} // namespace gui
