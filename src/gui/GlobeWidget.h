/// @file GlobeWidget.h
/// @brief Globe of the earth with the receiver and the satellites where they are in space.
///
/// Used by the Globe page. Drawn with QPainter in the GUI thread: the earth is an orthographic view of a sphere,
/// coloured and shaded pixel by pixel from a land mask, with the coastlines and a latitude/longitude grid drawn over
/// it as lines; the satellites, their orbits and the lines of sight from the receiver are drawn at their true
/// distances. The continents are Natural Earth's 1:50 million land polygons (public domain), compiled in as the
/// resource :/land.bin by resources/make_land.py.

#pragma once

#include "core/MathUtil.h"

#include <QColor>
#include <QImage>
#include <QPair>
#include <QPointF>
#include <QString>
#include <QTimer>
#include <QVector>
#include <QWidget>

namespace gui {

/// Orthographic view of the earth from far away, with satellites at their ECEF positions.
///
/// The view looks at the earth's centre from above a point of the surface, the view centre, with north up; the
/// earth is a sphere of radius 6371 km and the view is to scale, so at zoom 1 the earth is small and the orbits of
/// GPS, Galileo and GLONASS fit around it. Dragging with the left button turns the globe, the wheel zooms towards
/// the mouse, a double-click centres the receiver, and the right-click menu centres it, shows the whole view,
/// switches the orbits, the lines of sight and the satellites predicted from the almanac on or off, and opens the
/// globe in a window of its own (PopOutWindow). Hovering over a satellite or the receiver shows a tooltip; clicking a
/// satellite emits satelliteClicked().
///
/// Satellites follow SkyPlotWidget's symbols: circles for GPS, rounded squares for Galileo, triangles for GLONASS,
/// with the short label inside. Those behind the earth are drawn faintly, as are the parts of orbits and lines of
/// sight hidden by it.
///
/// The earth is drawn into an image that is kept until the view or the size changes, so repaints for tooltips and
/// new satellite data only draw the satellites over it. While the globe is turned or zoomed, a large earth is drawn
/// at half resolution and drawn again sharply once the mouse rests.
class GlobeWidget : public QWidget
{
    Q_OBJECT
    /// Title drawn above the globe (title(), setTitle()); editable in Qt Designer.
    Q_PROPERTY(QString title READ title WRITE setTitle)
public:
    /// One satellite to draw.
    struct Sat
    {
        int prn = 0;                 ///< Satellite id (GPS PRN, 100 + Galileo SVID, GLONASS id); chooses the symbol.
        gnss::Vec3 pos;              ///< Position, ECEF (m).
        /// Normal of the orbit's plane, ECEF axes (any length); the zero vector draws no orbit. The orbit is drawn
        /// as the circle through pos in that plane, about the earth's centre.
        gnss::Vec3 orbitNormal;
        QColor color;                ///< Fill colour (outline in a darker shade).
        bool filled = true;          ///< Tracked (filled) or predicted from the almanac (hollow).
        bool sightLine = false;      ///< Draw the line of sight from the receiver to it.
        QString tip;                 ///< Extra tooltip lines, under the name, height and sub-satellite point.
    };

    /// Creates an empty globe that tracks the mouse for the tooltips, at least 300 x 300 pixels.
    /// @param parent Parent widget.
    explicit GlobeWidget(QWidget* parent = nullptr);
    /// Replaces the satellites shown and repaints; the view stays where it is.
    /// @param sats Satellites; later ones are drawn on top.
    void setData(const QVector<Sat>& sats);
    /// Returns the satellites set by setData().
    const QVector<Sat>& satellites() const { return sats_; }
    /// Places the receiver. The first receiver after clear() is turned to the view centre.
    /// @param latDeg Geodetic latitude in degrees.
    /// @param lonDeg Longitude in degrees.
    /// @param height Ellipsoidal height in metres, for the tooltip.
    void setReceiver(double latDeg, double lonDeg, double height);
    /// Removes the receiver (and its lines of sight); the view stays where it is.
    void clearReceiver();
    /// Returns true when a receiver is placed.
    bool hasReceiver() const { return hasRx_; }
    /// Removes the satellites, the receiver and the selection, and puts the view back to its start: latitude and
    /// longitude 0 at the centre, zoom 1.
    void clear();

    /// Turns and zooms the globe.
    /// @param latDeg Latitude of the view centre in degrees; limited to -90 .. 90.
    /// @param lonDeg Longitude of the view centre in degrees; wrapped to -180 .. 180.
    /// @param zoom Zoom factor, 1 showing the orbits; limited to 0.5 .. 400.
    void setView(double latDeg, double lonDeg, double zoom);
    /// Latitude of the view centre in degrees.
    double viewLat() const;
    /// Longitude of the view centre in degrees, -180 .. 180.
    double viewLon() const;
    /// Zoom factor: 1 shows the orbits of all three systems.
    double zoom() const { return zoom_; }
    /// Turns the globe so that the receiver is at the centre; the zoom stays. Does nothing without a receiver.
    void centreOnReceiver();
    /// Zoom 1 with the receiver (or, without one, the present view centre) at the centre.
    void showWholeView();

    /// Returns whether the orbits are drawn (default on).
    bool orbitsVisible() const { return showOrbits_; }
    /// Draws the satellites' orbits or not, and emits displayChanged().
    /// @param on true to draw them.
    void setOrbitsVisible(bool on);
    /// Returns whether the lines of sight are drawn (default on).
    bool sightLinesVisible() const { return showSight_; }
    /// Draws the lines of sight from the receiver or not, and emits displayChanged().
    /// @param on true to draw them.
    void setSightLinesVisible(bool on);
    /// Returns whether the satellites predicted from the almanac (hollow) are drawn (default on).
    bool predictedVisible() const { return showPredicted_; }
    /// Draws the hollow (predicted) satellites or not, and emits displayChanged().
    /// @param on true to draw them.
    void setPredictedVisible(bool on);
    /// Marks a satellite with a ring and draws its orbit and line of sight more strongly; 0 for none.
    /// @param prn Satellite id.
    void setSelectedPrn(int prn);
    /// Returns the marked satellite's id, or 0.
    int selectedPrn() const { return selected_; }
    /// Returns the title drawn above the globe.
    QString title() const { return title_; }
    /// Sets the title drawn in bold above the globe; an empty title takes no room.
    void setTitle(const QString& t);

    /// Where an ECEF position is drawn, in widget pixels, with the present size and view.
    /// @param ecef Position (m).
    /// @return The point in widget pixels.
    QPointF toScreen(const gnss::Vec3& ecef) const;
    /// Whether the earth hides an ECEF position from the viewer: it is behind the earth's centre and within the
    /// earth's outline.
    /// @param ecef Position (m).
    /// @return true if hidden.
    bool behindEarth(const gnss::Vec3& ecef) const;
    /// Whether a point of the earth is land, by the land mask the globe is coloured with (about 10 km per pixel).
    /// @param latDeg Latitude in degrees.
    /// @param lonDeg Longitude in degrees.
    /// @return true for land.
    static bool isLand(double latDeg, double lonDeg);
    /// Number of coastline rings read from the resource :/land.bin; 0 if it could not be read.
    static int landRingCount();

    /// Preferred size: 760 x 640 pixels.
    QSize sizeHint() const override { return QSize(760, 640); }
    /// Smallest useful size: 300 x 300 pixels.
    QSize minimumSizeHint() const override { return QSize(300, 300); }

signals:
    /// Emitted when a satellite is clicked with the left button without dragging (the one drawn on top when symbols
    /// overlap). The Globe page marks it.
    /// @param prn The satellite's id.
    void satelliteClicked(int prn);
    /// Emitted when the orbits, the lines of sight or the predicted satellites are switched on or off, from the
    /// right-click menu or a setter. The Globe page updates its check boxes.
    void displayChanged();

protected:
    /// Draws the background, the earth (from the kept image, drawn again first if the view or size changed), the
    /// orbits, the lines of sight, the receiver, the satellites, the legend, the title and a hint.
    void paintEvent(QPaintEvent*) override;
    /// Starts turning the globe with the left button.
    void mousePressEvent(QMouseEvent* e) override;
    /// Turns the globe while the left button is down; otherwise shows the tooltip of a satellite or the receiver
    /// under the mouse.
    void mouseMoveEvent(QMouseEvent* e) override;
    /// Ends turning; a press and release without dragging on a satellite emits satelliteClicked().
    void mouseReleaseEvent(QMouseEvent* e) override;
    /// Centres the receiver (centreOnReceiver()).
    void mouseDoubleClickEvent(QMouseEvent* e) override;
    /// Zooms by 1.2 per wheel step, keeping the point of the earth under the mouse roughly where it is.
    void wheelEvent(QWheelEvent* e) override;
    /// Shows the right-click menu: centre the receiver, whole view, orbits, lines of sight, predicted satellites, and
    /// open in a window of its own or put back (PopOutWindow).
    /// @param e The event, with the menu's screen position.
    void contextMenuEvent(QContextMenuEvent* e) override;

private:
    /// The view's axes in ECEF: east and north at the view centre (screen right and up) and up there (towards the
    /// viewer). Set by setView().
    struct Axes
    {
        gnss::Vec3 e;    ///< Screen right.
        gnss::Vec3 n;    ///< Screen up.
        gnss::Vec3 u;    ///< Towards the viewer.
    };
    /// Centre of the globe in widget pixels: the middle of the widget below the title.
    QPointF centre() const;
    /// Pixels per metre for the present size and zoom.
    double scale() const;
    /// Height of the title band at the top, 0 without a title.
    int titleHeight() const;
    /// Converts an ECEF vector to view coordinates (x right, y up, z towards the viewer; metres).
    /// @param p ECEF vector.
    /// @return The view coordinates.
    gnss::Vec3 toView(const gnss::Vec3& p) const;
    /// Draws the earth into earth_: the shaded, coloured sphere, the latitude/longitude grid and the coastlines.
    /// @param res Device pixels per widget pixel to draw at.
    void drawEarth(double res);
    /// Index into sats_ of the satellite drawn under a point (the topmost within 11 pixels), or -1.
    /// @param p Point in widget pixels.
    int satAt(const QPointF& p) const;
    /// Whether a satellite is drawn at all: hollow ones only while the predicted satellites are on.
    bool shown(const Sat& s) const { return s.filled || showPredicted_; }
    /// Marks the view as being moved, so a large earth is drawn at half resolution, and restarts the timer that
    /// draws it sharply once the mouse rests.
    void moving();

    QVector<Sat> sats_;                 ///< Satellites to draw.
    QString title_;                     ///< Title above the globe; empty for none.
    bool hasRx_ = false;                ///< A receiver is placed.
    gnss::Vec3 rxUnit_;                 ///< Unit vector to the receiver's latitude and longitude.
    double rxLat_ = 0, rxLon_ = 0;      ///< Receiver's latitude and longitude in degrees.
    double rxHeight_ = 0;               ///< Receiver's height in metres.
    bool userView_ = false;             ///< The view was set since clear(), so a new receiver leaves it alone.
    double lat0_ = 0, lon0_ = 0;        ///< View centre in radians.
    double zoom_ = 1;                   ///< Zoom factor.
    Axes ax_;                           ///< View axes for lat0_, lon0_.
    bool showOrbits_ = true;            ///< Draw the orbits.
    bool showSight_ = true;             ///< Draw the lines of sight.
    bool showPredicted_ = true;         ///< Draw the hollow satellites.
    int selected_ = 0;                  ///< Marked satellite; 0 for none.

    QImage earth_;                      ///< The earth as last drawn, the size of the widget, transparent around it.
    /// View, size and resolution earth_ was drawn for; earth_ is drawn again when any differs.
    double earthLat_ = 0, earthLon_ = 0, earthScale_ = 0, earthRes_ = 0;
    QSize earthSize_;                   ///< Widget size earth_ was drawn for.
    bool interacting_ = false;          ///< The globe is being turned or zoomed.
    QTimer settle_;                     ///< Ends interacting_ once the mouse rests.

    bool dragging_ = false;             ///< The left button is down on the globe.
    bool dragged_ = false;              ///< The mouse moved more than 3 pixels since the press.
    QPointF pressPos_;                  ///< Where the left button went down.
    double pressLat_ = 0, pressLon_ = 0;   ///< View centre at the press, in radians.
    /// Satellites as last drawn: index into sats_ and position in widget pixels, in drawing order.
    QVector<QPair<int, QPointF>> drawn_;
};

} // namespace gui
