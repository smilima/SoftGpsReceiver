/// @file PlotWidget.h
/// @brief A fast 2-D plotting widget drawn with QPainter: series, markers, a heat map, zoom and pan.
///
/// PlotWidget is promoted from a plain QWidget in the pages' .ui forms; its title and axis labels can be set there.
/// The pages fill it in their refresh(): clear(), then addSeries(), the markers (addVLine(), addHLine(), addCircle(),
/// addText(), addSpan()) and setHeatmap(). Every add rescales the view to the data unless the user's view is kept
/// (setKeepUserView(), during live runs). The widget lives and is drawn in the GUI thread.

#pragma once

#include <QColor>
#include <QImage>
#include <QPixmap>
#include <QPointF>
#include <QString>
#include <QVector>
#include <QWidget>

#include <functional>

namespace gui {

/// Lightweight, fast 2-D plotting widget.
///  - line, point, step, bar and stick series; min/max decimation so that
///    millions of points draw quickly
///  - heat-map layer with colour bar (max-pooled when zoomed out)
///  - mouse: wheel = zoom (Ctrl: x only, Shift: y only), left drag = box zoom,
///    right drag = pan, right click = menu, double click = reset view
///  - hover read-out of the cursor position and nearest data point
///
/// Drawing speed: the plot is drawn once into an image (cache_) and copied for every repaint until it changes
/// (invalidate()), so moving the mouse redraws only the hover read-out, the crosshair and the zoom box. Qt draws
/// lines no wider than one screen pixel much faster than wider ones (its general outline filling is very slow for
/// dense, jagged lines), so data lines up to 1.25 screen pixels wide, and lines decimated to a band of noise, are
/// drawn one screen pixel wide, and wider lines as separate round-capped segments. Decimation works in screen pixel
/// columns, so that a band drawn so is solid. Dots are copied from a small image drawn once, one per occupied screen
/// pixel, which gives the same picture as drawing every one.
///
/// Coordinates: everything added is in data units; the view (vx0_ .. vx1_, vy0_ .. vy1_) maps onto plotRect(), the
/// frame inside the margins for the tick labels, axis labels, title and colour bar. The right-click menu also opens
/// the plot in a window of its own and puts it back (PopOutWindow), resets the view, toggles the legend and the grid,
/// and copies, saves or exports the plot (image or CSV). While a live run draws the plot afresh its view can be locked
/// (setLocked()): it can then be read, popped out, copied and exported, but not zoomed, panned or changed.
class PlotWidget : public QWidget
{
    Q_OBJECT
    // Editable in Qt Designer as dynamic properties of the promoted widget
    /// Title drawn above the plot (title(), setTitle()).
    Q_PROPERTY(QString title READ title WRITE setTitle)
    /// Label of the x axis (xLabel(), setXLabel()).
    Q_PROPERTY(QString xLabel READ xLabel WRITE setXLabel)
    /// Label of the y axis (yLabel(), setYLabel()).
    Q_PROPERTY(QString yLabel READ yLabel WRITE setYLabel)
    /// Whether the legend is drawn (legendVisible(), setLegendVisible()).
    Q_PROPERTY(bool legendVisible READ legendVisible WRITE setLegendVisible)
    /// Whether one x unit is as long as one y unit on screen (aspectLocked(), setAspectLocked()).
    Q_PROPERTY(bool aspectLocked READ aspectLocked WRITE setAspectLocked)
public:
    /// How a series is drawn.
    /// - Lines: a polyline through the points; a non-finite y (NaN) leaves a gap. Decimated to min/max per pixel
    ///   column when a sorted series has more than three points per pixel.
    /// - Points: a round dot of Series::pointSize pixels at each point.
    /// - LinesPoints: Lines, plus a dot of radius Series::pointSize at each point while fewer than 5000 are visible.
    /// - Steps: a staircase that holds each y until the next x; the last point gets a step as wide as the one before.
    /// - Bars: a filled bar from y = 0 to each point, Series::barWidth wide.
    /// - Sticks: a vertical line from y = 0 to each point, with a dot on top while fewer than 600 are visible.
    enum Style { Lines, Points, LinesPoints, Steps, Bars, Sticks };

    /// One data series: the points and how to draw them. Change a field after addSeries() through series(i).
    struct Series
    {
        QString name;              ///< Legend and hover text; empty keeps the series out of the legend.
        ///@{
        QVector<double> x, y;      ///< The points, in data units; both of the same length.
        ///@}
        QColor color;              ///< Line, dot and bar colour.
        Style style = Lines;       ///< How the series is drawn.
        double width = 1.2;        ///< Pen width in pixels.
        double pointSize = 3.0;    ///< Dot size in pixels: diameter for Points, radius for LinesPoints.
        double barWidth = 0;     ///< data units, 0 = automatic (80 % of the smallest x spacing, 0.8 for one bar)
        bool legend = true;        ///< Listed in the legend (when it has a name).
        bool sorted = true;      ///< x increasing (enables decimation / fast lookup); addSeries() checks it
    };

    /// Creates an empty plot that tracks the mouse (for the hover read-out) and paints its whole area itself.
    /// @param parent Parent widget.
    explicit PlotWidget(QWidget* parent = nullptr);

    /// Removes every series, marker and the heat map, and lets the next paint rescale to the data, unless the user
    /// has zoomed or panned while setKeepUserView() is on (that view is kept). Titles, labels and fixed ranges stay.
    void clear();
    /// Tells whether there is nothing to draw: no heat map, no marker, and no series with a point.
    /// @return true if the plot is empty.
    bool isEmpty() const;      // nothing to draw
    /// Adds a series and rescales the view to the data.
    /// @param name Name for the legend and the hover read-out; empty to leave it out of the legend.
    /// @param x X values in data units. Copied; only as many points as the shorter of x and y are kept.
    /// @param y Y values in data units; a NaN breaks a line.
    /// @param style How to draw it.
    /// @param color Colour in the light theme, as every colour given to a plot (Theme::mark()); an invalid QColor takes
    ///        the next colour of the default palette.
    /// @param width Pen width in pixels.
    /// @return Index of the new series, for series().
    int addSeries(const QString& name, const QVector<double>& x, const QVector<double>& y,
                  Style style = Lines, const QColor& color = QColor(), double width = 1.2);
    /// Returns a series added before, for changing how it is drawn. The plot is redrawn, as the caller may change it.
    /// @param i Index returned by addSeries(); not checked.
    /// @return The series.
    Series& series(int i) { invalidate(); return series_[i]; }
    /// Returns the number of series.
    /// @return The count.
    int seriesCount() const { return int(series_.size()); }

    /// Adds a vertical marker line across the whole plot height; it does not affect the automatic scale.
    /// @param x Position in data units.
    /// @param c Colour.
    /// @param label Text drawn at the top beside the line; empty for none.
    /// @param s Pen style.
    void addVLine(double x, const QColor& c, const QString& label = QString(), Qt::PenStyle s = Qt::DashLine);
    /// Adds a horizontal marker line across the whole plot width; it does not affect the automatic scale.
    /// @param y Position in data units.
    /// @param c Colour.
    /// @param label Text drawn at the left above the line; empty for none.
    /// @param s Pen style.
    void addHLine(double y, const QColor& c, const QString& label = QString(), Qt::PenStyle s = Qt::DashLine);
    /// Adds a dashed circle (an ellipse unless the aspect is locked) and rescales the view to include it.
    /// @param cx Centre x in data units.
    /// @param cy Centre y in data units.
    /// @param r Radius in data units (the same on both axes).
    /// @param c Colour.
    /// @param label Text drawn above the circle; empty for none.
    void addCircle(double cx, double cy, double r, const QColor& c, const QString& label = QString());
    /// Adds a text whose lower-left corner sits just right of and above a data point; it does not affect the scale.
    /// @param x Data x.
    /// @param y Data y.
    /// @param text The text.
    /// @param c Colour; invalid for the theme's text colour.
    void addText(double x, double y, const QString& text, const QColor& c = QColor());
    /// Adds a shaded band over an x range, across the whole plot height (e.g. to mark an interval). It does not
    /// affect the scale.
    /// @param x0 Start of the band in data units.
    /// @param x1 End of the band in data units.
    /// @param c Fill colour; spans are drawn under the series and markers.
    void addSpan(double x0, double x1, const QColor& c);

    /// Sets the heat-map layer, drawn under the series, with a colour bar right of the plot, and rescales the view.
    ///
    /// The grid has ny rows of nx cells, row-major from (x0, y0): cell (row, col) covers x0 + col * dx .. + dx
    /// and y0 + row * dy .. + dy, with dx = (x1 - x0) / nx and dy = (y1 - y0) / ny. Colours span the smallest to
    /// the largest finite value. Zoomed out, each pixel shows the largest cell it covers, so that a narrow peak
    /// stays visible.
    /// @param z The values, nx * ny of them, row by row.
    /// @param nx Cells per row (along x).
    /// @param ny Rows (along y).
    /// @param x0 Left edge of the grid in data units.
    /// @param x1 Right edge of the grid in data units.
    /// @param y0 Bottom edge of the grid in data units.
    /// @param y1 Top edge of the grid in data units.
    /// @param zLabel Label beside the colour bar; empty for none.
    /// @param logScale true to colour by log10 of the value (values below 1e-12 count as 1e-12).
    void setHeatmap(const QVector<float>& z, int nx, int ny, double x0, double x1, double y0, double y1,
                    const QString& zLabel = QString(), bool logScale = false);

    /// Returns the title drawn above the plot.
    QString title() const { return title_; }
    /// Returns the x axis label.
    QString xLabel() const { return xLabel_; }
    /// Returns the y axis label.
    QString yLabel() const { return yLabel_; }
    /// Tells whether the legend is shown.
    bool legendVisible() const { return legend_; }
    /// Tells whether one data unit is as long on the x axis as on the y axis.
    bool aspectLocked() const { return aspect_; }
    /// Sets the title drawn in bold above the plot.
    void setTitle(const QString& t) { title_ = t; invalidate(); }
    /// Sets the x axis label.
    void setXLabel(const QString& t) { xLabel_ = t; invalidate(); }
    /// Sets the y axis label.
    void setYLabel(const QString& t) { yLabel_ = t; invalidate(); }
    /// Sets the title and both axis labels at once.
    /// @param title Title above the plot.
    /// @param x X axis label.
    /// @param y Y axis label.
    void setLabels(const QString& title, const QString& x, const QString& y)
    {
        title_ = title;
        xLabel_ = x;
        yLabel_ = y;
        invalidate();
    }
    /// Locks the aspect ratio (equal data units per pixel on both axes, as for the ground track on the Satellites
    /// page) and rescales.
    void setAspectLocked(bool on) { aspect_ = on; autoScale(); }
    /// Shows or hides the legend (also from the right-click menu).
    void setLegendVisible(bool on) { legend_ = on; invalidate(); }
    /// Fixes the x range the automatic scale uses (it applies at the next rescale).
    /// @param a Left end in data units.
    /// @param b Right end in data units.
    void setFixedXRange(double a, double b) { fixX_ = true; fx0_ = a; fx1_ = b; }
    /// Fixes the y range the automatic scale uses (it applies at the next rescale).
    /// @param a Bottom in data units.
    /// @param b Top in data units.
    void setFixedYRange(double a, double b) { fixY_ = true; fy0_ = a; fy1_ = b; }
    /// Lets the automatic scale fit both axes to the data again.
    void clearFixedRanges() { fixX_ = fixY_ = false; }
    /// Makes the automatic y range always include 0 (it applies at the next rescale).
    void setYIncludesZero(bool on) { yZero_ = on; }
    /// Text of the x ticks and hover read-out, for an axis whose numbers are not what they mean (e.g. satAxisText()
    /// for a per-satellite bar chart).
    /// @param text Function from an x value to its text; an empty function restores the numbers.
    void setXTickText(std::function<QString(double)> text) { xTickText_ = std::move(text); invalidate(); }
    /// Sets the view directly. A range whose end is not above its start is left as it was. The view is not marked
    /// as the user's, so the next automatic rescale replaces it.
    /// @param x0 Left end in data units.
    /// @param x1 Right end.
    /// @param y0 Bottom.
    /// @param y1 Top.
    void setView(double x0, double x1, double y0, double y1);
    /// Fits the view to the data: 2 % margin on x and 6 % on y (none for a heat map alone), the fixed ranges and
    /// the zero line when set, a minimum span for constant data, and the locked aspect. Does nothing while the user's
    /// view is kept (setKeepUserView()).
    void autoScale();
    /// While on, a view the user zoomed or panned to survives the plot being refilled (live updates).
    /// Applies to every PlotWidget; MainWindow turns it on for a live run and off after it. A double click (or Reset
    /// view) returns a plot to the automatic scale.
    /// @param on true to keep the user's views.
    static void setKeepUserView(bool on);
    /// Locks the plot's view: the wheel, drags and double clicks no longer change it and the menu offers no legend, grid
    /// or view items. The hover read-out, a click (clicked()) and the rest of the menu, the window of its own above all,
    /// still work. A drag in progress ends. The wheel is left to the page, which scrolls.
    /// @param on true to lock, false to unlock.
    void setLocked(bool on);
    /// Tells whether the view is locked.
    bool isLocked() const { return locked_; }
    /// Returns the left end of the visible x range, in data units.
    double viewX0() const { return vx0_; }
    /// Returns the right end of the visible x range, in data units.
    double viewX1() const { return vx1_; }

    /// Preferred size: 420 x 260 pixels.
    QSize sizeHint() const override { return QSize(420, 260); }
    /// Smallest useful size: 200 x 140 pixels.
    QSize minimumSizeHint() const override { return QSize(200, 140); }

public slots:
    /// Sets the visible x range and marks the view as the user's. Used to link the time axes of several plots: the
    /// page connects one plot's xViewChanged() to the others' setXView().
    /// @param x0 Left end in data units.
    /// @param x1 Right end; ignored unless above x0.
    void setXView(double x0, double x1);   // used to link time axes (does not re-emit)
    /// Asks for a file name and saves the plot as it looks on screen as a PNG image (menu: Save image as PNG).
    void savePng();
    /// Copies the plot as it looks on screen to the clipboard as an image (menu: Copy image).
    void copyImage();
    /// Asks for a file name and writes the data as CSV (menu: Export data to CSV): one "series,x,y" row per point,
    /// then, if there is a heat map, one "x,y,z" row per cell at its centre.
    void exportCsv();

signals:
    /// Emitted when the left button is released after moving no more than about 5 pixels sideways (otherwise it is a
    /// box zoom), with the data coordinates of the release point. The Acquisition page uses it to select the satellite
    /// whose bar was clicked.
    /// @param x Data x.
    /// @param y Data y.
    void clicked(double x, double y);
    /// Emitted when the user changes the x range: pan, box or wheel zoom, double click or Reset view. Not emitted by
    /// setXView(), so linked plots do not echo each other.
    /// @param x0 New left end in data units.
    /// @param x1 New right end in data units.
    void xViewChanged(double x0, double x1);

protected:
    /// Copies the image of the plot (drawing it first with drawPlot() if it changed or the size or screen did), then
    /// draws the zoom box while dragging and the hover read-out on top.
    void paintEvent(QPaintEvent*) override;
    /// Starts a box zoom (left button) or a pan (right or middle button), or on a locked plot only a click.
    void mousePressEvent(QMouseEvent* e) override;
    /// Moves the hover read-out, pans the view while panning (emitting xViewChanged()) and stretches the zoom box.
    void mouseMoveEvent(QMouseEvent* e) override;
    /// Ends a drag: a box zoom (both axes, or x only for a flat box), a click (clicked()), or, for a right button
    /// that did not move, the context menu.
    void mouseReleaseEvent(QMouseEvent* e) override;
    /// Returns to the automatic scale, drops the user's view and emits xViewChanged().
    void mouseDoubleClickEvent(QMouseEvent* e) override;
    /// Zooms by 0.8 per wheel notch about the cursor: both axes, x only with Ctrl, y only with Shift.
    void wheelEvent(QWheelEvent* e) override;
    /// Hides the hover read-out when the mouse leaves the widget.
    void leaveEvent(QEvent* e) override;
    /// Frees the image of the plot while the widget is hidden (on another tab, say); the next paint draws it again.
    void hideEvent(QHideEvent* e) override;
    /// Redraws the plot when its palette, font or style changes.
    void changeEvent(QEvent* e) override;

private:
    /// A marker line: vertical at x = v or horizontal at y = v (data units), with colour, label and pen style.
    struct Line { bool vertical; double v; QColor c; QString label; Qt::PenStyle style; };
    /** @var Line::vertical
        True for a vertical line at x = v, false for a horizontal one at y = v. */
    /** @var Line::v
        Position of the line: x for a vertical line, y for a horizontal one (data units). */
    /** @var Line::c
        Colour of the line. */
    /** @var Line::label
        Text drawn beside the line; empty for none. */
    /** @var Line::style
        Pen style of the line (solid, dashed, ...). */
    /// A circle of radius r about (cx, cy), data units, with colour and label.
    struct Circle { double cx, cy, r; QColor c; QString label; };
    /** @var Circle::cx
        x of the centre (data units). */
    /** @var Circle::cy
        y of the centre (data units). */
    /** @var Circle::r
        Radius (data units). */
    /** @var Circle::c
        Colour of the circle. */
    /** @var Circle::label
        Text drawn beside the circle; empty for none. */
    /// A text at a data point, with its colour.
    struct Text { double x, y; QString text; QColor c; };
    /** @var Text::x
        x of the point the text is drawn at (data units). */
    /** @var Text::y
        y of the point the text is drawn at (data units). */
    /** @var Text::text
        The text. */
    /** @var Text::c
        Colour of the text. */
    /// A shaded x range x0 .. x1 (data units) with its fill colour.
    struct Span { double x0, x1; QColor c; };
    /** @var Span::x0
        Start of the shaded range (data units). */
    /** @var Span::x1
        End of the shaded range (data units). */
    /** @var Span::c
        Fill colour of the range. */

    /// Returns the frame the data are drawn in: the widget less the margins for the y tick labels and y label (left),
    /// the title (top), the x tick labels and x label (bottom) and the colour bar (right, only with a heat map).
    /// The left margin fits the widest y tick label of the current view.
    QRect plotRect() const;
    /// Converts data coordinates to widget pixels, clamped to +/-1e6 pixels.
    QPointF toPx(double x, double y) const;
    /// Converts widget pixels to data coordinates.
    QPointF toData(const QPointF& p) const;
    /// Computes the extent of the data that take part in the automatic scale: the finite points of every series
    /// (bars and sticks also include y = 0, bars get 0.6 data units of room on x), the circles and the heat map.
    /// An empty extent becomes 0 .. 1.
    /// @param x0 Receives the smallest x.
    /// @param x1 Receives the largest x.
    /// @param y0 Receives the smallest y.
    /// @param y1 Receives the largest y.
    void dataBounds(double& x0, double& x1, double& y0, double& y1) const;
    /// With the aspect locked, widens the x or the y range about its centre so that a data unit takes as many pixels
    /// on both axes.
    void applyAspect();
    /// Marks the image of the plot as out of date and schedules a repaint. Everything that changes what the plot
    /// shows calls it; what only moves the hover read-out or the zoom box calls update() instead.
    void invalidate();
    /// Draws the plot itself, as kept in cache_: the background, the heat map, spans, series, marker lines, circles
    /// and texts (clipped to the frame), then the axes and the legend.
    /// @param p Painter on the image.
    void drawPlot(QPainter& p);
    /// Draws one series into the frame r: only the points in the visible x range for a sorted series, decimated to
    /// the minimum and maximum of each pixel column when there are many.
    void drawSeries(QPainter& p, const Series& s, const QRect& r) const;
    /// Draws a polyline in the fastest way that looks the same: one screen pixel wide (a cosmetic pen, Qt's fast line
    /// drawing) when the line is a band of noise or at most 1.25 screen pixels wide; otherwise as segments with round
    /// caps, or for a see-through colour as one outline (overlapping segment ends would show darker).
    /// @param p The painter.
    /// @param poly The points, in widget pixels.
    /// @param c Colour.
    /// @param width Width in pixels (device-independent).
    /// @param dense The line is decimated to a band: most of its pixel columns span more than 6 screen pixels.
    static void strokeLine(QPainter& p, const QPolygonF& poly, const QColor& c, double width, bool dense);
    /// Draws a filled round dot at each point, by copying an image of the dot drawn once, and only one dot per
    /// screen pixel (dots on the same pixel cover the same area). Points outside the frame r widened by 5 pixels are
    /// left out.
    /// @param p The painter.
    /// @param pts The centres, in widget pixels.
    /// @param c Colour.
    /// @param radius Radius in pixels (device-independent).
    /// @param r The frame.
    static void drawDots(QPainter& p, const QVector<QPointF>& pts, const QColor& c, double radius, const QRect& r);
    /// Draws the visible part of the heat map, one image pixel per cell or fewer (max-pooled), and the colour bar.
    void drawHeatmap(QPainter& p, const QRect& r) const;
    /// Draws the grid: a line at every tick of both axes. It goes under the data.
    void drawGrid(QPainter& p, const QRect& r) const;
    /// Draws the axes with their tick marks and labels, the axis labels and the title.
    void drawAxes(QPainter& p, const QRect& r) const;
    /// Draws the legend box in the top right corner of the frame, for up to 16 named series.
    void drawLegend(QPainter& p, const QRect& r) const;
    /// Shows the right-click menu at a screen position.
    /// @param global Position in screen coordinates.
    void showMenu(const QPoint& global);
    /// Returns the hover read-out for a widget position: the cursor's data coordinates, the heat map value under it
    /// and the nearest point of any series within 9 pixels.
    /// @param pos Position in widget pixels.
    /// @return One or two lines of text.
    QString hoverText(const QPointF& pos) const;
    /// Chooses tick positions for a range: a step of 1, 2 or 5 times a power of ten giving about 'approx' ticks.
    /// @param a Start of the range.
    /// @param b End of the range.
    /// @param approx Wanted number of ticks.
    /// @param step Receives the step (1 for an empty or invalid range).
    /// @return The ticks inside the range (at most 200); none for an empty or invalid range.
    static QVector<double> ticks(double a, double b, int approx, double* step);
    /// Formats a tick value with just enough decimals for the step, or in 'g' format for very large or small values.
    /// @param v The value.
    /// @param step The tick step.
    /// @return The text.
    static QString tickLabel(double v, double step);
    /// Maps 0 .. 1 to the heat-map colour scale, from dark violet through blue, teal, green and orange to red.
    /// @param t Position on the scale; clamped to 0 .. 1.
    /// @return The colour.
    QColor colormap(double t) const;

    std::vector<Series> series_;    ///< Data series, drawn in this order.
    std::vector<Line> lines_;       ///< Vertical and horizontal marker lines.
    std::vector<Circle> circles_;   ///< Circles.
    std::vector<Text> texts_;       ///< Texts at data points.
    std::vector<Span> spans_;       ///< Shaded x ranges.

    // heat map
    QVector<float> hz_;             ///< Heat-map values, hny_ rows of hnx_, row 0 at hy0_; empty = no heat map.
    /// Heat-map grid size: hnx_ cells per row (along x), hny_ rows (along y).
    ///@{
    int hnx_ = 0, hny_ = 0;
    ///@}
    /// Heat-map extent in data units: x from hx0_ to hx1_, y from hy0_ to hy1_.
    ///@{
    double hx0_ = 0, hx1_ = 0, hy0_ = 0, hy1_ = 0;
    ///@}
    /// Smallest and largest finite heat-map value (hmin_, hmax_): the ends of the colour scale.
    ///@{
    float hmin_ = 0, hmax_ = 1;
    ///@}
    bool hlog_ = false;             ///< Colour by log10 of the value.
    QString hLabel_;                ///< Label of the colour bar.

    /// Title above the frame and the axis labels (properties title, xLabel, yLabel); empty ones take no room.
    ///@{
    QString title_, xLabel_, yLabel_;
    ///@}
    std::function<QString(double)> xTickText_;    ///< Custom x tick text (setXTickText()); empty for numbers.
    /// The visible ranges in data units: x from vx0_ to vx1_, y from vy0_ to vy1_.
    ///@{
    double vx0_ = 0, vx1_ = 1, vy0_ = 0, vy1_ = 1;
    ///@}
    /// fixX_, fixY_: autoScale() uses the fixed ranges below; yZero_: the automatic y range includes 0.
    ///@{
    bool fixX_ = false, fixY_ = false, yZero_ = false;
    ///@}
    /// Fixed ranges for autoScale(): x from fx0_ to fx1_, y from fy0_ to fy1_ (data units).
    ///@{
    double fx0_ = 0, fx1_ = 1, fy0_ = 0, fy1_ = 1;
    ///@}
    /// aspect_: equal scale on both axes; legend_: legend shown; grid_: dotted grid at the ticks.
    ///@{
    bool aspect_ = false, legend_ = true, grid_ = true;
    ///@}
    bool hasView_ = false;          ///< The view has been fitted since the last clear(); else paintEvent() fits it.
    bool userView_ = false;         ///< The user zoomed or panned (or setXView() was called) since the last reset.

    // interaction
    /// Kinds of mouse drag: None, Zoom (left button, box zoom), Pan (right or middle button) or Click (any button on a
    /// locked plot: nothing moves).
    enum Drag { None, Zoom, Pan, Click } drag_ = None;   ///< The drag in progress.
    bool locked_ = false;           ///< The view is locked (setLocked()).
    /// Where the button went down, and the last position seen while dragging (widget pixels).
    ///@{
    QPoint pressPos_, lastPos_;
    ///@}
    bool moved_ = false;            ///< The pan has moved more than 3 pixels: a right release is then no menu click.
    QPoint hover_;                  ///< Last mouse position over the widget (pixels), for the read-out.
    bool hovering_ = false;         ///< The mouse is over the widget.

    // drawing
    QPixmap cache_;                 ///< The plot as last drawn by drawPlot(), at the screen's pixel ratio.
    bool cacheValid_ = false;       ///< cache_ shows the plot as it is now; invalidate() clears it.
};

} // namespace gui
