/// @file GlobeWidget.cpp
/// @brief Implementation of GlobeWidget: the orthographic view, the earth's image, the land data and the mouse.
///
/// The view is orthographic: a point p (ECEF) is drawn at (p.e, p.n) times the scale from the centre, where e and n
/// are east and north at the view centre, and it faces the viewer when p.u > 0, u being up there. The earth is
/// drawn backwards, pixel by pixel: each pixel inside the outline is a point of the sphere, whose latitude and
/// longitude pick its colour from the land mask, shaded by a light from the upper left. The coastlines and the grid
/// are lines on the sphere, cut where they pass over the edge to the far side.

#include "GlobeWidget.h"
#include "GuiUtil.h"
#include "PopOutWindow.h"
#include "core/Constants.h"
#include "core/Geodesy.h"

#include <QContextMenuEvent>
#include <QFile>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QToolTip>
#include <QWheelEvent>
#include <QtEndian>
#include <algorithm>
#include <cmath>
#include <vector>

using gnss::Vec3;

namespace gui {
namespace {

constexpr double kDeg = gnss::kPi / 180;     ///< Radians per degree.
/// Radius of the sphere drawn for the earth (m): its mean radius.
constexpr double kEarthRadius = 6371e3;
/// Distance from the earth's centre that just fits the widget at zoom 1 (m): beyond Galileo's orbit (29 600 km).
constexpr double kViewRadius = 30.5e6;
/// Size of the land mask: longitude by latitude, about 10 km per pixel at the equator.
constexpr int kMaskWidth = 4096, kMaskHeight = 2048;

/// The continents: the rings of land.bin, and the land mask drawn from them.
struct Land
{
    std::vector<qint16> q;      ///< Quantised longitude and latitude of every point, in pairs (see make_land.py).
    std::vector<Vec3> unit;     ///< Every point as a unit vector, ECEF axes.
    std::vector<int> start;     ///< Index of each ring's first point, then the number of points.
    QImage mask;                ///< kMaskWidth x kMaskHeight, alpha 255 on land; null when land.bin was unreadable.
};

/// Unit vector of a latitude and longitude, ECEF axes.
/// @param lat Latitude in radians.
/// @param lon Longitude in radians.
Vec3 unitVector(double lat, double lon)
{
    return {std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
}

/// Cross product a x b.
Vec3 cross(const Vec3& a, const Vec3& b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

/// Reads :/land.bin and draws the land mask from it, the rings filled by the even-odd rule (lakes are rings too).
/// @return The land; empty, with a null mask, if the resource is missing or malformed.
Land loadLand()
{
    Land l;
    QFile f(QStringLiteral(":/land.bin"));
    if (!f.open(QIODevice::ReadOnly)) return l;
    const QByteArray data = f.readAll();
    const auto* b = reinterpret_cast<const uchar*>(data.constData());
    const qsizetype size = data.size();
    if (size < 12 || data.left(8) != QByteArray("NELAND1", 8)) return l;
    const quint32 rings = qFromLittleEndian<quint32>(b + 8);
    qsizetype at = 12;
    for (quint32 r = 0; r < rings; ++r) {
        if (at + 4 > size) return Land();
        const quint32 n = qFromLittleEndian<quint32>(b + at);
        at += 4;
        if (n < 3 || at + qsizetype(n) * 4 > size) return Land();
        l.start.push_back(int(l.q.size() / 2));
        for (quint32 i = 0; i < 2 * n; ++i) l.q.push_back(qFromLittleEndian<qint16>(b + at + 2 * i));
        at += qsizetype(n) * 4;
    }
    l.start.push_back(int(l.q.size() / 2));
    // The points as unit vectors, and as an outline on the longitude/latitude grid of the mask
    QPainterPath path;
    path.setFillRule(Qt::OddEvenFill);
    l.unit.reserve(l.q.size() / 2);
    for (size_t r = 0; r + 1 < l.start.size(); ++r) {
        for (int i = l.start[r]; i < l.start[r + 1]; ++i) {
            const double lon = l.q[2 * size_t(i)] * 180.0 / 32767, lat = l.q[2 * size_t(i) + 1] * 90.0 / 32767;
            l.unit.push_back(unitVector(lat * kDeg, lon * kDeg));
            const QPointF m((lon + 180) / 360 * kMaskWidth, (90 - lat) / 180 * kMaskHeight);
            if (i == l.start[r]) path.moveTo(m);
            else path.lineTo(m);
        }
        path.closeSubpath();
    }
    l.mask = QImage(kMaskWidth, kMaskHeight, QImage::Format_Alpha8);
    l.mask.fill(0);
    {
        // Ended before the return, which may move the image
        QPainter p(&l.mask);
        p.setRenderHint(QPainter::Antialiasing);
        p.fillPath(path, QColor(255, 255, 255));
    }
    return l;
}

/// The continents, read on first use and kept for the program's life.
const Land& land()
{
    static const Land l = loadLand();
    return l;
}

/// Share of land, 0 to 1, at a latitude and longitude: the mask interpolated between its four nearest pixels.
/// @param mask The land mask (not null).
/// @param lat Latitude in radians.
/// @param lon Longitude in radians, -pi .. pi.
double landAt(const QImage& mask, double lat, double lon)
{
    const double u = (lon + gnss::kPi) * (kMaskWidth / (2 * gnss::kPi)) - 0.5;
    const double v = (gnss::kPi / 2 - lat) * (kMaskHeight / gnss::kPi) - 0.5;
    const double u0 = std::floor(u), v0 = std::floor(v);
    const double fu = u - u0, fv = v - v0;
    // Longitude wraps round; latitude stops at the poles
    const int i0 = (int(u0) % kMaskWidth + kMaskWidth) % kMaskWidth, i1 = (i0 + 1) % kMaskWidth;
    const int j0 = std::clamp(int(v0), 0, kMaskHeight - 1), j1 = std::clamp(int(v0) + 1, 0, kMaskHeight - 1);
    const uchar* r0 = mask.constScanLine(j0);
    const uchar* r1 = mask.constScanLine(j1);
    return ((r0[i0] * (1 - fu) + r0[i1] * fu) * (1 - fv) + (r1[i0] * (1 - fu) + r1[i1] * fu) * fv) / 255.0;
}

/// Appends the visible parts of a line on the unit sphere to out, as widget points.
///
/// A part ends where the line passes over the edge to the far side, at the edge. Points closer than minStep to the
/// last one kept are skipped, which thins the coastlines when the earth is small.
/// @param v The line's points in view coordinates (x right, y up, z towards the viewer: z > 0 is visible).
/// @param skip Per point i, whether the edge from point i to the next is left out; nullptr for none.
/// @param closed Whether the last point joins the first.
/// @param c Centre of the earth in widget pixels.
/// @param r Earth's radius in widget pixels.
/// @param minStep Smallest step kept, in widget pixels.
/// @param out The parts, appended.
void traceSphereLine(const std::vector<Vec3>& v, const std::vector<char>* skip, bool closed, const QPointF& c,
                     double r, double minStep, QVector<QPolygonF>& out)
{
    QPolygonF part;
    const auto end = [&] {
        if (part.size() >= 2) out << part;
        part.clear();
    };
    const auto add = [&](const Vec3& p, bool always) {
        const QPointF q(c.x() + r * p.x, c.y() - r * p.y);
        if (part.isEmpty() || always
            || std::abs(q.x() - part.last().x()) + std::abs(q.y() - part.last().y()) >= minStep)
            part << q;
    };
    // Where the edge from a to b crosses the plane z = 0, pushed out onto the sphere's outline
    const auto edge = [](const Vec3& a, const Vec3& b) {
        const Vec3 h = a + (b - a) * (a.z / (a.z - b.z));
        const double n = std::hypot(h.x, h.y);
        return n > 0 ? Vec3(h.x / n, h.y / n, 0) : h;
    };
    const int n = int(v.size());
    for (int i = 0; i < (closed ? n : n - 1); ++i) {
        const Vec3& a = v[size_t(i)];
        const Vec3& b = v[size_t((i + 1) % n)];
        if (skip && (*skip)[size_t(i)]) {
            end();
            continue;
        }
        if (a.z > 0 && b.z > 0) {
            if (part.isEmpty()) add(a, true);
            add(b, false);
        } else if (a.z > 0) {
            if (part.isEmpty()) add(a, true);
            add(edge(a, b), true);
            end();
        } else if (b.z > 0) {
            add(edge(a, b), true);
            add(b, false);
        }
    }
    end();
}

} // namespace

GlobeWidget::GlobeWidget(QWidget* parent) : QWidget(parent)
{
    setMouseTracking(true);   // move events without a button too, for the tooltips
    setMinimumSize(300, 300);
    settle_.setSingleShot(true);
    settle_.setInterval(200);
    connect(&settle_, &QTimer::timeout, this, [this] {
        interacting_ = false;
        update();
    });
    setView(0, 0, 1);
    userView_ = false;
}

void GlobeWidget::setData(const QVector<Sat>& sats)
{
    sats_ = sats;
    drawn_.clear();   // its indices were into the old satellites; the next paint fills it again
    update();
}

void GlobeWidget::setReceiver(double latDeg, double lonDeg, double height)
{
    const bool first = !hasRx_;
    hasRx_ = true;
    rxLat_ = latDeg;
    rxLon_ = lonDeg;
    rxHeight_ = height;
    rxUnit_ = unitVector(latDeg * kDeg, lonDeg * kDeg);
    // The first receiver turns to the centre, unless the user has turned the globe since it was cleared
    if (first && !userView_) {
        setView(latDeg, lonDeg, zoom_);
        userView_ = false;
    }
    update();
}

void GlobeWidget::clearReceiver()
{
    hasRx_ = false;
    update();
}

void GlobeWidget::clear()
{
    sats_.clear();
    drawn_.clear();
    hasRx_ = false;
    selected_ = 0;
    setView(0, 0, 1);
    userView_ = false;
}

void GlobeWidget::setView(double latDeg, double lonDeg, double zoom)
{
    lat0_ = std::clamp(latDeg, -90.0, 90.0) * kDeg;
    lon0_ = std::remainder(lonDeg, 360.0) * kDeg;
    zoom_ = std::clamp(zoom, 0.5, 400.0);
    // East, north and up at the view centre
    const double sl = std::sin(lat0_), cl = std::cos(lat0_), so = std::sin(lon0_), co = std::cos(lon0_);
    ax_.e = Vec3(-so, co, 0);
    ax_.n = Vec3(-sl * co, -sl * so, cl);
    ax_.u = Vec3(cl * co, cl * so, sl);
    userView_ = true;
    update();
}

double GlobeWidget::viewLat() const
{
    return lat0_ / kDeg;
}

double GlobeWidget::viewLon() const
{
    return lon0_ / kDeg;
}

void GlobeWidget::centreOnReceiver()
{
    if (hasRx_) setView(rxLat_, rxLon_, zoom_);
}

void GlobeWidget::showWholeView()
{
    if (hasRx_) setView(rxLat_, rxLon_, 1);
    else setView(viewLat(), viewLon(), 1);
}

void GlobeWidget::setOrbitsVisible(bool on)
{
    if (showOrbits_ == on) return;
    showOrbits_ = on;
    update();
    emit displayChanged();
}

void GlobeWidget::setSightLinesVisible(bool on)
{
    if (showSight_ == on) return;
    showSight_ = on;
    update();
    emit displayChanged();
}

void GlobeWidget::setPredictedVisible(bool on)
{
    if (showPredicted_ == on) return;
    showPredicted_ = on;
    update();
    emit displayChanged();
}

void GlobeWidget::setSelectedPrn(int prn)
{
    selected_ = prn;
    update();
}

void GlobeWidget::setTitle(const QString& t)
{
    title_ = t;
    update();
}

int GlobeWidget::titleHeight() const
{
    return title_.isEmpty() ? 0 : fontMetrics().height() + 6;
}

QPointF GlobeWidget::centre() const
{
    const int top = titleHeight();
    return QPointF(width() / 2.0, top + (height() - top) / 2.0);
}

double GlobeWidget::scale() const
{
    // kViewRadius fits the smaller side, less 8 px, at zoom 1
    const double half = std::min(width(), height() - titleHeight()) / 2.0 - 8;
    return zoom_ * std::max(half, 10.0) / kViewRadius;
}

Vec3 GlobeWidget::toView(const Vec3& p) const
{
    return Vec3(p.dot(ax_.e), p.dot(ax_.n), p.dot(ax_.u));
}

QPointF GlobeWidget::toScreen(const Vec3& ecef) const
{
    const Vec3 v = toView(ecef);
    const QPointF c = centre();
    const double s = scale();
    return QPointF(c.x() + s * v.x, c.y() - s * v.y);
}

bool GlobeWidget::behindEarth(const Vec3& ecef) const
{
    const Vec3 v = toView(ecef);
    return v.z < 0 && v.x * v.x + v.y * v.y < kEarthRadius * kEarthRadius;
}

bool GlobeWidget::isLand(double latDeg, double lonDeg)
{
    const Land& l = land();
    return !l.mask.isNull() && landAt(l.mask, latDeg * kDeg, std::remainder(lonDeg, 360.0) * kDeg) >= 0.5;
}

int GlobeWidget::landRingCount()
{
    return std::max(0, int(land().start.size()) - 1);
}

void GlobeWidget::drawEarth(double res)
{
    const QSize dev(std::max(1, int(std::ceil(width() * res))), std::max(1, int(std::ceil(height() * res))));
    if (earth_.size() != dev) earth_ = QImage(dev, QImage::Format_ARGB32_Premultiplied);
    earth_.setDevicePixelRatio(res);
    earth_.fill(Qt::transparent);
    earthLat_ = lat0_;
    earthLon_ = lon0_;
    earthScale_ = scale();
    earthRes_ = res;
    earthSize_ = size();
    const QPointF c = centre();
    const double r = earthScale_ * kEarthRadius;   // earth's radius in widget pixels
    const double rpx = r * res;                    // and in device pixels
    if (rpx < 1) return;

    // The sphere, pixel by pixel within the square around it: the view point (x, y, z) of each pixel, on the unit
    // sphere, gives its latitude and longitude and so its colour; the light from the upper left, in front, its shade
    const double cx = c.x() * res, cy = c.y() * res;
    const int x0 = std::max(0, int(std::floor(cx - rpx - 1)));
    const int x1 = std::min(dev.width() - 1, int(std::ceil(cx + rpx + 1)));
    const int y0 = std::max(0, int(std::floor(cy - rpx - 1)));
    const int y1 = std::min(dev.height() - 1, int(std::ceil(cy + rpx + 1)));
    const Land& l = land();
    const bool haveMask = !l.mask.isNull();
    const Vec3 light = Vec3(-0.45, 0.55, 0.70) / Vec3(-0.45, 0.55, 0.70).norm();
    const Vec3 e = ax_.e, n = ax_.n, u = ax_.u;
    for (int py = y0; py <= y1; ++py) {
        const double y = (cy - (py + 0.5)) / rpx;
        auto* line = reinterpret_cast<QRgb*>(earth_.scanLine(py));
        for (int px = x0; px <= x1; ++px) {
            const double x = (px + 0.5 - cx) / rpx;
            const double r2 = x * x + y * y;
            const double rr = std::sqrt(r2);
            // Share of the pixel inside the outline, for a smooth edge
            const double cover = std::clamp((1 - rr) * rpx + 0.5, 0.0, 1.0);
            if (cover <= 0) continue;
            const double z = r2 < 1 ? std::sqrt(1 - r2) : 0;
            const double X = x * e.x + y * n.x + z * u.x;
            const double Y = x * e.y + y * n.y + z * u.y;
            const double Z = x * e.z + y * n.z + z * u.z;
            const double lat = std::asin(std::clamp(Z, -1.0, 1.0)), lon = std::atan2(Y, X);
            const double landShare = haveMask ? landAt(l.mask, lat, lon) : 0;
            // Land is green, turning to the white of ice from 62 to 72 degrees of latitude; the sea is blue
            const double ice = std::clamp((std::abs(lat) / kDeg - 62) / 10, 0.0, 1.0);
            const double lr = 92 + 140 * ice, lg = 136 + 102 * ice, lb = 70 + 172 * ice;
            const double cr = 26 + (lr - 26) * landShare;
            const double cg = 74 + (lg - 74) * landShare;
            const double cb = 132 + (lb - 132) * landShare;
            const double k = (0.38 + 0.62 * std::max(0.0, x * light.x + y * light.y + z * light.z)) * cover;
            line[px] = qRgba(int(cr * k + 0.5), int(cg * k + 0.5), int(cb * k + 0.5), int(255 * cover + 0.5));
        }
    }

    // Lines on the sphere: a grid every 30 degrees (the equator and the prime meridian stronger), then the coastlines
    QPainter p(&earth_);
    p.setRenderHint(QPainter::Antialiasing);
    const double minStep = 0.8 / res;
    std::vector<Vec3> v;
    QVector<QPolygonF> faint, strong;
    for (int lat = -60; lat <= 60; lat += 30) {
        v.clear();
        for (int lon = -180; lon < 180; lon += 2) v.push_back(toView(unitVector(lat * kDeg, lon * kDeg)));
        traceSphereLine(v, nullptr, true, c, r, minStep, lat == 0 ? strong : faint);
    }
    for (int lon = -180; lon < 180; lon += 30) {
        v.clear();
        for (int lat = -90; lat <= 90; lat += 2) v.push_back(toView(unitVector(lat * kDeg, lon * kDeg)));
        traceSphereLine(v, nullptr, false, c, r, minStep, lon == 0 ? strong : faint);
    }
    p.setPen(QPen(QColor(255, 255, 255, 40), 0));
    for (const QPolygonF& part : faint) p.drawPolyline(part);
    p.setPen(QPen(QColor(255, 255, 255, 80), 0));
    for (const QPolygonF& part : strong) p.drawPolyline(part);
    // Coastlines: every ring but its edges along the 180th meridian and the south pole, where Natural Earth cuts
    // the polygons that cross them
    QVector<QPolygonF> coast;
    std::vector<char> skip;
    for (size_t ring = 0; ring + 1 < l.start.size(); ++ring) {
        const int a = l.start[ring], b = l.start[ring + 1];
        v.clear();
        skip.clear();
        for (int i = a; i < b; ++i) {
            v.push_back(toView(l.unit[size_t(i)]));
            const int j = i + 1 < b ? i + 1 : a;
            const qint16 loi = l.q[2 * size_t(i)], loj = l.q[2 * size_t(j)];
            const qint16 lai = l.q[2 * size_t(i) + 1], laj = l.q[2 * size_t(j) + 1];
            skip.push_back((std::abs(loi) == 32767 && loi == loj) || (lai < -32700 && laj < -32700));
        }
        traceSphereLine(v, &skip, true, c, r, minStep, coast);
    }
    p.setPen(QPen(QColor(20, 44, 24, 190), 0));
    for (const QPolygonF& part : coast) p.drawPolyline(part);
}

void GlobeWidget::paintEvent(QPaintEvent*)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QPointF c = centre();
    const double s = scale();
    const double r = s * kEarthRadius;   // earth's radius in widget pixels
    // Space: dark blue round the earth, almost black in the corners
    QRadialGradient space(c, std::hypot(width(), height()) * 0.6);
    space.setColorAt(0, QColor(22, 32, 56));
    space.setColorAt(1, QColor(5, 8, 15));
    p.fillRect(rect(), space);
    drawn_.clear();
    if (width() < 60 || height() - titleHeight() < 60) return;
    const QColor text(222, 230, 242);
    const QFontMetrics fm(font());

    // A thin glow of the atmosphere, then the earth: drawn again when the view or the size changed, at half
    // resolution while it is moved if it is large
    const double glow = r + std::max(3.0, 0.045 * r);
    QRadialGradient air(c, glow);
    air.setColorAt(r / glow, QColor(120, 170, 255, 120));
    air.setColorAt(1, QColor(120, 170, 255, 0));
    p.setPen(Qt::NoPen);
    p.setBrush(air);
    p.drawEllipse(c, glow, glow);
    const double dpr = devicePixelRatioF();
    const double pixels = std::min(gnss::kPi * r * r, double(width()) * height()) * dpr * dpr;
    const double res = interacting_ && pixels > 250000 ? dpr / 2 : dpr;
    if (earth_.isNull() || earthLat_ != lat0_ || earthLon_ != lon0_ || earthScale_ != s || earthRes_ != res
        || earthSize_ != size())
        drawEarth(res);
    p.setRenderHint(QPainter::SmoothPixmapTransform, res != dpr);
    p.drawImage(QPointF(0, 0), earth_);

    // Draws a line through space, solid where it is in view and with 'behind' where the earth hides it (or not at
    // all with Qt::NoPen)
    const auto spaceLine = [&](const QVector<Vec3>& pts, const QPen& front, const QPen& behind) {
        QPolygonF part;
        bool hidden = false;
        const auto end = [&] {
            if (part.size() >= 2 && (!hidden || behind.style() != Qt::NoPen)) {
                p.setPen(hidden ? behind : front);
                p.drawPolyline(part);
            }
            part.clear();
        };
        for (int i = 0; i + 1 < pts.size(); ++i) {
            const bool h = behindEarth((pts[i] + pts[i + 1]) * 0.5);
            if (h != hidden && !part.isEmpty()) {
                end();
            }
            hidden = h;
            if (part.isEmpty()) part << toScreen(pts[i]);
            part << toScreen(pts[i + 1]);
        }
        end();
    };
    const auto withAlpha = [](QColor col, int a) {
        col.setAlpha(a);
        return col;
    };
    p.setBrush(Qt::NoBrush);
    // Orbits: the circle through the satellite in its orbit's plane
    if (showOrbits_)
        for (const Sat& sat : sats_) {
            if (!shown(sat) || sat.orbitNormal.norm() == 0) continue;
            const double radius = sat.pos.norm();
            if (radius == 0) continue;
            const Vec3 a = sat.pos / radius;
            Vec3 b = cross(sat.orbitNormal / sat.orbitNormal.norm(), a);
            if (b.norm() < 1e-6) continue;
            b = b / b.norm();
            QVector<Vec3> ring;
            for (int deg = 0; deg <= 360; deg += 2)
                ring << (a * std::cos(deg * kDeg) + b * std::sin(deg * kDeg)) * radius;
            const bool sel = sat.prn == selected_;
            spaceLine(ring, QPen(withAlpha(sat.color, sel ? 255 : 150), sel ? 2 : 0),
                      QPen(withAlpha(sat.color, sel ? 110 : 45), 0, Qt::DotLine));
        }
    // Lines of sight from the receiver, in a lighter shade that shows over the earth, left out where it hides them
    const Vec3 rx = rxUnit_ * kEarthRadius;
    if (hasRx_ && showSight_)
        for (const Sat& sat : sats_) {
            if (!shown(sat) || !sat.sightLine) continue;
            QVector<Vec3> line;
            for (int i = 0; i <= 48; ++i) line << rx + (sat.pos - rx) * (i / 48.0);
            const bool sel = sat.prn == selected_;
            spaceLine(line, QPen(withAlpha(sat.color.lighter(150), sel ? 255 : 210), sel ? 2 : 1.2), QPen(Qt::NoPen));
        }
    // The receiver: a red dot in a white ring, faint on the far side
    if (hasRx_) {
        const QPointF q = toScreen(rx);
        const bool far = toView(rx).z < 0;
        p.setPen(QPen(withAlpha(QColor(30, 30, 30), far ? 90 : 255), 1.5));
        p.setBrush(withAlpha(Qt::white, far ? 90 : 255));
        p.drawEllipse(q, 6, 6);
        p.setPen(Qt::NoPen);
        p.setBrush(withAlpha(QColor(220, 30, 30), far ? 90 : 255));
        p.drawEllipse(q, 3.2, 3.2);
        if (!far) {
            p.setPen(text);
            p.drawText(q + QPointF(10, -8), tr("Receiver"));
        }
    }
    // Satellites, those behind the earth first and faint: GLONASS a triangle, Galileo a rounded square, GPS a circle,
    // with the short label inside (white on a filled symbol); a hollow (predicted) one is filled with the dark of space
    QFont small = font();
    small.setBold(true);
    small.setPointSizeF(font().pointSizeF() * 0.8);
    int gps = 0, galileo = 0, glonass = 0;
    for (int pass = 0; pass < 2; ++pass)
        for (int i = 0; i < sats_.size(); ++i) {
            const Sat& sat = sats_[i];
            if (!shown(sat)) continue;
            const bool hidden = behindEarth(sat.pos);
            if (hidden != (pass == 0)) continue;
            const QPointF q = toScreen(sat.pos);
            const bool gal = gnss::isGalileo(sat.prn);
            const bool glo = gnss::isGlonass(sat.prn);
            if (sat.filled) ++(glo ? glonass : gal ? galileo : gps);
            const int a = hidden ? 90 : 255;
            const QColor outline = sat.filled ? sat.color.darker(150) : QColor(175, 180, 190);
            p.setPen(QPen(withAlpha(outline, a), 1.5));
            p.setBrush(withAlpha(sat.filled ? sat.color : QColor(10, 15, 28), a));
            if (glo) p.drawPolygon(QPolygonF({q + QPointF(0, -13), q + QPointF(14, 10), q + QPointF(-14, 10)}));
            else if (gal) p.drawRoundedRect(QRectF(q.x() - 11, q.y() - 9, 22, 18), 3, 3);
            else p.drawEllipse(q, 9, 9);
            p.setPen(withAlpha(sat.filled ? Qt::white : QColor(200, 205, 215), a));
            p.setFont(small);
            p.drawText(QRectF(q.x() - 12, q.y() - 9, 24, 18), Qt::AlignCenter, satLabel(sat.prn));
            p.setFont(font());
            if (sat.prn == selected_) {
                p.setPen(QPen(QColor(255, 220, 60), 2));
                p.setBrush(Qt::NoBrush);
                p.drawEllipse(q, 15, 15);
            }
            drawn_.push_back({i, q});
        }
    // Legend in the lower left corner: what filled, grey and hollow mean, then one line per system with its symbol
    // and the number of filled satellites; a hint in the lower right
    p.setFont(font());
    if (!sats_.isEmpty()) {
        const int lh = fm.height() + 4;
        const QPointF t(14, height() - 3 * lh), g(14, height() - 2 * lh), b(14, height() - lh);
        p.setPen(withAlpha(text, 170));
        p.drawText(QPointF(8, height() - 4 * lh + fm.ascent() / 2.0 - 1),
                   tr("filled: used in the fix, grey: not used, hollow: predicted"));
        p.setPen(QPen(text, 1));
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(QPolygonF({t + QPointF(0, -6), t + QPointF(6, 5), t + QPointF(-6, 5)}));
        p.drawEllipse(g, 5, 5);
        p.drawRoundedRect(QRectF(b.x() - 6, b.y() - 5, 12, 10), 2, 2);
        p.drawText(QPointF(26, t.y() + fm.ascent() / 2.0 - 1), tr("GLONASS: %1").arg(glonass));
        p.drawText(QPointF(26, g.y() + fm.ascent() / 2.0 - 1), tr("GPS: %1").arg(gps));
        p.drawText(QPointF(26, b.y() + fm.ascent() / 2.0 - 1), tr("Galileo: %1").arg(galileo));
    }
    // The hint only where it clears the legend
    const QString hint = tr("Drag to turn, wheel to zoom, double-click to centre the receiver");
    if (fm.horizontalAdvance(hint) < width() - 150) {
        p.setPen(withAlpha(text, 130));
        p.drawText(QRectF(0, height() - fm.height() - 4, width() - 10, fm.height()), Qt::AlignRight | Qt::AlignVCenter,
                   hint);
    }
    if (!title_.isEmpty()) {
        QFont f = font();
        f.setBold(true);
        p.setFont(f);
        p.setPen(text);
        p.drawText(QRect(0, 3, width(), fm.height() + 2), Qt::AlignCenter, title_);
    }
}

int GlobeWidget::satAt(const QPointF& p) const
{
    // Backwards: the satellite drawn last is on top. 11 px is about the size of a symbol.
    for (int i = int(drawn_.size()) - 1; i >= 0; --i)
        if (std::hypot(drawn_[i].second.x() - p.x(), drawn_[i].second.y() - p.y()) < 11) return drawn_[i].first;
    return -1;
}

void GlobeWidget::moving()
{
    interacting_ = true;
    settle_.start();
}

void GlobeWidget::mousePressEvent(QMouseEvent* e)
{
    if (e->button() != Qt::LeftButton) return;
    dragging_ = true;
    dragged_ = false;
    pressPos_ = e->position();
    pressLat_ = lat0_;
    pressLon_ = lon0_;
}

void GlobeWidget::mouseMoveEvent(QMouseEvent* e)
{
    if (dragging_ && (e->buttons() & Qt::LeftButton)) {
        const QPointF d = e->position() - pressPos_;
        if (!dragged_ && std::abs(d.x()) + std::abs(d.y()) > 3) dragged_ = true;
        if (!dragged_) return;
        QToolTip::hideText();
        // Radians per pixel: the surface follows the mouse on a large earth; a small one turns a little faster
        const double k = 1.0 / std::max(scale() * kEarthRadius, 0.25 * std::min(width(), height()));
        setView((pressLat_ + d.y() * k) / kDeg, (pressLon_ - d.x() * k) / kDeg, zoom_);
        moving();
        return;
    }
    const int i = satAt(e->position());
    if (i >= 0) {
        const Sat& s = sats_[i];
        // Name, height and the point below it, then the caller's extra text
        const gnss::Geodetic g = gnss::geo::ecefToGeodetic(s.pos);
        const QString tip = QStringLiteral("%1\nheight %2 km above %3°, %4°\n%5").arg(satFullName(s.prn))
                                .arg(g.h / 1e3, 0, 'f', 0).arg(g.lat / kDeg, 0, 'f', 1).arg(g.lon / kDeg, 0, 'f', 1)
                                .arg(s.tip);
        QToolTip::showText(e->globalPosition().toPoint(), tip.trimmed(), this);
        return;
    }
    const Vec3 rx = rxUnit_ * kEarthRadius;
    const QPointF q = toScreen(rx);
    if (hasRx_ && toView(rx).z >= 0 && std::hypot(q.x() - e->position().x(), q.y() - e->position().y()) < 8) {
        QToolTip::showText(e->globalPosition().toPoint(),
                           tr("Receiver\n%1°, %2°, height %3 m").arg(rxLat_, 0, 'f', 6).arg(rxLon_, 0, 'f', 6)
                               .arg(rxHeight_, 0, 'f', 1), this);
        return;
    }
    QToolTip::hideText();
}

void GlobeWidget::mouseReleaseEvent(QMouseEvent* e)
{
    if (e->button() != Qt::LeftButton || !dragging_) return;
    dragging_ = false;
    if (dragged_) return;
    const int i = satAt(e->position());
    if (i >= 0) emit satelliteClicked(sats_[i].prn);
}

void GlobeWidget::mouseDoubleClickEvent(QMouseEvent* e)
{
    if (e->button() == Qt::LeftButton) centreOnReceiver();
}

void GlobeWidget::wheelEvent(QWheelEvent* e)
{
    const double steps = e->angleDelta().y() / 120.0;
    const double zoom = std::clamp(zoom_ * std::pow(1.2, steps), 0.5, 400.0);
    e->accept();
    if (zoom == zoom_) return;
    // Over the earth, turn the view centre towards the point under the mouse by as much as keeps that point where
    // it is: at angle t from the centre it is drawn at r sin(t), so after zooming it must be at angle
    // asin(sin(t) / ratio)
    double lat = lat0_, lon = lon0_;
    const QPointF c = centre();
    const double r = scale() * kEarthRadius;
    const double x = (e->position().x() - c.x()) / r, y = (c.y() - e->position().y()) / r;
    if (x * x + y * y < 1) {
        const Vec3 at = ax_.e * x + ax_.n * y + ax_.u * std::sqrt(1 - x * x - y * y);
        const double t = std::acos(std::clamp(at.dot(ax_.u), -1.0, 1.0));
        if (t > 1e-9) {
            const double turn = t - std::asin(std::clamp(std::sin(t) * zoom_ / zoom, -1.0, 1.0));
            const Vec3 towards = (at - ax_.u * std::cos(t)) / std::sin(t);
            const Vec3 centreNow = ax_.u * std::cos(turn) + towards * std::sin(turn);
            lat = std::asin(std::clamp(centreNow.z, -1.0, 1.0));
            lon = std::atan2(centreNow.y, centreNow.x);
        }
    }
    setView(lat / kDeg, lon / kDeg, zoom);
    moving();
}

void GlobeWidget::contextMenuEvent(QContextMenuEvent* e)
{
    QMenu m(this);
    QAction* centreItem = m.addAction(tr("Centre the receiver"), this, &GlobeWidget::centreOnReceiver);
    centreItem->setEnabled(hasRx_);
    m.addAction(tr("Whole view"), this, &GlobeWidget::showWholeView);
    m.addSeparator();
    const auto toggle = [&](const QString& name, bool on, void (GlobeWidget::*set)(bool)) {
        QAction* a = m.addAction(name);
        a->setCheckable(true);
        a->setChecked(on);
        connect(a, &QAction::toggled, this, set);
    };
    toggle(tr("Orbits"), showOrbits_, &GlobeWidget::setOrbitsVisible);
    toggle(tr("Lines of sight"), showSight_, &GlobeWidget::setSightLinesVisible);
    toggle(tr("Satellites predicted from the almanac"), showPredicted_, &GlobeWidget::setPredictedVisible);
    m.addSeparator();
    PopOutWindow::addMenuAction(m, this);
    m.exec(e->globalPos());
}

} // namespace gui
