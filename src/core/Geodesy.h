/// @file Geodesy.h
/// @brief Coordinate frames, atmosphere models and time conversions used by the position solution.
///
/// The functions in gnss::geo convert between ECEF (WGS-84), geodetic latitude/longitude/height, local East/North/Up
/// and UTM; compute azimuth and elevation of a satellite; rotate a position for the Earth's rotation during signal
/// flight (Sagnac correction); model the tropospheric (Saastamoinen) and ionospheric (Klobuchar) delays; and convert
/// GPS week and time of week to calendar time with the GPS-UTC leap seconds.
///
/// The PVT solver (Pvt.cpp) uses the frame conversions and corrections at every epoch; the GUI pages and the command
/// line program use the display helpers (formatDms(), toUtm(), gpsToDateTime(), leapSeconds()). All angles are in
/// radians unless stated otherwise. All functions are pure and may be called from any thread.
#pragma once

#include "MathUtil.h"

#include <QDateTime>
#include <QString>

namespace gnss {

/// Geodetic coordinates on the WGS-84 ellipsoid.
struct Geodetic
{
    double lat = 0;   ///< Geodetic latitude (rad), positive north
    double lon = 0;   ///< Longitude (rad), positive east
    double h = 0;     ///< Height (m) above the WGS-84 ellipsoid
};

/// A Universal Transverse Mercator grid position, as computed by geo::toUtm().
struct Utm
{
    int zone = 0;                       ///< UTM zone, 1 to 60 (with the Norway and Svalbard exceptions)
    QChar band;                         ///< Latitude band letter, C to X (8 degree bands from 80 S)
    bool north = true;                  ///< True in the northern hemisphere
    /// Easting (m), including the 500 km false easting
    double easting = 0, northing = 0;   ///< Northing (m); southern northings include 10 000 km false northing
};

namespace geo {

/// Converts an ECEF position to geodetic latitude, longitude and height on WGS-84.
/// @param p ECEF position (m).
/// @return Geodetic coordinates; all zero at (or within a nanometre of) the Earth's centre.
Geodetic ecefToGeodetic(const Vec3& p);
/// Converts geodetic coordinates on WGS-84 to an ECEF position (m).
/// @param g Latitude and longitude (rad) and ellipsoidal height (m).
/// @return ECEF position (m).
Vec3 geodeticToEcef(const Geodetic& g);
/// Rotates an ECEF difference vector into the local East/North/Up frame at the given place.
/// @param d   ECEF difference vector (any unit, e.g. m or m/s).
/// @param lat Geodetic latitude of the local frame's origin (rad).
/// @param lon Longitude of the local frame's origin (rad).
/// @return The same vector as (East, North, Up) in x, y, z, in the unit of d.
Vec3 ecefToEnu(const Vec3& d, double lat, double lon);
/// Computes azimuth and elevation of a satellite seen from a receiver (rad).
/// @param rx  Receiver ECEF position (m). Its geodetic latitude and longitude define the local horizon.
/// @param sat Satellite ECEF position (m), in the same frame as rx.
/// @param az  If not null, receives the azimuth (rad), clockwise from north, 0 to 2 pi.
/// @param el  If not null, receives the elevation above the local horizon (rad), -pi/2 to pi/2.
void azimuthElevation(const Vec3& rx, const Vec3& sat, double* az, double* el);
/// Rotates an ECEF vector about the z axis by the angle the Earth turns in travelTime (Sagnac / earth-rotation
/// correction).
///
/// A satellite position computed in the ECEF frame of the transmit time is expressed in the ECEF frame of the
/// reception time, travelTime later: the matrix R3(omega_e tau) of the help page.
/// @param p          ECEF vector at transmission (m or m/s).
/// @param travelTime Signal travel time tau (s), typically 0.065 to 0.09 s.
/// @return The vector in the ECEF frame at reception.
Vec3 rotateEarth(const Vec3& p, double travelTime);

/// Saastamoinen model with a standard atmosphere (returns slant delay in m).
///
/// Pressure and temperature come from a standard atmosphere at the given height, with 50 % relative humidity; the
/// hydrostatic and wet zenith delays are mapped to the slant with 1 / cos(zenith angle).
/// @param lat Geodetic latitude (rad).
/// @param h   Height (m); the model returns 0 below -100 m or above 10 km.
/// @param el  Elevation of the satellite (rad); the model returns 0 at or below the horizon.
/// @return Slant tropospheric delay (m), to be subtracted from the pseudorange.
double tropoSaastamoinen(double lat, double h, double el);
/// Klobuchar broadcast model (returns slant delay on L1 in m).
///
/// Implements the single-frequency user algorithm of IS-GPS-200 20.3.3.5.2.5 with the coefficients broadcast in
/// subframe 4 page 18. The delay is for the L1 frequency, so it also serves Galileo E1.
/// @param alpha  Amplitude coefficients alpha0..alpha3 (s, s/semicircle, s/semicircle^2, s/semicircle^3).
/// @param beta   Period coefficients beta0..beta3 (s, s/semicircle, ...).
/// @param lat    Receiver geodetic latitude (rad).
/// @param lon    Receiver longitude (rad).
/// @param az     Azimuth of the satellite (rad).
/// @param el     Elevation of the satellite (rad); the model returns 0 at or below the horizon.
/// @param gpsTow GPS time of week (s); only its time of day matters.
/// @return Slant ionospheric delay on L1 (m), to be subtracted from the pseudorange.
double ionoKlobuchar(const double alpha[4], const double beta[4], double lat, double lon,
                     double az, double el, double gpsTow);

/// Converts geodetic latitude and longitude to UTM on WGS-84.
///
/// The zone follows from the longitude, with the Norway (32V) and Svalbard (31X to 37X) exceptions; the projection is
/// the transverse Mercator series with scale factor 0.9996 and a 500 km false easting.
/// @param latRad Geodetic latitude (rad).
/// @param lonRad Longitude (rad).
/// @return Zone, band, hemisphere, easting and northing (m).
Utm toUtm(double latRad, double lonRad);

/// Periods of 1024 weeks offered for the 10-bit week GPS broadcasts, i.e. 0 to 3 rollovers: they begin in January 1980,
/// August 1999, April 2019 and November 2038, and the last ends in July 2058.
constexpr int kWeekPeriods = 4;

/// GPS week/time-of-week to calendar time, on the GPS time scale (no leap seconds).
///
/// The result is labelled UTC but runs on GPS time: subtract leapSeconds() to get UTC.
/// @param fullWeek Full GPS week number counted from 6 January 1980 (add 1024 per rollover to a 10-bit week).
/// @param tow      Time of week (s); rounded to the millisecond.
/// @return GPS time as a QDateTime with UTC time spec.
QDateTime gpsToDateTime(int fullWeek, double tow);
/// Returns GPS minus UTC in whole seconds (the leap seconds since 1980) at a moment on the GPS time scale.
///
/// From a fixed table that ends with the leap second of 1 January 2017 (18 s); a leap second announced later needs a
/// new row. Any later moment, also one in the future, has the 18 s of the last row.
/// @param gpsTime Moment on the GPS time scale, as returned by gpsToDateTime().
/// @return Leap seconds in force, 0 before July 1981.
int leapSeconds(const QDateTime& gpsTime);

/// Formats an angle as degrees (with a degree sign), minutes and seconds, followed by a hemisphere letter.
/// @param rad   Angle (rad).
/// @param isLat True for a latitude (N/S), false for a longitude (E/W).
/// @return The formatted text; seconds have four decimals.
QString formatDms(double rad, bool isLat);

} // namespace geo
} // namespace gnss
