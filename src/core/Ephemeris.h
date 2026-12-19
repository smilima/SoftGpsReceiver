/// @file Ephemeris.h
/// @brief Satellite position, velocity and clock from the broadcast ephemeris, and from the almanac.
///
/// The functions in gnss::orbit turn the orbit and clock parameters decoded by the navigation stage (Ephemeris,
/// GlonassEphemeris and AlmanacEntry in NavMessage.h) into an Earth-centred, Earth-fixed (ECEF, WGS-84) state at a
/// given time:
/// - satState() evaluates a GPS or Galileo Keplerian ephemeris (IS-GPS-200 Table 20-IV; Galileo uses the same
///   algorithm with its own gravitational and relativistic constants) and can record every intermediate value.
/// - correctedTransmitTime() removes the satellite clock offset from a transmit time tag.
/// - glonassState() and glonassTime() do the same for GLONASS by integrating the broadcast state vector.
/// - almanacPosition() predicts a coarse position from an almanac entry.
///
/// The PVT solver (Pvt.cpp) calls them for every satellite at every measurement epoch; the Satellites page calls
/// satState() with a step list to show the computation, and almanacPosition() to place satellites that are not tracked
/// on the sky plot. All functions are pure and may be called from any thread.
#pragma once

#include "MathUtil.h"
#include "NavMessage.h"

#include <QString>
#include <vector>

namespace gnss {

/// One line of the step-by-step IS-GPS-200 Table 20-IV computation.
///
/// satState() appends one per intermediate quantity when it is given a step list; the Satellites page lists them.
struct KeplerStep
{
    QString symbol;          ///< Name of the quantity as in the ICD table, e.g. "tk", "Ek", "X".
    QString description;     ///< What it is, with the formula used.
    double value;            ///< Its value, in the units below.
    QString units;           ///< Units of value ("m", "rad", "s", "rad/s", "m/s").
};

/// State of one satellite at one instant, as computed from its ephemeris.
///
/// Filled by orbit::satState() (GPS, Galileo) and orbit::glonassState() (GLONASS). The fields after clockDrift
/// describe the computation: the PVT solver keeps relativistic for display; tk, Ek and keplerIterations are not read
/// anywhere at present (the Satellites page shows the same values from the KeplerStep list).
struct SatState
{
    Vec3 pos;                ///< ECEF position at time t (m)
    Vec3 vel;                ///< ECEF velocity (m/s)
    /// Satellite clock offset (s): a_f0 + a_f1 dt + a_f2 dt^2 + relativistic - T_GD for GPS and Galileo (BGD(E1,E5b)
    /// in place of T_GD); -tau_n + gamma_n (t - t_b) for GLONASS. Subtract it from a satellite time tag to get system
    /// time.
    double clockBias = 0;
    double clockDrift = 0;   ///< Rate of change of clockBias (s/s)
    double relativistic = 0; ///< Relativistic part of clockBias, F e sqrt(A) sin E (s); 0 for GLONASS
    double tk = 0;           ///< Time from ephemeris reference epoch (s): t - toe, or t - t_b for GLONASS
    double Ek = 0;           ///< Eccentric anomaly (rad); 0 for GLONASS
    int keplerIterations = 0; ///< Iterations Kepler's equation took to converge (at most 30); 0 for GLONASS
};

namespace orbit {

/// Computes the satellite position, velocity and clock from the broadcast ephemeris at GPS time t (s of week).
///
/// Implements IS-GPS-200 Table 20-IV for the position, its time derivative for the velocity, and the clock correction
/// of IS-GPS-200 20.3.3.3.3.1 including the relativistic term and minus T_GD (the single-frequency L1 correction). For
/// a Galileo satellite (isGalileo(e.prn)) the Galileo values of mu and F are used, t is Galileo system time of week
/// and e.tgd holds BGD(E1,E5b).
/// @param e     Broadcast ephemeris of the satellite. Angles in radians, as decoded.
/// @param t     System time of transmission (s of week). The PVT solver passes the time already corrected for the
///              satellite clock (correctedTransmitTime()). Differences to toe and toc are wrapped into +/- half a week.
/// @param steps If not null, receives one KeplerStep per intermediate value, appended in the order computed.
/// @return The ECEF state of the satellite at t, in the frame of time t (no Earth-rotation correction).
SatState satState(const Ephemeris& e, double t, std::vector<KeplerStep>* steps = nullptr);

/// Satellite clock correction for a satellite-time tag t_sv; returns the corrected GPS time.
///
/// Solves t = t_sv - clockBias(t) by three fixed-point iterations of satState() (IS-GPS-200 20.3.3.3.3.1).
/// @param e         Broadcast ephemeris of the satellite (GPS or Galileo).
/// @param tsv       Transmit time as read from the satellite's own clock (s of week).
/// @param clockBias If not null, receives the satellite clock offset used (s), including the relativistic term and
///                  the group delay.
/// @return System time of transmission (s of week): tsv minus the clock offset.
double correctedTransmitTime(const Ephemeris& e, double tsv, double* clockBias = nullptr);

/// Computes a GLONASS satellite state at system time t (s of day) by integrating the broadcast state vector from t_b.
///
/// The equations of motion of the GLONASS ICD (central force, J2 and the broadcast luni-solar acceleration, in the
/// rotating frame) are integrated with fourth-order Runge-Kutta steps of at most 30 s. The result is in PZ-90, which is
/// taken as equal to WGS-84 (they differ by decimetres).
/// @param e Immediate data of the satellite: position (m), velocity (m/s) and acceleration (m/s^2) at t_b.
/// @param t GLONASS time (s of the day) at which the state is wanted.
/// @return Position, velocity and clock offset; tk holds t - t_b (s).
/// @note t - t_b is wrapped into +/-12 h (wrapHalfDay()), so a t just after midnight and a t_b just before it lie
///       minutes apart.
SatState glonassState(const GlonassEphemeris& e, double t);

/// Returns GLONASS system time from a satellite-time tag; *clockBias is tsv minus that time.
///
/// Applies the clock model of the GLONASS ICD: t = t_sv + tau_n - gamma_n (t_sv - t_b).
/// @param e         Immediate data of the satellite (tau_n in s, gamma_n dimensionless, t_b in s of day).
/// @param tsv       Transmit time as read from the satellite's clock (s of the day).
/// @param clockBias If not null, receives the satellite clock offset -tau_n + gamma_n (tsv - t_b) (s), with tsv - t_b
///                  wrapped into +/-12 h as in glonassState().
/// @return GLONASS system time of transmission (s of the day).
double glonassTime(const GlonassEphemeris& e, double tsv, double* clockBias = nullptr);

/// Computes an almanac-based position (no harmonic corrections) for sky-plot prediction.
///
/// Uses the Keplerian almanac elements with the IS-GPS-200 reference inclination of 0.30 semicircles plus deltaI. The
/// Kepler equation gets a fixed 20 iterations. Accurate to kilometres, which is enough to plot satellites that are not
/// tracked.
/// @param a Almanac entry of a GPS satellite (as decoded from subframes 4 and 5).
/// @param t GPS time of week (s) at which the position is wanted; t - toa is wrapped into +/- half a week.
/// @return ECEF position (m), or the origin when the entry has no semi-major axis.
Vec3 almanacPosition(const AlmanacEntry& a, double t);

} // namespace orbit
} // namespace gnss
