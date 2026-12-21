/// @file Pvt.h
/// @brief Position, velocity and time (PVT): pseudoranges, corrections and the least-squares solution.
///
/// The last stage of the receiver. From the tracking channels (code-epoch timing, carrier frequency, C/N0, phase lock)
/// and the decoded navigation data (transmit-time reference, ephemeris, ionosphere parameters) it forms, at regular
/// measurement epochs, a pseudorange for every usable satellite and corrects it for the satellite clock (with the
/// relativistic term and TGD, or BGD for Galileo), the Earth's rotation during signal flight (Sagnac), the troposphere
/// (Saastamoinen) and the ionosphere (Klobuchar). Position and receiver clock bias follow by iterative weighted least
/// squares from the Earth's centre, with a fifth unknown for the Galileo minus GPS bias when both systems are used.
/// DOP values come from the cofactor matrix rotated to East/North/Up. A second least-squares fit on the carrier Doppler
/// gives velocity and clock drift, and detects the sign of the IF Doppler when it is set to Auto.
///
/// The receiver clock is the sample counter: rxTime(R) = t0 + R / fs for receiver sample R, with t0 fixed once from
/// the first solvable epoch, so the solved clock bias then drifts with the sampling clock's frequency error.
///
/// Two entry points:
/// - pvt::solve() solves a whole recording; Receiver::runPvt() calls it on the batch worker thread.
/// - pvt::LiveSolver extends a solution epoch by epoch; LiveEngine's pipeline thread calls it once per update.
///
/// Both fill a PvtOutput: one NavSolution per epoch, each with its SatObservation and LsqIteration records for the
/// Pseudoranges, Satellites and Position pages (the iterations appear on the Position page's Least-squares detail
/// tab), plus statistics over all fixes.
#pragma once

#include "Ephemeris.h"
#include "Geodesy.h"
#include "MathUtil.h"
#include "NavMessage.h"
#include "Settings.h"
#include "Tracking.h"

#include <QString>
#include <QStringList>
#include <array>
#include <functional>
#include <vector>

namespace gnss {

/// The measurement of one satellite at one measurement epoch, and every correction applied to it.
///
/// Built for each usable channel at each epoch by buildObservations(), which fills everything that does not depend on
/// the receiver position (times, satellite clock and state at transmission, carrier, signal quality, status). The
/// corrections, geometry, residual and weight are refreshed at every least-squares iteration and hold the values of
/// the final fix; the rate fields come from the velocity solution.
struct SatObservation
{
    int channel = -1;            ///< Index of the channel in the tracking and navigation vectors; -1 when unset
    int prn = 0;                 ///< Satellite id (GPS PRN, 100 + SVID for Galileo, 200 + channel + 8 for GLONASS)
    /// Measurement valid (timing, C/N0, health): inside the tracked interval, C/N0 at or above the threshold, phase
    /// locked (live mode only), near data that passed its check, and the satellite healthy.
    bool available = false;
    bool used = false;           ///< Used in the final position fix (available and not below the elevation mask)
    QString status;              ///< "OK", or why the measurement is not used, for display

    double txTime = 0;           ///< Satellite time of transmission (s of week; GLONASS: s of day), satellite's clock
    double txTimeGps = 0;        ///< txTime corrected for the satellite clock: system time of transmission (s)
    double rawPr = 0;            ///< c * (t_rx - t_tx)  (m)
    double satClock = 0;         ///< Total satellite clock correction (s), incl. relativistic and -TGD
    double satClockRel = 0;      ///< Relativistic part (s)
    double tgd = 0;              ///< Group delay (s): TGD for GPS, BGD(E1,E5b) for Galileo; included in satClock
    double satClkDrift = 0;      ///< Satellite clock drift (s/s)
    double prClockCorrected = 0; ///< rawPr + c * satClock (m)
    /// Ionospheric slant delay removed from the pseudorange (m)
    double iono = 0, tropo = 0;  ///< Tropospheric slant delay removed from the pseudorange (m)
    double sagnac = 0;           ///< Range change from earth rotation during signal flight (m)
    double correctedPr = 0;      ///< Pseudorange after all corrections (m): prClockCorrected - tropo - iono
    double geomRange = 0;        ///< |sat - rx| (m), with the satellite position rotated to the reception frame
    double residual = 0;         ///< Post-fit residual (m): correctedPr - geomRange - clock bias (- ISB for Galileo)
    double weight = 1;           ///< Least-squares weight: sin^2(el), at least 0.01, with elevation weighting; else 1

    /// Satellite position at transmission (ECEF, m)
    Vec3 satPosTx, satVelTx;     ///< Satellite velocity at transmission (ECEF, m/s)
    /// Satellite position rotated into the ECEF frame at reception (m); as satPosTx when Earth rotation is off
    Vec3 satPos, satVel;         ///< Satellite velocity rotated into the ECEF frame at reception (m/s)
    /// Elevation seen from the fix (rad)
    double el = 0, az = 0;       ///< Azimuth seen from the fix (rad), clockwise from north

    double carrFreq = 0;         ///< Tracking NCO frequency (Hz), interpolated to the epoch
    double doppler = 0;          ///< carrFreq - nominal IF (Hz); for GLONASS the IF of its frequency channel
    double prRate = 0;           ///< Measured pseudorange rate (m/s), corrected for the satellite clock drift
    double predRangeRate = 0;    ///< Geometric range rate from the solution (m/s)
    double predDoppler = 0;      ///< -predRangeRate / lambda (Hz)
    double rateResidual = 0;     ///< Velocity solution residual (m/s)
    /// C/N0 at the epoch's tracking index (dB-Hz)
    double cn0 = 0, pli = 0;     ///< Phase lock indicator at the epoch's tracking index
    double wavelength = kL1Wavelength;   ///< Carrier wavelength (m): L1 for GPS and Galileo; GLONASS: of its channel
    double adrCycles = 0;        ///< Accumulated Doppler (cycles, relative to IF), interpolated to the epoch
    int health = 0;              ///< Satellite health from the ephemeris; 0 = healthy
};

/// One iteration of the position least squares, kept for the Least-squares detail tab of the Position page.
struct LsqIteration
{
    int iter = 0;                ///< Iteration number, from 1
    Vec3 pos;                    ///< Position after this iteration's update (ECEF, m)
    double bias = 0;             ///< Receiver clock bias after the update (m)
    Vec3 dpos;                   ///< Position correction of this iteration (ECEF, m)
    double dbias = 0;            ///< Clock bias correction of this iteration (m)
    double isb = 0;              ///< Galileo minus GPS bias after the update (m)
    double stepNorm = 0;         ///< |dpos| (m); the iteration stops below 0.1 mm
    double rms = 0;              ///< RMS of the pre-fit residuals (m)
    int nSats = 0;               ///< Satellites (rows) in this iteration
    std::vector<int> prns;       ///< Satellite ids, in the row order of H and residuals
    std::vector<double> residuals;          ///< pre-fit residuals for this iteration
    /// Design matrix rows [ux, uy, uz, 1, g]: u is the unit vector from the satellite to the receiver and g is 1 for
    /// a Galileo satellite (column 5 is used with two constellations). Empty for fixes not recorded.
    std::vector<std::array<double, 5>> H;
};

/// The solution at one measurement epoch: position, clock, DOP, velocity and the observations behind them.
struct NavSolution
{
    int index = 0;               ///< Epoch number: index in the batch epoch list, or a running count in live mode
    double rxSample = 0;         ///< receiver sample index of the measurement epoch
    double rxTime = 0;           ///< Receiver clock time (s of week; s of day for GLONASS)
    double gpsTime = 0;          ///< rxTime - bias/c: system time of reception (s)
    bool valid = false;          ///< True when the position fix succeeded
    int nUsed = 0;               ///< Satellites used in the fix
    Vec3 pos;                    ///< Receiver position (ECEF, m)
    double bias = 0;             ///< Receiver clock bias (m), relative to rxTime
    double isb = 0;              ///< Galileo minus GPS: system time offset plus receiver delays (m)
    Geodetic llh;                ///< pos as latitude, longitude and height
    Vec3 enu;                    ///< pos relative to the mean position (East, North, Up, m)
    /// Geometric dilution of precision: sqrt of the trace of the position and clock cofactors
    double gdop = 0, pdop = 0, hdop = 0, vdop = 0, tdop = 0;   ///< Time (clock) dilution of precision
    /// @var pdop
    /// Position (3D) dilution of precision.
    /// @var hdop
    /// Horizontal dilution of precision, from the East and North cofactors.
    /// @var vdop
    /// Vertical dilution of precision, from the Up cofactor.
    double qEnu[4][4] = {};      ///< Cofactor matrix in local (E,N,U,clock) frame, unweighted: (H^T H)^-1 rotated
    double rms = 0;              ///< RMS of the post-fit residuals (m)
    bool velValid = false;       ///< True when the Doppler velocity was solved
    /// Receiver velocity (ECEF, m/s)
    Vec3 vel, velEnu;            ///< Receiver velocity in East/North/Up at the fix (m/s)
    double drift = 0;            ///< receiver clock drift (m/s)
    double velRms = 0;           ///< RMS of the velocity residuals (m/s)
    std::vector<SatObservation> obs;          ///< One per usable channel, in the order of PvtOutput::usableChannels
    std::vector<LsqIteration> iterations;     ///< The least-squares iterations of the fix
    QString message;             ///< Why the fix failed; empty when valid
};

/// Everything the PVT stage produces: the solution of every epoch and statistics over the valid ones.
///
/// Receiver::pvt holds the batch result. In live mode LiveEngine keeps one PvtOutput that LiveSolver::update()
/// extends, and copies it into each snapshot.
struct PvtOutput
{
    std::vector<NavSolution> sols;           ///< One per measurement epoch, oldest first
    std::vector<int> usableChannels;         ///< Channels with valid tracking, timing and a complete ephemeris
    int nValid = 0;                          ///< Valid fixes in sols
    Vec3 meanPos;                            ///< Mean ECEF position of the valid fixes (m)
    Geodetic meanLlh;                        ///< meanPos as latitude, longitude and height
    Utm utm;                                 ///< meanPos in UTM
    /// Scatter of the fixes about the mean: RMS in East (m)
    double stdE = 0, stdN = 0, stdU = 0;     ///< Scatter of the fixes about the mean: RMS in Up (m)
    /// CEP50: median horizontal distance of the fixes from the mean (m)
    double cep50 = 0, drms2 = 0, sep50 = 0;   ///< SEP50: median 3D distance of the fixes from the mean (m)
    /// Mean PDOP over the valid fixes
    double meanPdop = 0, meanHdop = 0, meanSats = 0;   ///< Mean number of satellites used per valid fix
    /// @var stdN
    /// Scatter of the fixes about the mean: RMS in North (m).
    /// @var drms2
    /// 2DRMS: twice the horizontal RMS scatter, 2 sqrt(stdE^2 + stdN^2) (m).
    /// @var meanHdop
    /// Mean HDOP over the valid fixes.
    double meanIsb = 0;          ///< mean Galileo minus GPS bias (m), with both constellations
    /// Usable satellites that are not Galileo: GPS, or GLONASS in a GLONASS-only run
    int nGps = 0, nGalileo = 0;  ///< Usable Galileo satellites
    double biasDrift = 0;        ///< Slope of the clock bias (m/s), by a straight-line fit over the valid fixes
    double meanDrift = 0;        ///< Mean Doppler-derived clock drift (m/s)
    /// Carrier frequency offset common to all satellites, Hz, as seen at IF: -meanDrift * dopplerSign / lambda_L1.
    double commonFreqOffset = 0;
    double effectiveIf = 0;      ///< Set IF plus commonFreqOffset (Hz): a check of the front end's frequency plan
    int dopplerSign = 1;         ///< Sign used for the IF Doppler: +1 normal, -1 inverted spectrum
    double signRms[2] = {0, 0};  ///< Velocity residual RMS for sign +1 / -1 (m/s), from the automatic detection
    bool signAuto = true;        ///< True when the sign is detected (setting Auto) rather than set by hand
    int weekNumber = -1;         ///< 10-bit GPS week from the first usable channel's ephemeris; -1 while unknown
    double firstGpsTime = 0;     ///< gpsTime of the first valid fix (s)
    QString error;               ///< Why no solution could be made; empty on success
    QStringList log;             ///< Lines for the log window (batch solve() only)
};

namespace pvt {

/// Mean phase lock indicator below which a live channel no longer counts as following a signal.
///
/// The indicator is S/(S+2N) per integration: 0.24 at 28 dB-Hz over 1 ms, and within about +/-0.03 of zero for noise
/// over 0.5 s. The live solver averages it over the last 0.5 s of each channel; LiveEngine compares the mean over the
/// last second with it to drop channels that have lost the signal.
constexpr double kLivePhaseLock = 0.12;

/// Solves a whole recording: position, clock and velocity at every measurement epoch, then the statistics.
///
/// Uses every channel with valid tracking, a time reference and a complete ephemeris. Each epoch's fix has five
/// unknowns when both GPS and Galileo are among the satellites it uses, else four. Epochs are spaced s.navSolPeriodMs
/// apart over the interval that all these channels cover, starting after s.bitSyncStartMs. The receiver time scale is
/// fixed from the first epoch that can be solved; every epoch's fix then starts from the previous one.
/// @param trk      Tracking results, one per channel.
/// @param nav      Navigation results, same indices as trk.
/// @param gnav     Data common to all satellites; its Klobuchar parameters are used when valid.
/// @param s        Settings: IF, sampling rate, epoch period, masks, corrections, Doppler sign.
/// @param progress If given, receives 0..95 and the epoch being solved (Receiver::runPvt() reports 100 itself).
///                 Called on the calling thread.
/// @return The solutions and statistics; PvtOutput::error is set when nothing could be solved.
PvtOutput solve(const std::vector<TrackingChannel>& trk, const std::vector<NavChannel>& nav,
                const GlobalNavData& gnav, const ReceiverSettings& s,
                const std::function<void(int percent, const QString& detail)>& progress = {});

/// Solves a stream epoch by epoch: every call adds the epochs that became available since the last one to
/// out.sols and refreshes the statistics, keeping the receiver clock continuous. Unlike solve() it needs no
/// interval common to all channels, so a satellite joining or leaving does not disturb the fixes before it.
///
/// Owned by LiveEngine and used only from its pipeline thread; a new one (default-constructed) starts each live run.
/// It remembers where it got to (the next epoch, the receiver time scale, the last fix and the Doppler sign); the
/// solutions themselves live in the PvtOutput passed in.
class LiveSolver
{
public:
    /// Solves the epochs from where the last call stopped up to the newest one every usable channel has reached.
    ///
    /// The first call goes back over the history already tracked (from s.bitSyncStartMs into each channel). The
    /// number of unknowns is chosen per epoch, from the systems whose satellites the fix uses. Measurements
    /// count only while the channel's phase lock holds (kLivePhaseLock).
    /// @param trk      Tracking window of each live channel.
    /// @param nav      Navigation results, same indices as trk.
    /// @param gnav     Data common to all satellites (Klobuchar parameters).
    /// @param s        Settings of the live run (sampling rate and IF of the stream).
    /// @param maxFixes Solutions to keep in out.sols; older ones are dropped once there are an eighth more.
    /// @param out      Solution kept from the previous calls: extended, trimmed and given fresh statistics. Its
    ///                 error, log and usableChannels are rebuilt on every call.
    void update(const std::vector<TrackingChannel>& trk, const std::vector<NavChannel>& nav,
                const GlobalNavData& gnav, const ReceiverSettings& s, int maxFixes, PvtOutput& out);

    /// Follows a replayed recording that was moved to another place (LiveEngine::seek()).
    ///
    /// The solutions from the new place on go, as that signal will be played again; those before it stay, and the
    /// next update() goes on from the new place. The receiver time scale is kept: it ties receiver time to the
    /// sample index, which holds anywhere in a recording, so the clock bias of the fixes to come continues that of
    /// the fixes kept. The Doppler sign is kept too, and the next fix starts from the last one kept.
    /// @param sample   The new place (receiver sample): solutions at or beyond it are removed.
    /// @param dataFrom First sample of the tracking data the next update() will see, when the channels started
    ///                 again (a place too far to track or go back to); negative when they kept their history. If the
    ///                 next epoch lies before it, the epochs start afresh from the new channels, which leaves out
    ///                 the stretch nothing was tracked in.
    /// @param s        Settings of the live run (the epoch period, and the IF for the statistics).
    /// @param out      The solution so far: trimmed, renumbered from the last one kept, and given fresh statistics.
    void moveTo(double sample, double dataFrom, const ReceiverSettings& s, PvtOutput& out);

private:
    bool haveEpoch_ = false;     ///< nextR_ has been set from the first update
    double nextR_ = 0;           ///< next measurement epoch (receiver sample)
    bool haveRef_ = false;       ///< The receiver time scale (trxRef_, Rref_) is fixed
    /// Receiver time (s) at receiver sample Rref_: rxTime(R) = trxRef_ + (R - Rref_) / fs
    double trxRef_ = 0, Rref_ = 0;   ///< Receiver sample at which the time scale was fixed
    bool havePrev_ = false;      ///< A previous fix exists to start the next one from
    Vec3 xPrev_;                 ///< Position of the last fix (ECEF, m)
    /// Clock bias of the last fix (m)
    double bPrev_ = 0, isbPrev_ = 0;   ///< Galileo minus GPS bias of the last fix (m)
    bool signKnown_ = false;     ///< The Doppler sign is set in the settings or has been detected
    double sign_ = 1.0;          ///< Doppler sign in use, +1 or -1
    int nextIndex_ = 0;          ///< NavSolution::index of the next solution
};

} // namespace pvt
} // namespace gnss
