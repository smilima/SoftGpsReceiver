/// @file Pvt.cpp
/// @brief Measurement epochs, pseudorange corrections, least-squares position and Doppler velocity.
///
/// The file-local helpers do the work for both entry points:
/// - buildObservations() interpolates each channel's transmit time, carrier and accumulated Doppler to the epoch,
///   evaluates the satellite orbit and clock at transmission, and decides whether the measurement is usable.
/// - evaluate() applies the position-dependent corrections and builds the residuals and the design matrix.
/// - positionFix() iterates weighted least squares (solveLsq()) to convergence, applies the elevation mask once, and
///   computes DOP and the post-fit residuals.
/// - velocityFix() solves velocity and clock drift from the Doppler of the satellites in the fix.
/// - statistics() summarises all valid fixes.
///
/// solve() runs them over a whole recording; LiveSolver::update() over the epochs that became available since its
/// last call.
#include "Pvt.h"
#include "Constants.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace gnss {
namespace pvt {

namespace {

/// Speed of light (m/s), short name for the formulas below.
constexpr double c = kSpeedOfLight;

/// Finds the code period of a channel in which receiver sample R lies.
///
/// @param t    Tracking channel; its codeEpochSample holds the receiver sample of every prompt code epoch.
/// @param R    Receiver sample (may be fractional).
/// @param m    Receives the tracking index of the code epoch at or before R.
/// @param frac Receives how far R lies between epochs m and m + 1, 0 to 1.
/// @return False when R lies outside the tracked span (before the first epoch, at or after the last one).
bool locate(const TrackingChannel& t, double R, int* m, double* frac)
{
    const auto& e = t.codeEpochSample;
    if (e.size() < 2 || R < e.front() || R >= e.back()) return false;
    const auto it = std::upper_bound(e.begin(), e.end(), R);
    const int idx = int(it - e.begin()) - 1;
    if (idx < 0 || idx + 1 >= int(e.size())) return false;
    *m = idx;
    *frac = (R - e[size_t(idx)]) / (e[size_t(idx + 1)] - e[size_t(idx)]);
    return true;
}

/// Builds the measurements of one epoch (everything that does not depend on the receiver position).
///
/// For every usable channel: transmit time, carrier frequency and accumulated Doppler interpolated to sol.rxSample,
/// satellite clock and state at transmission, raw and clock-corrected pseudorange from sol.rxTime, and the checks that
/// decide SatObservation::available (C/N0, phase lock, verified data near the epoch, health).
/// @param sol    Epoch to fill; rxSample and rxTime must be set. sol.obs is replaced, one entry per usable channel.
/// @param usable Indices of the channels to use (PvtOutput::usableChannels).
/// @param trk    Tracking results.
/// @param nav    Navigation results, same indices as trk.
/// @param s      Settings (IF, minimum C/N0).
/// @param minPli Least mean phase lock indicator over the last 0.5 s; the default -2 switches the check off
///               (batch), the live solver passes kLivePhaseLock.
void buildObservations(NavSolution& sol, const std::vector<int>& usable, const std::vector<TrackingChannel>& trk,
                       const std::vector<NavChannel>& nav, const ReceiverSettings& s, double minPli = -2.0)
{
    sol.obs.clear();
    for (int i : usable) {
        const TrackingChannel& t = trk[size_t(i)];
        const NavChannel& n = nav[size_t(i)];
        SatObservation o;
        o.channel = i;
        o.prn = t.prn;
        o.health = n.eph.svHealth;
        int m = 0;
        double fr = 0;
        if (!locate(t, sol.rxSample, &m, &fr)) {
            o.status = QStringLiteral("Outside tracked interval");
            sol.obs.push_back(o);
            continue;
        }
        // Transmit time from the decoded time reference at the fractional tracking index; carrier and accumulated
        // Doppler interpolated linearly between the two code epochs; C/N0 and phase lock of the epoch before
        o.txTime = n.txTimeAtMs(m + fr);
        o.cn0 = t.cn0[size_t(m)];
        o.pli = t.pli[size_t(m)];
        o.carrFreq = t.carrFreq[size_t(m)] + fr * (t.carrFreq[size_t(m + 1)] - t.carrFreq[size_t(m)]);
        o.adrCycles = t.adr[size_t(m)] + fr * (t.adr[size_t(m + 1)] - t.adr[size_t(m)]);
        const bool glo = isGlonass(t.prn);
        o.doppler = o.carrFreq - (glo ? s.glonassIf(glonassChannel(t.prn)) : s.ifFreq);
        if (glo) o.wavelength = c / glonassFreq(glonassChannel(t.prn));

        // GLONASS-only solutions run on GLONASS time, in seconds of the day, in place of GPS time of week
        double bias = 0;
        o.txTimeGps = glo ? orbit::glonassTime(n.glo, o.txTime, &bias) : orbit::correctedTransmitTime(n.eph, o.txTime, &bias);
        const SatState st = glo ? orbit::glonassState(n.glo, o.txTimeGps) : orbit::satState(n.eph, o.txTimeGps);
        o.satClock = st.clockBias;
        o.satClockRel = st.relativistic;
        o.tgd = n.eph.tgd;
        o.satClkDrift = st.clockDrift;
        o.satPosTx = st.pos;
        o.satVelTx = st.vel;
        // Pseudorange from the satellite's own time tag; the clock correction then makes it a system-time range
        o.rawPr = c * (sol.rxTime - o.txTime);
        o.prClockCorrected = o.rawPr + c * o.satClock;

        // The C/N0 estimate stays well up on pure noise for several seconds. Phase lock does not: with the
        // signal gone, this mean is close to zero. See kLivePhaseLock.
        double recentPli = 1.0;
        if (minPli > -1.0) {
            // Mean over the last 500 ms of tracking (fewer entries at the start of the channel)
            const int span = std::min(m + 1, 500 / t.periodMs);
            recentPli = 0;
            for (int k = m - span + 1; k <= m; ++k) recentPli += t.pli[size_t(k)];
            recentPli /= span;
        }
        // The first failing check gives the status shown on the Pseudoranges and Satellites pages
        if (o.cn0 < s.minCn0) o.status = QStringLiteral("C/N0 %1 dB-Hz below threshold").arg(o.cn0, 0, 'f', 1);
        else if (recentPli < minPli) o.status = QStringLiteral("Not phase locked");
        else if (!n.verifiedAt(m + fr)) o.status = QStringLiteral("Tracking not verified: no decoded data passed its check near this epoch");
        else if (o.health != 0) o.status = QStringLiteral("SV unhealthy (health %1)").arg(o.health);
        else { o.available = true; o.status = QStringLiteral("OK"); }
        sol.obs.push_back(o);
    }
}

/// Evaluates corrections, residuals and design matrix at position x / bias b.
///
/// For every observation that is available and included: rotates the satellite into the reception frame for the
/// travel time, computes geometric range, azimuth and elevation, troposphere and ionosphere delays, the corrected
/// pseudorange, its residual and its weight. A position closer than 6000 km to the Earth's centre (the start of the
/// iteration) is taken as unknown: a nominal 75 ms travel time, no atmospheric corrections and unit weights.
/// @param sol     Epoch whose observations are updated in place.
/// @param x       Receiver position (ECEF, m).
/// @param b       Receiver clock bias (m).
/// @param isb     Galileo minus GPS bias (m), added for Galileo satellites.
/// @param s       Settings: which corrections to apply, elevation weighting.
/// @param g       Klobuchar parameters (used when valid).
/// @param include Per observation (same index as sol.obs): 0 to leave it out, e.g. below the elevation mask.
/// @param H       Receives one design-matrix row [ux, uy, uz, 1, g] per row used.
/// @param res     Receives the pre-fit residuals (m).
/// @param w       Receives the weights.
/// @param rows    Receives the index in sol.obs of each row.
/// @return The number of rows.
int evaluate(NavSolution& sol, const Vec3& x, double b, double isb, const ReceiverSettings& s, const GlobalNavData& g,
             const std::vector<char>& include, std::vector<std::array<double, 5>>& H,
             std::vector<double>& res, std::vector<double>& w, std::vector<int>& rows)
{
    H.clear(); res.clear(); w.clear(); rows.clear();
    const bool posValid = x.norm() > 6.0e6;
    Geodetic gx;
    if (posValid) gx = geo::ecefToGeodetic(x);
    for (int k = 0; k < int(sol.obs.size()); ++k) {
        SatObservation& o = sol.obs[size_t(k)];
        if (!o.available || !include[size_t(k)]) continue;
        // Earth rotation during the signal's flight (Sagnac): the satellite position at transmission is turned into
        // the ECEF frame of the reception time
        const double tau = posValid ? (o.satPosTx - x).norm() / c : 0.075;
        const Vec3 rot = s.useEarthRotation ? geo::rotateEarth(o.satPosTx, tau) : o.satPosTx;
        o.satPos = rot;
        o.satVel = s.useEarthRotation ? geo::rotateEarth(o.satVelTx, tau) : o.satVelTx;
        const double r = (rot - x).norm();
        o.sagnac = r - (o.satPosTx - x).norm();
        o.tropo = 0;
        o.iono = 0;
        if (posValid) {
            geo::azimuthElevation(x, rot, &o.az, &o.el);
            if (s.useTropo) o.tropo = geo::tropoSaastamoinen(gx.lat, gx.h, o.el);
            if (s.useIono && g.ionoUtc.valid)
                o.iono = geo::ionoKlobuchar(g.ionoUtc.alpha, g.ionoUtc.beta, gx.lat, gx.lon, o.az, o.el, o.txTimeGps);
        }
        o.correctedPr = o.prClockCorrected - o.tropo - o.iono;
        o.geomRange = r;
        // Model: correctedPr = r + b (+ isb for Galileo); the residual is what the model leaves
        const double gal = isGalileo(o.prn) ? 1.0 : 0.0;
        o.residual = o.correctedPr - r - b - gal * isb;
        o.weight = (s.elevationWeighting && posValid) ? std::max(0.01, std::pow(std::sin(o.el), 2)) : 1.0;
        // Partial derivatives of the model: unit vector from the satellite to the receiver, then the clock terms
        const Vec3 u = (x - rot) / r;
        H.push_back({u.x, u.y, u.z, 1.0, gal});
        res.push_back(o.residual);
        w.push_back(o.weight);
        rows.push_back(k);
    }
    return int(rows.size());
}

/// Weighted least squares on the first 'states' columns of H.
///
/// Forms the normal equations N = H^T W H and H^T W y and solves dx = N^-1 H^T W y.
/// @tparam Cols Width of the rows of H (5 for position, 4 for velocity); states must not exceed it.
/// @param H      Design matrix, one row per measurement.
/// @param y      Measurements (residuals), one per row.
/// @param w      Weights, one per row.
/// @param states Number of unknowns, the leading columns of H that are used.
/// @param dx     Receives the states unknowns.
/// @param Q      If not null, receives the cofactor matrix N^-1 (states x states).
/// @return False when N is singular (too few rows or a degenerate geometry).
template <size_t Cols>
bool solveLsq(const std::vector<std::array<double, Cols>>& H, const std::vector<double>& y,
              const std::vector<double>& w, int states, double* dx, Matrix* Q = nullptr)
{
    Matrix N(states, states), Qm;
    double rhs[Cols] = {};
    for (size_t r = 0; r < H.size(); ++r)
        for (int i = 0; i < states; ++i) {
            rhs[i] += H[r][i] * w[r] * y[r];
            for (int j = 0; j < states; ++j) N(i, j) += H[r][i] * w[r] * H[r][j];
        }
    if (!N.inverse(&Qm)) return false;
    for (int i = 0; i < states; ++i) {
        dx[i] = 0;
        for (int j = 0; j < states; ++j) dx[i] += Qm(i, j) * rhs[j];
    }
    if (Q) *Q = Qm;
    return true;
}

/// Solves the position and clock bias of one epoch by iterative least squares, then DOP and residuals.
///
/// Iterates evaluate() and solveLsq() (at most 20 times) until the position and clock steps are both below 0.1 mm.
/// The unknowns are the position and the receiver clock, plus the Galileo minus GPS bias while both systems are among
/// the satellites used: with one of them missing the bias cannot be told from the clock, so it keeps its starting value
/// (unknownsFor()). At the first convergence the elevation mask is applied, keeping any satellite whose removal would
/// leave too few for the unknowns, and the iteration goes on without the masked satellites. A final evaluation gives
/// the post-fit residuals, and the unweighted cofactor matrix gives the DOP values.
/// @param sol    Epoch with its observations built (buildObservations()); receives the fix, or message on failure.
/// @param x      Starting position (ECEF, m): the previous fix, or the Earth's centre.
/// @param b      Starting clock bias (m).
/// @param isb    Starting Galileo minus GPS bias (m); only estimated while both systems are used.
/// @param s      Settings (corrections, elevation mask and weighting).
/// @param g      Klobuchar parameters.
/// @param record True to keep each iteration's residuals and design matrix in sol.iterations (for the display).
/// @return True when the fix converged; sol.valid is then set.
bool positionFix(NavSolution& sol, Vec3 x, double b, double isb, const ReceiverSettings& s, const GlobalNavData& g,
                 bool record)
{
    // 4 unknowns (position, clock), or 5 with the Galileo minus GPS bias when both systems are among the observations
    // selected; GLONASS solutions are never mixed with GPS, so they count as the first system
    const auto unknownsFor = [&sol](const auto& selected) {
        bool gps = false, gal = false;
        for (size_t k = 0; k < sol.obs.size(); ++k)
            if (selected(k)) (isGalileo(sol.obs[k].prn) ? gal : gps) = true;
        return gps && gal ? 5 : 4;
    };
    std::vector<char> include(sol.obs.size(), 1);
    std::vector<std::array<double, 5>> H;
    std::vector<double> res, w;
    std::vector<int> rows;
    const auto inRows = [&rows](size_t k) { return std::find(rows.begin(), rows.end(), int(k)) != rows.end(); };
    sol.iterations.clear();
    bool converged = false;
    int maskPass = 0;
    for (int iter = 0; iter < 20; ++iter) {
        const int n = evaluate(sol, x, b, isb, s, g, include, H, res, w, rows);
        const int states = unknownsFor(inRows);
        if (n < states) {
            sol.message = QStringLiteral("Only %1 satellites available").arg(n);
            return false;
        }
        double dx[5] = {};
        if (!solveLsq(H, res, w, states, dx)) {
            sol.message = QStringLiteral("Singular geometry");
            return false;
        }
        // Apply the correction; dx[4] stays 0 with four unknowns, so isb keeps its starting value
        LsqIteration li;
        li.iter = int(sol.iterations.size()) + 1;
        li.dpos = Vec3(dx[0], dx[1], dx[2]);
        li.dbias = dx[3];
        x += li.dpos;
        b += dx[3];
        isb += dx[4];
        li.pos = x;
        li.bias = b;
        li.isb = isb;
        li.stepNorm = li.dpos.norm();
        double ss = 0;
        for (double r : res) ss += r * r;
        li.rms = std::sqrt(ss / n);
        li.nSats = n;
        for (int k : rows) li.prns.push_back(sol.obs[size_t(k)].prn);
        if (record) { li.residuals = res; li.H = H; }
        sol.iterations.push_back(li);
        // Converged when position and clock both move by less than 0.1 mm
        if (li.stepNorm < 1e-4 && std::fabs(dx[3]) < 1e-4) {
            // elevation mask (needs a converged position)
            // Applied once only (maskPass 0). A satellite stays if dropping it would leave fewer satellites than the
            // unknowns that remain, which also keeps the last satellite of a system that still has to fix the bias.
            bool changed = false;
            const auto inUse = [&](size_t k) { return sol.obs[k].available && include[k] != 0; };
            for (size_t k = 0; k < sol.obs.size() && maskPass == 0; ++k) {
                SatObservation& o = sol.obs[k];
                if (!inUse(k) || o.el * 180.0 / kPi >= s.elevationMask) continue;
                include[k] = 0;
                int remaining = 0;
                for (size_t j = 0; j < sol.obs.size(); ++j) remaining += inUse(j) ? 1 : 0;
                if (remaining < unknownsFor(inUse)) {
                    include[k] = 1;
                    continue;
                }
                o.status = QStringLiteral("Below elevation mask (%1 deg)").arg(o.el * 180.0 / kPi, 0, 'f', 1);
                changed = true;
            }
            ++maskPass;
            if (!changed) { converged = true; break; }
        }
    }
    if (!converged) {
        sol.message = QStringLiteral("Least squares did not converge");
        return false;
    }
    // final evaluation, residuals and DOP
    evaluate(sol, x, b, isb, s, g, include, H, res, w, rows);
    for (auto& o : sol.obs) o.used = false;
    for (int k : rows) sol.obs[size_t(k)].used = true;
    // DOP describes the geometry alone, so the cofactor matrix is formed with unit weights
    std::vector<double> ones(H.size(), 1.0);
    double dummy[5];
    Matrix Q;
    const int states = unknownsFor(inRows);
    if (!solveLsq(H, res, ones, states, dummy, &Q)) {
        sol.message = QStringLiteral("Singular geometry");
        return false;
    }
    sol.pos = x;
    sol.bias = b;
    sol.isb = isb;
    sol.nUsed = int(rows.size());
    double ss = 0;
    for (double r : res) ss += r * r;
    sol.rms = std::sqrt(ss / std::max<size_t>(1, res.size()));
    sol.llh = geo::ecefToGeodetic(x);
    // Rotate the position and clock part of Q into East/North/Up/clock: qEnu = R Q R^T, R's rows being the local
    // East, North and Up unit vectors in ECEF and the clock axis
    const double sl = std::sin(sol.llh.lat), cl = std::cos(sol.llh.lat);
    const double so = std::sin(sol.llh.lon), co = std::cos(sol.llh.lon);
    const double R[4][4] = {{-so, co, 0, 0}, {-sl * co, -sl * so, cl, 0}, {cl * co, cl * so, sl, 0}, {0, 0, 0, 1}};
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            double v = 0;
            for (int k = 0; k < 4; ++k)
                for (int l = 0; l < 4; ++l) v += R[i][k] * Q(k, l) * R[j][l];
            sol.qEnu[i][j] = v;
        }
    // GDOP = sqrt(tr Q) over position and clock, PDOP over position, HDOP/VDOP from the local frame, TDOP the clock
    sol.gdop = std::sqrt(Q(0, 0) + Q(1, 1) + Q(2, 2) + Q(3, 3));
    sol.pdop = std::sqrt(Q(0, 0) + Q(1, 1) + Q(2, 2));
    sol.hdop = std::sqrt(std::max(0.0, sol.qEnu[0][0] + sol.qEnu[1][1]));
    sol.vdop = std::sqrt(std::max(0.0, sol.qEnu[2][2]));
    sol.tdop = std::sqrt(std::max(0.0, Q(3, 3)));
    sol.valid = true;
    return true;
}

/// Doppler velocity solution; returns residual RMS (or -1 on failure).
///
/// Uses the satellites of the position fix. Each gives the pseudorange rate
/// prRate = -lambda * sign * doppler + c * satClkDrift = (vSat - v) . u + d, with u the unit vector from the receiver
/// to the satellite and d the receiver clock drift (which also takes up any error in the nominal IF). The four unknowns
/// v (ECEF, m/s) and d (m/s) follow by unweighted least squares.
/// @param sol   Epoch with a valid position fix; receives velocity, drift and per-satellite rates when store is set.
/// @param sign  Doppler sign to try: +1 normal, -1 inverted spectrum.
/// @param store True to write the result into sol; false only to measure the residual RMS (sign detection).
/// @return RMS of the velocity residuals (m/s), or -1 with fewer than four satellites or a singular geometry.
double velocityFix(NavSolution& sol, double sign, bool store)
{
    std::vector<std::array<double, 4>> H;
    std::vector<double> y, w;
    std::vector<int> rows;
    for (int k = 0; k < int(sol.obs.size()); ++k) {
        SatObservation& o = sol.obs[size_t(k)];
        if (!o.used) continue;
        const Vec3 d = o.satPos - sol.pos;
        const Vec3 u = d / d.norm();
        // Rows: prRate - vSat . u = -u . v + d
        const double prRate = -o.wavelength * sign * o.doppler + c * o.satClkDrift;
        H.push_back({-u.x, -u.y, -u.z, 1.0});
        y.push_back(prRate - o.satVel.dot(u));
        w.push_back(1.0);
        rows.push_back(k);
    }
    if (rows.size() < 4) return -1;
    double x[4];
    if (!solveLsq(H, y, w, 4, x)) return -1;
    double ss = 0;
    for (size_t r = 0; r < rows.size(); ++r) {
        double pred = 0;
        for (int i = 0; i < 4; ++i) pred += H[r][i] * x[i];
        ss += (y[r] - pred) * (y[r] - pred);
    }
    const double rms = std::sqrt(ss / rows.size());
    if (store) {
        sol.vel = Vec3(x[0], x[1], x[2]);
        sol.drift = x[3];
        sol.velEnu = geo::ecefToEnu(sol.vel, sol.llh.lat, sol.llh.lon);
        sol.velRms = rms;
        sol.velValid = true;
        // Per satellite, for the Pseudoranges and Satellites pages: measured and predicted rates and the residual
        for (size_t r = 0; r < rows.size(); ++r) {
            SatObservation& o = sol.obs[size_t(rows[r])];
            const Vec3 d = o.satPos - sol.pos;
            const Vec3 u = d / d.norm();
            o.prRate = -o.wavelength * sign * o.doppler + c * o.satClkDrift;
            o.predRangeRate = (o.satVel - sol.vel).dot(u);
            o.predDoppler = -o.predRangeRate / o.wavelength;
            double pred = 0;
            for (int i = 0; i < 4; ++i) pred += H[r][i] * x[i];
            o.rateResidual = y[r] - pred;
        }
    }
    return rms;
}

/// Mean position, scatter and clock statistics over out.sols.
///
/// Sets the mean position (ECEF, geodetic, UTM), each valid fix's offset from it (NavSolution::enu), the E/N/U
/// standard deviations, CEP50, 2DRMS and SEP50, the mean DOP, satellite count and inter-system bias, the mean
/// Doppler clock drift with the common carrier offset and effective IF it implies, and the slope of the clock bias.
/// @param out  Output whose solutions are summarised; error is set when no fix is valid.
/// @param s    Settings (the nominal IF).
/// @param sign Doppler sign in use, +1 or -1.
void statistics(PvtOutput& out, const ReceiverSettings& s, double sign)
{
    std::vector<const NavSolution*> valid;
    for (const auto& sol : out.sols)
        if (sol.valid) valid.push_back(&sol);
    out.nValid = int(valid.size());
    if (valid.empty()) {
        out.error = QStringLiteral("No valid position fixes");
        return;
    }
    Vec3 mean;
    for (const auto* v : valid) mean += v->pos;
    mean = mean / double(valid.size());
    out.meanPos = mean;
    out.meanLlh = geo::ecefToGeodetic(mean);
    out.utm = geo::toUtm(out.meanLlh.lat, out.meanLlh.lon);
    // Sums of squared E/N/U offsets, horizontal and 3D distances, DOP, satellites, ISB and Doppler drift
    double se = 0, sn = 0, su = 0, sp = 0, sh = 0, ns = 0, md = 0;
    int nd = 0;
    std::vector<double> horiz, sph;
    out.meanIsb = 0;
    for (auto& sol : out.sols) {
        if (!sol.valid) continue;
        sol.enu = geo::ecefToEnu(sol.pos - mean, out.meanLlh.lat, out.meanLlh.lon);
        se += sol.enu.x * sol.enu.x; sn += sol.enu.y * sol.enu.y; su += sol.enu.z * sol.enu.z;
        horiz.push_back(std::hypot(sol.enu.x, sol.enu.y));
        sph.push_back(sol.enu.norm());
        sp += sol.pdop; sh += sol.hdop; ns += sol.nUsed;
        out.meanIsb += sol.isb;
        if (sol.velValid) { md += sol.drift; ++nd; }
    }
    const double N = double(valid.size());
    out.meanIsb /= N;
    out.stdE = std::sqrt(se / N); out.stdN = std::sqrt(sn / N); out.stdU = std::sqrt(su / N);
    out.drms2 = 2.0 * std::sqrt((se + sn) / N);
    // CEP50 and SEP50 are the medians of the horizontal and 3D distances from the mean
    std::sort(horiz.begin(), horiz.end());
    std::sort(sph.begin(), sph.end());
    out.cep50 = horiz[horiz.size() / 2];
    out.sep50 = sph[sph.size() / 2];
    out.meanPdop = sp / N; out.meanHdop = sh / N; out.meanSats = ns / N;
    // The Doppler clock drift is common to all satellites; as a carrier offset at IF it gives the effective IF
    out.meanDrift = nd ? md / nd : 0;
    out.commonFreqOffset = -out.meanDrift * sign / kL1Wavelength;
    out.effectiveIf = s.ifFreq + out.commonFreqOffset;
    // clock bias slope
    // Least-squares straight line of bias against receiver time: the drift of the sampling clock (m/s)
    out.biasDrift = 0;
    if (valid.size() >= 2) {
        double st = 0, sb = 0, stt = 0, stb = 0;
        for (const auto* v : valid) {
            const double t = v->rxTime - valid.front()->rxTime;
            st += t; sb += v->bias; stt += t * t; stb += t * v->bias;
        }
        const double den = N * stt - st * st;
        if (den != 0) out.biasDrift = (N * stb - st * sb) / den;
    }
    out.firstGpsTime = valid.front()->gpsTime;
}

} // namespace

void LiveSolver::update(const std::vector<TrackingChannel>& trk, const std::vector<NavChannel>& nav,
                        const GlobalNavData& gnav, const ReceiverSettings& s, int maxFixes, PvtOutput& out)
{
    const double fs = s.samplingFreq;
    out.error.clear();
    out.log.clear();
    out.usableChannels.clear();
    out.nGps = out.nGalileo = 0;
    // ---- usable channels: tracking, a time reference, a complete ephemeris and at least two code epochs
    for (size_t i = 0; i < trk.size() && i < nav.size(); ++i) {
        const NavChannel& n = nav[i];
        if (!trk[i].valid || !n.timingValid || !n.eph.complete() || trk[i].codeEpochSample.size() < 2) continue;
        out.usableChannels.push_back(int(i));
        (isGalileo(n.prn) ? out.nGalileo : out.nGps)++;
        if (out.weekNumber < 0) out.weekNumber = n.eph.weekNumber % 1024;
    }
    if (out.usableChannels.size() < 4) {
        out.error = QStringLiteral("Need at least 4 satellites with ephemeris and timing (have %1)").arg(out.usableChannels.size());
        return;
    }

    // ---- epochs: as far as every usable channel has data. At the very first fix also go back over the
    // history that is already tracked, skipping each channel's pull-in.
    // R0 (used by the first call only): the latest of the channels' code epochs bitSyncStartMs into their data;
    // R1: the earliest of their last-but-one code epochs
    double R1 = std::numeric_limits<double>::infinity();
    double R0 = -std::numeric_limits<double>::infinity();
    for (int i : out.usableChannels) {
        const auto& e = trk[size_t(i)].codeEpochSample;
        const int k = std::clamp(s.bitSyncStartMs / trk[size_t(i)].periodMs, 0, int(e.size()) - 2);
        R0 = std::max(R0, e[size_t(k)]);
        R1 = std::min(R1, e[e.size() - 2]);
    }
    if (!haveEpoch_) {
        nextR_ = std::ceil(R0);
        haveEpoch_ = true;
    }
    // Epoch spacing in samples; the Doppler sign from the settings unless it is to be detected
    const double step = std::max(1, s.navSolPeriodMs) * fs / 1000.0;
    signKnown_ = signKnown_ || s.dopplerSign != DopplerSign::Auto;
    if (s.dopplerSign != DopplerSign::Auto) sign_ = s.dopplerSignValue();
    out.signAuto = s.dopplerSign == DopplerSign::Auto;

    for (; nextR_ < R1; nextR_ += step) {
        NavSolution sol;
        sol.rxSample = nextR_;
        // Until the receiver time scale is fixed, try to fix it at this epoch, as solve() does (see there); an epoch
        // where that fails is skipped
        if (!haveRef_) {
            buildObservations(sol, out.usableChannels, trk, nav, s, kLivePhaseLock);
            double maxTx = -1e300;
            for (const auto& o : sol.obs)
                if (o.available) maxTx = std::max(maxTx, o.txTime);
            if (maxTx < -1e299) continue;
            sol.rxTime = maxTx + 0.0688;
            buildObservations(sol, out.usableChannels, trk, nav, s, kLivePhaseLock);
            if (!positionFix(sol, Vec3(), 0.0, 0.0, s, gnav, false)) continue;
            trxRef_ = sol.rxTime - sol.bias / c;
            Rref_ = nextR_;
            haveRef_ = true;
        }
        // The fix itself, on the continuous receiver time scale, starting from the previous fix
        sol = NavSolution();
        sol.index = nextIndex_++;
        sol.rxSample = nextR_;
        sol.rxTime = trxRef_ + (nextR_ - Rref_) / fs;
        buildObservations(sol, out.usableChannels, trk, nav, s, kLivePhaseLock);
        if (positionFix(sol, havePrev_ ? xPrev_ : Vec3(), havePrev_ ? bPrev_ : 0.0, isbPrev_, s, gnav, true)) {
            xPrev_ = sol.pos;
            bPrev_ = sol.bias;
            isbPrev_ = sol.isb;
            havePrev_ = true;
            sol.gpsTime = sol.rxTime - sol.bias / c;
            // Doppler sign detection at the first fix with a satellite to spare for the velocity fit (see solve())
            if (!signKnown_ && sol.nUsed >= 5) {
                out.signRms[0] = velocityFix(sol, +1.0, false);
                out.signRms[1] = velocityFix(sol, -1.0, false);
                sign_ = (out.signRms[1] >= 0 && out.signRms[1] < out.signRms[0]) ? -1.0 : 1.0;
                signKnown_ = true;
            }
            if (signKnown_) velocityFix(sol, sign_, true);
        }
        out.sols.push_back(std::move(sol));
    }
    out.dopplerSign = int(sign_);
    // Keep the newest maxFixes solutions; trim only once there are an eighth more, so that the front of the vector
    // is not erased on every update
    const size_t keep = size_t(std::max(1, maxFixes));
    if (out.sols.size() > keep + keep / 8 + 1) out.sols.erase(out.sols.begin(), out.sols.end() - keep);
    statistics(out, s, sign_);
}

void LiveSolver::moveTo(double sample, double dataFrom, const ReceiverSettings& s, PvtOutput& out)
{
    // ---- the solutions from the new place on: that signal comes again (they are in order of rxSample)
    const auto from = std::lower_bound(out.sols.begin(), out.sols.end(), sample,
                                       [](const NavSolution& sol, double R) { return sol.rxSample < R; });
    out.sols.erase(from, out.sols.end());
    // ---- the next epoch
    if (haveEpoch_) {
        const double step = std::max(1, s.navSolPeriodMs) * s.samplingFreq / 1000.0;
        if (nextR_ > sample) {
            // Back to the first epoch at or beyond the new place, on the grid the epochs have kept so far
            nextR_ -= std::floor((nextR_ - sample) / step) * step;
        } else if (dataFrom > nextR_) {
            // Nothing was tracked between the next epoch and the new channels: start from them, as at a first fix
            haveEpoch_ = false;
        }
    }
    // ---- numbering continues after the last solution kept, and the next fix starts from the last valid one
    nextIndex_ = out.sols.empty() ? 0 : out.sols.back().index + 1;
    havePrev_ = false;
    for (auto it = out.sols.rbegin(); it != out.sols.rend() && !havePrev_; ++it) {
        if (!it->valid) continue;
        xPrev_ = it->pos;
        bPrev_ = it->bias;
        isbPrev_ = it->isb;
        havePrev_ = true;
    }
    // The mean and the scatter are those of the solutions kept; with none left only the count is reset
    statistics(out, s, sign_);
}

PvtOutput solve(const std::vector<TrackingChannel>& trk, const std::vector<NavChannel>& nav,
                const GlobalNavData& gnav, const ReceiverSettings& s,
                const std::function<void(int percent, const QString& detail)>& progress)
{
    PvtOutput out;
    const double fs = s.samplingFreq;
    // ---- usable channels: tracking, a time reference and a complete ephemeris; the reason for each one left out
    // goes to the log
    for (size_t i = 0; i < trk.size() && i < nav.size(); ++i) {
        const NavChannel& n = nav[i];
        if (!trk[i].valid) continue;
        if (!n.timingValid) { out.log << QStringLiteral("%1: no time reference (no verified subframe or page)").arg(satName(n.prn)); continue; }
        if (!n.eph.complete()) { out.log << QStringLiteral("%1: ephemeris incomplete").arg(satName(n.prn)); continue; }
        if (!n.eph.consistent()) out.log << QStringLiteral("%1: warning - issue of data mismatch").arg(satName(n.prn));
        out.usableChannels.push_back(int(i));
        (isGalileo(n.prn) ? out.nGalileo : out.nGps)++;
        if (out.weekNumber < 0) out.weekNumber = n.eph.weekNumber % 1024;
    }
    // At least four unknowns (position, clock), plus the Galileo minus GPS bias when both systems are present. Each
    // epoch's fix decides its own unknowns from the satellites it uses (positionFix()); this only checks that the
    // recording can give a fix at all
    const int states = out.nGps > 0 && out.nGalileo > 0 ? 5 : 4;
    if (int(out.usableChannels.size()) < states) {
        out.error = QStringLiteral("Need at least %1 satellites with ephemeris and timing (have %2)").arg(states).arg(out.usableChannels.size());
        return out;
    }

    // ---- measurement epochs common to all usable channels
    // From the latest of the channels' code epochs at bitSyncStartMs (past the pull-in) to the earliest of their
    // last-but-one code epochs, every navSolPeriodMs (step in samples)
    double R0 = -std::numeric_limits<double>::infinity();
    double R1 = std::numeric_limits<double>::infinity();
    for (int i : out.usableChannels) {
        const auto& e = trk[size_t(i)].codeEpochSample;
        const int k = std::clamp(s.bitSyncStartMs / trk[size_t(i)].periodMs, 0, int(e.size()) - 2);
        R0 = std::max(R0, e[size_t(k)]);
        R1 = std::min(R1, e[e.size() - 2]);
    }
    const double step = std::max(1, s.navSolPeriodMs) * fs / 1000.0;
    std::vector<double> epochs;
    for (double R = std::ceil(R0); R < R1; R += step) epochs.push_back(R);
    if (epochs.empty()) {
        out.error = QStringLiteral("No common measurement interval");
        return out;
    }
    out.log << QStringLiteral("%1 measurement epochs every %2 ms using %3 satellites")
                   .arg(epochs.size()).arg(s.navSolPeriodMs).arg(out.usableChannels.size());

    // ---- establish the receiver time scale from the first solvable epoch
    // The transmit times do not depend on the receiver time, so a first pass gives them; the receiver time is then
    // guessed from the latest of them and the fix from the Earth's centre solves the bias of that guess. Removing the
    // bias gives the receiver time at this epoch, and every later epoch follows from the sample count.
    if (progress)
        progress(0, QStringLiteral("Receiver clock from the first solvable epoch (%1 epochs, %2 satellites)")
                        .arg(epochs.size()).arg(out.usableChannels.size()));
    double trxRef = 0, Rref = 0;
    bool haveRef = false;
    for (size_t e = 0; e < epochs.size() && !haveRef; ++e) {
        NavSolution sol;
        sol.rxSample = epochs[e];
        sol.rxTime = 0;
        buildObservations(sol, out.usableChannels, trk, nav, s);
        double maxTx = -1e300;
        for (const auto& o : sol.obs)
            if (o.available) maxTx = std::max(maxTx, o.txTime);
        if (maxTx < -1e299) continue;                                  // no satellite available at this epoch
        sol.rxTime = maxTx + 0.0688;   // nominal ~69 ms travel time for the nearest satellite
        buildObservations(sol, out.usableChannels, trk, nav, s);
        if (positionFix(sol, Vec3(), 0.0, 0.0, s, gnav, false)) {
            trxRef = sol.rxTime - sol.bias / c;
            Rref = epochs[e];
            haveRef = true;
            out.log << QStringLiteral("Receiver clock initialised at epoch %1: initial bias %2 m removed")
                           .arg(e).arg(sol.bias, 0, 'f', 1);
        }
    }
    if (!haveRef) {
        out.error = QStringLiteral("Could not compute an initial position");
        return out;
    }

    // ---- all epochs
    // Each fix starts from the previous one. The Doppler sign, when set to Auto, is detected at the first fix with
    // five or more satellites: with four the velocity fit has no redundancy and both signs fit exactly.
    Vec3 xPrev;
    double bPrev = 0, isbPrev = 0;
    bool havePrev = false;
    bool signKnown = s.dopplerSign != DopplerSign::Auto;
    double sign = s.dopplerSignValue();
    out.signAuto = !signKnown;
    const size_t every = std::max<size_t>(1, epochs.size() / 100);      // about 100 progress reports
    for (size_t e = 0; e < epochs.size(); ++e) {
        if (progress && e % every == 0)
            progress(int(95 * e / epochs.size()), QStringLiteral("Position and velocity at epoch %1 of %2 (%3 s into the recording)")
                                                      .arg(e + 1).arg(epochs.size()).arg(epochs[e] / fs, 0, 'f', 1));
        NavSolution sol;
        sol.index = int(e);
        sol.rxSample = epochs[e];
        sol.rxTime = trxRef + (epochs[e] - Rref) / fs;
        buildObservations(sol, out.usableChannels, trk, nav, s);
        const bool ok = positionFix(sol, havePrev ? xPrev : Vec3(), havePrev ? bPrev : 0.0, isbPrev, s, gnav, true);
        if (ok) {
            xPrev = sol.pos;
            bPrev = sol.bias;
            isbPrev = sol.isb;
            havePrev = true;
            sol.gpsTime = sol.rxTime - sol.bias / c;
            // Try both signs and keep the one whose velocity fits the Doppler better
            if (!signKnown && sol.nUsed >= 5) {
                out.signRms[0] = velocityFix(sol, +1.0, false);
                out.signRms[1] = velocityFix(sol, -1.0, false);
                sign = (out.signRms[1] >= 0 && out.signRms[1] < out.signRms[0]) ? -1.0 : 1.0;
                signKnown = true;
                out.log << QStringLiteral("Doppler sign auto-detected: %1 (velocity residual RMS %2 m/s normal vs %3 m/s inverted)")
                               .arg(sign > 0 ? "normal" : "inverted spectrum")
                               .arg(out.signRms[0], 0, 'f', 2).arg(out.signRms[1], 0, 'f', 2);
            }
            if (signKnown) velocityFix(sol, sign, true);
        }
        out.sols.push_back(sol);
    }
    out.dopplerSign = int(sign);

    if (progress) progress(95, QStringLiteral("Statistics of %1 fixes").arg(out.sols.size()));
    statistics(out, s, sign);
    return out;
}

} // namespace pvt
} // namespace gnss
