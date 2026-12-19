/// @file Acquisition.cpp
/// @brief Implements Acquisition::run(): the GPS L1 C/A, Galileo E1 and GLONASS L1OF code-phase searches and their
/// fine frequency estimators.
///
/// Each system's search reads one block of samples from ReceiverSettings::acqStartMs, removes its DC offset and
/// correlates it with the code replicas in the frequency domain:
/// R(tau, f) = IFFT(FFT(x(n) exp(-j 2 pi f n / fs)) * conj(FFT(c(n)))) gives every code phase tau of one Doppler
/// bin f at once. |R|^2 is summed over several blocks (non-coherent integration), the peak is compared with the
/// highest peak more than one chip away, and a separate fine-frequency step refines the bin frequency to a few hertz
/// for the tracking loops.
///
/// - GPS (acquireCa): 1 ms blocks; parallel over Doppler bins, each bin correlated with every PRN.
/// - Galileo (acquireE1): a 4 ms replica against 8 ms windows; Doppler bins are shifts of one spectrum; E1-B and E1-C
///   are searched separately and must agree; parallel over satellites.
/// - GLONASS (acquireG1): the one code, searched around each frequency channel's IF; parallel over channels.
///
/// Threading: every parallel step runs QtConcurrent::blockingMap on Qt's global thread pool, with its own Fft object
/// per task (an Fft keeps scratch memory). Tasks write only their own result or their own rows of a surface, and read
/// shared data that no task changes, so they need no locks; progress counters are atomics. The calling thread waits
/// for each step to finish.

#include "Acquisition.h"
#include "CaCode.h"
#include "Constants.h"
#include "Fft.h"
#include "GalileoCodes.h"
#include "GlonassCode.h"

#include <QElapsedTimer>
#include <QtConcurrent/QtConcurrentMap>

#include <algorithm>
#include <cmath>
#include <complex>
#include <numeric>

namespace gnss {

namespace {

/// Fine frequency estimation robust to navigation-bit transitions:
/// the code is wiped off with the acquired code phase, the residual carrier is
/// integrated coherently over 0.5 ms blocks P_k, and the spectrum of P_k^2
/// (which removes the +/-1 data modulation and doubles the frequency) is
/// evaluated on a 1 Hz grid. The frequency offset is half of the peak location.
///
/// The grid spans -1000..+1000 Hz of the squared signal, the whole unambiguous range of 0.5 ms blocks, so offsets up
/// to +/-500 Hz from the coarse frequency are found; parabolic interpolation refines the peak between grid points.
/// The code replica runs at the nominal chip rate: at 10 kHz Doppler it slips about a quarter chip over 40 ms.
/// @param sI In-phase samples of the acquisition block (DC removed), index 0 = first sample searched.
/// @param sQ Quadrature samples, as sI.
/// @param available Number of valid samples in sI and sQ.
/// @param fs Sampling frequency (Hz).
/// @param fineMs Data to use (ms), in 2 x fineMs blocks of 0.5 ms; fewer if the block ends sooner.
/// @param r Result of a GPS PRN with prn, codePhase and coarseFreq set. Receives fineFreq, fineDelta, fineAxis and
///        fineSpectrum; with fewer than 8 blocks (4 ms) after the code phase, fineFreq stays at coarseFreq.
void fineFrequency(const std::vector<float>& sI, const std::vector<float>& sQ, int available,
                   double fs, int fineMs, AcqResult& r)
{
    // Blocks of half a code period, starting at the code phase: as many as fit, up to fineMs
    const int N = int(std::lround(fs / 1000.0));
    const int half = N / 2;
    int nBlk = 2 * fineMs;
    while (nBlk > 0 && r.codePhase + nBlk * half > available) --nBlk;
    r.fineFreq = r.coarseFreq;
    if (nBlk < 8) return;

    // P_k: code (counted from the code start) and coarse carrier wiped off, summed over block k. The carrier phase
    // uses the absolute sample index, so it runs on from block to block. z_k = P_k^2 drops the sign of the data bit.
    const auto chips = CaCode::chips(r.prn);
    const double w = -kTwoPi * r.coarseFreq / fs;
    std::vector<cplx> z(nBlk);
    for (int k = 0; k < nBlk; ++k) {
        double ai = 0, aq = 0;
        for (int n = k * half; n < (k + 1) * half; ++n) {
            const int si = r.codePhase + n;
            const int ci = int(std::floor(n * kCaChipRate / fs)) % kCaCodeLength;
            const double a = w * double(si);
            const double c = std::cos(a), s = std::sin(a);
            const double x = sI[si], y = sQ[si];
            ai += chips[ci] * (x * c - y * s);
            aq += chips[ci] * (x * s + y * c);
        }
        const cplx p(ai, aq);
        z[k] = cmul(p, p);
    }
    // DFT of z_k at each trial frequency f2 of the squared signal; z_k is sampled once per block (tBlk seconds).
    // The phasor ph advances by multiplication, so cos and sin are needed once per trial frequency only.
    const double tBlk = double(half) / fs;
    const int nF = 2001;      // 2*df from -1000..+1000 Hz in 1 Hz steps
    r.fineAxis.resize(nF);
    r.fineSpectrum.resize(nF);
    int best = 0;
    for (int i = 0; i < nF; ++i) {
        const double f2 = -1000.0 + i;
        const cplx rot(std::cos(-kTwoPi * f2 * tBlk), std::sin(-kTwoPi * f2 * tBlk));
        cplx ph(1, 0), acc(0, 0);
        for (int k = 0; k < nBlk; ++k) { acc += cmul(z[k], ph); ph = cmul(ph, rot); }
        r.fineAxis[i] = f2 / 2.0;
        r.fineSpectrum[i] = float(std::abs(acc));
        if (r.fineSpectrum[i] > r.fineSpectrum[best]) best = i;
    }
    // Parabola through the peak and its two neighbours: vertex offset 0.5 (y0 - y2) / (y0 - 2 y1 + y2) grid steps
    double f2 = -1000.0 + best;
    if (best > 0 && best < nF - 1) {
        const double y0 = r.fineSpectrum[best - 1], y1 = r.fineSpectrum[best], y2 = r.fineSpectrum[best + 1];
        const double den = y0 - 2 * y1 + y2;
        if (den != 0) f2 += 0.5 * (y0 - y2) / den;
    }
    // Squaring doubled the frequency: the carrier offset is half the peak's position
    r.fineDelta = f2 / 2.0;
    r.fineFreq = r.coarseFreq + r.fineDelta;
}

/// Fine frequency for E1: as above. The E1-C pilot replica wipes the code, and squaring removes the secondary code.
/// Blocks are half a code period, so they never straddle a sign change. Squaring halves the unambiguous range, and
/// 2 ms blocks keep it at +/-125 Hz, wider than the Doppler bins: with 4 ms blocks a true offset beyond +/-62.5 Hz
/// would alias, and a Costas loop with T = 4 ms then locks happily on the wrong line, 125 Hz away and 3.9 dB down.
///
/// Unlike the GPS version, the replica's code rate includes the code Doppler that goes with the coarse frequency.
/// @param sI In-phase samples of the acquisition block (DC removed), index 0 = first sample searched.
/// @param sQ Quadrature samples, as sI.
/// @param available Number of valid samples in sI and sQ.
/// @param fs Sampling frequency (Hz).
/// @param ifFreq Nominal IF (Hz), to turn coarseFreq into a Doppler for the code rate.
/// @param fineMs Data to use (ms), in fineMs / 2 blocks of 2 ms; fewer if the block ends sooner.
/// @param r Result of a Galileo satellite with prn, codePhase and coarseFreq set. Receives fineFreq, fineDelta,
///        fineAxis and fineSpectrum; with fewer than 8 blocks (16 ms) after the code phase, fineFreq stays at
///        coarseFreq.
void fineFrequencyE1(const std::vector<float>& sI, const std::vector<float>& sQ, int available,
                     double fs, double ifFreq, int fineMs, AcqResult& r)
{
    // 'period' is the block length: half a 4 ms code period, in samples (not rounded)
    const double period = 0.5 * kE1CodeMs * fs / 1000.0;
    int nBlk = 2 * fineMs / kE1CodeMs;
    while (nBlk > 0 && r.codePhase + int(std::ceil(nBlk * period)) > available) --nBlk;
    r.fineFreq = r.coarseFreq;
    if (nBlk < 8) return;

    // E1-C pilot replica (BOC(1,1) half-chips). Its rate is scaled by 1 + Doppler / L1, the code Doppler.
    const auto table = GalileoCode::boc11(GalileoCode::e1c(svidOf(r.prn)));
    const int len = int(table.size());
    const double step = 2.0 * kCaChipRate * (1.0 + (r.coarseFreq - ifFreq) / kL1Freq) / fs;   // half chips per sample
    const double w = -kTwoPi * r.coarseFreq / fs;
    std::vector<cplx> z(nBlk);
    for (int k = 0; k < nBlk; ++k) {
        double ai = 0, aq = 0;
        // Block k spans samples [n0, n1) after the code start; rounding each edge keeps the blocks contiguous
        const int n0 = int(std::lround(k * period)), n1 = int(std::lround((k + 1) * period));
        for (int n = n0; n < n1; ++n) {
            const int si = r.codePhase + n;
            const int ci = int(std::floor(n * step)) % len;
            const double a = w * double(si);
            const double c = std::cos(a), sn = std::sin(a);
            const double x = sI[si], y = sQ[si];
            ai += table[ci] * (x * c - y * sn);
            aq += table[ci] * (x * sn + y * c);
        }
        const cplx p(ai, aq);
        z[k] = cmul(p, p);
    }
    // Same DFT and interpolation as fineFrequency(), over the +/-250 Hz that 2 ms blocks can represent
    const double tBlk = period / fs;
    const int nF = 501;      // 2*df from -250..+250 Hz, the unambiguous range for 2 ms blocks
    r.fineAxis.resize(nF);
    r.fineSpectrum.resize(nF);
    int best = 0;
    for (int i = 0; i < nF; ++i) {
        const double f2 = -250.0 + i;
        const cplx rot(std::cos(-kTwoPi * f2 * tBlk), std::sin(-kTwoPi * f2 * tBlk));
        cplx ph(1, 0), acc(0, 0);
        for (int k = 0; k < nBlk; ++k) { acc += cmul(z[k], ph); ph = cmul(ph, rot); }
        r.fineAxis[i] = f2 / 2.0;
        r.fineSpectrum[i] = float(std::abs(acc));
        if (r.fineSpectrum[i] > r.fineSpectrum[best]) best = i;
    }
    double f2 = -250.0 + best;
    if (best > 0 && best < nF - 1) {
        const double y0 = r.fineSpectrum[best - 1], y1 = r.fineSpectrum[best], y2 = r.fineSpectrum[best + 1];
        const double den = y0 - 2 * y1 + y2;
        if (den != 0) f2 += 0.5 * (y0 - y2) / den;
    }
    r.fineDelta = f2 / 2.0;
    r.fineFreq = r.coarseFreq + r.fineDelta;
}

/// Transform sizes of the Galileo search: N samples per 4 ms code period, the spectrum of an 8 ms window (L), and the
/// part of it around the carrier that is kept (M)
///
/// L and M are powers of two. Keeping M of the L bins makes the inverse transforms M points long, and gives the
/// correlation at one lag per L / M samples.
struct E1Sizes
{
    /// @var N
    /// Samples per 4 ms code period (rounded).
    /// @var L
    /// Length of the window transform: the smallest power of two >= 2N.
    /// @var M
    /// Bins of the window spectrum kept around 0 Hz, and the length of the inverse transforms.
    int N = 0, L = 1, M = 1;
};

/// Returns the Galileo transform sizes for a sampling frequency.
///
/// L is the smallest power of two that holds the 8 ms window (2N samples). M starts at L and is halved until the kept
/// band, +/- fs M / (2 L), is narrower than +/-4.5 MHz; it still holds both BOC(1,1) main lobes, which reach
/// +/-2.046 MHz.
/// @param fs Sampling frequency (Hz).
/// @return N, L and M.
E1Sizes e1Sizes(double fs)
{
    E1Sizes z;
    z.N = int(std::lround(kE1CodeMs * fs / 1000.0));
    while (z.L < 2 * z.N) z.L *= 2;
    z.M = z.L;
    while (fs * (z.M / 2) / z.L >= 4.5e6) z.M /= 2;
    return z;
}

/// Doppler bins of the Galileo search over +/-span Hz
///
/// Bins are whole multiples of the FFT bin spacing fs / L, 'step' FFT bins apart (about 125 Hz), as in acquireE1().
/// @param fs Sampling frequency (Hz).
/// @param L Window transform length (E1Sizes::L).
/// @param span One-sided search band (Hz).
/// @return Number of Doppler bins, always odd (centre bin plus the same number either side).
int e1Bins(double fs, int L, double span)
{
    const double binHz = fs / L;
    const int step = std::max(1, int(std::lround(125.0 / binHz)));   // about 1/(2T) for T = 4 ms
    return 2 * int(span / (step * binHz)) + 1;
}

/// Relative cost of one transform of n points: Bluestein (any other size) takes two of a larger power of two
///
/// @param n Transform length.
/// @return n log2(n) for a power of two, else 2 m log2(m) with m the power of two >= 2n - 1 that Bluestein uses.
double fftCost(int n)
{
    int m = 1;
    while (m < n) m *= 2;
    if (m == n) return double(n) * std::log2(double(n));
    while (m < 2 * n - 1) m *= 2;
    return 2.0 * m * std::log2(double(m));
}

/// Rough number of operations each system's search takes, to share the progress between them in proportion to time
///
/// gpsWork() counts, per Doppler bin and 1 ms block, one forward transform plus one inverse per PRN.
/// @param s Search settings.
/// @return Relative cost, comparable with galileoWork() and glonassWork().
double gpsWork(const ReceiverSettings& s)
{
    const int nBins = int(std::floor(2.0 * s.acqSearchBand / s.acqStep + 1e-6)) + 1;
    return double(nBins) * std::max(1, s.acqNonCoherent) * (s.prnList().size() + 1) * fftCost(s.samplesPerCode());
}

/// Rough cost of the Galileo search: per satellite, component (E1-B, E1-C), 8 ms window and Doppler bin, one
/// M-point inverse transform.
/// @param s Search settings.
/// @return Relative cost, comparable with gpsWork().
double galileoWork(const ReceiverSettings& s)
{
    const E1Sizes z = e1Sizes(s.samplingFreq);
    // After GPS (or with a hint) only +/-5 kHz around the receiver clock offset is searched
    // (an estimate: acquireE1() narrows the band only if GPS actually finds a satellite)
    const double span = s.useGps() || s.acqHasDopplerHint ? std::min(s.acqSearchBand, 5000.0) : s.acqSearchBand;
    const int svs = s.acqGalSvids.isEmpty() ? kGalileoMaxSv : int(s.acqGalSvids.size());
    return double(svs) * 2 * std::max(1, s.galNonCoherent) * e1Bins(s.samplingFreq, z.L, span) * fftCost(z.M);
}

/// Rough cost of the GLONASS search: per frequency channel, Doppler bin and 1 ms block, one forward and one inverse
/// transform.
/// @param s Search settings.
/// @return Relative cost, comparable with gpsWork().
double glonassWork(const ReceiverSettings& s)
{
    const int nBins = int(std::floor(2.0 * s.acqSearchBand / s.acqStep + 1e-6)) + 1;
    return double(kGlonassMaxChannel - kGlonassMinChannel + 1) * nBins * std::max(1, s.acqNonCoherent) * 2
           * fftCost(int(std::llround(s.samplingFreq / 1000.0)));
}

/// Galileo E1 search. One 4 ms BOC(1,1) replica is correlated against an 8 ms window, so the window always holds a
/// whole code period and a data or secondary-code sign change cannot cancel the peak. Doppler steps are circular
/// shifts of one spectrum, and only the bins around the carrier are kept, which holds both BOC main lobes.
/// E1-B and E1-C are searched separately: a satellite counts as found only when these two unrelated codes put their
/// peaks at the same delay and Doppler.
///
/// The decision rests on that agreement alone: ReceiverSettings::acqThreshold is not used. The search is parallel
/// over satellites, after the window spectra have been computed in parallel.
/// @param src Sample source.
/// @param s Search settings (galNonCoherent windows, acqGalSvids, band, Doppler hint, fineFreqMs).
/// @param out Output being filled: GPS results already in it centre the Doppler grid. Receives startSample, one
///        result per satellite (appended), or error.
/// @param cancel Optional cancel flag, polled before each satellite; may be null.
/// @param progress Optional progress callback, 0..100 for this search; may be empty.
void acquireE1(const SignalSource& src, const ReceiverSettings& s, AcquisitionOutput& out,
               const std::atomic<bool>* cancel, const Acquisition::Progress& progress)
{
    // Sizes: K windows of 8 ms (each 2N samples); nLag correlation lags of L / M samples cover one code period
    const double fs = s.samplingFreq;
    const double period = kE1CodeMs * fs / 1000.0;
    const E1Sizes z = e1Sizes(fs);
    const int N = z.N, L = z.L, M = z.M;
    const int K = std::max(1, s.galNonCoherent);
    const int nLag = int(std::ceil(double(N) * M / L));
    const int fineMs = std::max(20, s.fineFreqMs);

    // Read the K overlapping windows (each one code period after the last) and the fine-frequency data, with margin
    const qint64 start = qint64(std::llround(s.acqStartMs * fs / 1000.0));
    const int total = int(std::lround((K + 2) * period)) + 2 * N + int(std::lround(fineMs * fs / 1000.0));
    std::vector<float> sI(total), sQ(total);
    const int got = src.read(start, total, sI.data(), sQ.data());
    if (got < int(std::lround(K * period)) + 2 * N) {
        out.error = QStringLiteral("Not enough data for acquisition");
        return;
    }
    out.startSample = start;
    // Remove any DC offset
    double mi = 0, mq = 0;
    for (int i = 0; i < got; ++i) { mi += sI[i]; mq += sQ[i]; }
    mi /= got; mq /= got;
    for (int i = 0; i < got; ++i) { sI[i] -= float(mi); sQ[i] -= float(mq); }

    // GPS has already measured the receiver clock offset, so a narrower band around it is enough
    // (the mean Doppler of the GPS satellites found, else the caller's hint; with neither, the full band around the IF)
    double centre = s.ifFreq, span = s.acqSearchBand;
    double sum = 0;
    int cnt = 0;
    for (const AcqResult& r : out.results)
        if (r.acquired) { sum += r.doppler; ++cnt; }
    if (cnt == 0 && s.acqHasDopplerHint) { sum = s.acqDopplerHint; cnt = 1; }
    if (cnt > 0) {
        centre += sum / cnt;
        span = std::min(span, 5000.0);
    }
    // Doppler grid: bin b shifts the spectrum by fi = centreBin + (b - nd) * step FFT bins of fs / L Hz each, so
    // every bin frequency (IF + Doppler, Hz) is an exact multiple of fs / L
    const double binHz = fs / L;
    const int step = std::max(1, int(std::lround(125.0 / binHz)));   // about 1/(2T) for T = 4 ms
    const int nd = int(span / (step * binHz));
    const int nBins = 2 * nd + 1;
    const int centreBin = int(std::lround(centre / binHz));
    std::vector<double> binFreqs(nBins);
    for (int b = 0; b < nBins; ++b) binFreqs[b] = (centreBin + (b - nd) * step) * binHz;

    // Spectra of the K windows, in parallel: 2N samples from one code period apart, zero-padded to L
    if (progress) progress(0, QStringLiteral("Galileo E1: spectra of %1 signal blocks of 8 ms").arg(K));
    std::vector<int> kIdx(K);
    std::iota(kIdx.begin(), kIdx.end(), 0);
    std::vector<std::vector<cplx>> blocks(K);
    QtConcurrent::blockingMap(kIdx, [&](const int& k) {
        Fft fft(L);
        std::vector<cplx> x(L, cplx(0, 0));
        const int off = int(std::lround(k * period));
        for (int n = 0; n < 2 * N; ++n) x[n] = cplx(sI[off + n], sQ[off + n]);
        fft.forward(x);
        blocks[k] = std::move(x);
    });

    // Satellites to search: the caller's SVIDs, or all 36
    std::vector<int> svids(s.acqGalSvids.begin(), s.acqGalSvids.end());
    if (svids.empty())
        for (int v = 1; v <= kGalileoMaxSv; ++v) svids.push_back(v);
    const int P = int(svids.size());
    std::vector<AcqResult> results(P);
    std::vector<int> pIdx(P);
    std::iota(pIdx.begin(), pIdx.end(), 0);
    std::atomic<int> done{0};
    const double spc = fs / kCaChipRate;                    // samples per chip
    const double lagSamples = double(L) / M;
    // One task per satellite: both components, every window and every Doppler bin
    QtConcurrent::blockingMap(pIdx, [&](const int& p) {
        if (cancel && cancel->load()) return;
        AcqResult& r = results[p];
        const int svid = svids[size_t(p)];
        r.prn = kGalileoIdBase + svid;

        Fft fftL(L), fftM(M);
        std::vector<cplx> rep(L), C(M), Y(M);
        std::vector<float> surfB(size_t(nBins) * nLag, 0.0f), surfC(size_t(nBins) * nLag, 0.0f);
        // comp 0 searches E1-B into surfB, comp 1 E1-C into surfC
        for (int comp = 0; comp < 2; ++comp) {
            // One code period of the BOC(1,1) replica sampled at fs (half-chips at 2 x 1.023 MHz), zero-padded to L
            const auto table = GalileoCode::boc11(comp == 0 ? GalileoCode::e1b(svid) : GalileoCode::e1c(svid));
            const int len = int(table.size());
            std::fill(rep.begin(), rep.end(), cplx(0, 0));
            for (int n = 0; n < N; ++n) rep[n] = cplx(table[int(std::floor(2.0 * n * kCaChipRate / fs)) % len], 0);
            fftL.forward(rep);
            // Keep the M bins around 0 Hz (j < M/2 the positive frequencies, the rest the negative), conjugated.
            // '& (L - 1)' is the index modulo L (L is a power of two), which also wraps negative indices.
            for (int j = 0; j < M; ++j) {
                const int o = j < M / 2 ? j : j - M;
                C[j] = std::conj(rep[o & (L - 1)]);
            }
            std::vector<float>& surf = comp == 0 ? surfB : surfC;
            for (const auto& X : blocks) {
                for (int b = 0; b < nBins; ++b) {
                    // Window spectrum shifted down by fi bins (the carrier wipe-off for this bin) times the conjugate
                    // replica, over the kept bins. The M-point inverse is the circular correlation decimated to one
                    // lag per L / M samples; lags 0..nLag-1 cover one code period, accumulated as power.
                    const int fi = centreBin + (b - nd) * step;
                    for (int j = 0; j < M; ++j) {
                        const int o = j < M / 2 ? j : j - M;
                        Y[j] = cmul(X[(fi + o) & (L - 1)], C[j]);
                    }
                    fftM.inverse(Y);
                    float* dst = surf.data() + size_t(b) * nLag;
                    for (int t = 0; t < nLag; ++t) dst[t] += float(std::norm(Y[t]));
                }
            }
        }

        // Peaks of the two surfaces: they must be within one Doppler bin and two lags (circularly) of each other
        const auto mean = [](const std::vector<float>& v) {
            double m = 0;
            for (float x : v) m += x;
            return m / double(v.size());
        };
        const double mb = mean(surfB), mc = mean(surfC);
        const size_t peakB = size_t(std::max_element(surfB.begin(), surfB.end()) - surfB.begin());
        const size_t peakC = size_t(std::max_element(surfC.begin(), surfC.end()) - surfC.begin());
        const int dLag = std::abs(int(peakB % nLag) - int(peakC % nLag));
        const bool agree = std::abs(int(peakB / nLag) - int(peakC / nLag)) <= 1 && std::min(dLag, nLag - dLag) <= 2;

        // Combined surface: each component divided by its own mean (the noise level), so both weigh the same
        std::vector<float> c(surfB.size());
        for (size_t i = 0; i < c.size(); ++i) c[i] = float(surfB[i] / mb + surfC[i] / mc);
        // Its peak gives the Doppler bin and the lag, converted to samples and chips
        const size_t best = size_t(std::max_element(c.begin(), c.end()) - c.begin());
        const int bStar = int(best / nLag);
        const int tau = int(best % nLag);
        r.peak = c[best];
        r.peakBin = bStar;
        r.codePhase = int(std::lround(tau * lagSamples));
        r.codePhaseChips = r.codePhase / spc;
        r.coarseFreq = binFreqs[bStar];
        r.binFreqs = binFreqs;

        // Second peak: the highest lag of the peak's bin more than one chip (excl lags) away, circularly
        const float* row = c.data() + size_t(bStar) * nLag;
        const int excl = int(std::ceil(spc / lagSamples));
        double second = 0;
        for (int n = 0; n < nLag; ++n) {
            int dist = std::abs(n - tau);
            dist = std::min(dist, nLag - dist);
            if (dist > excl) second = std::max(second, double(row[n]));
        }
        r.secondPeak = second;
        r.noiseMean = 2.0;                                  // each surface is normalised to mean 1
        r.metric = second > 0 ? r.peak / second : 0;
        // Each component holds half of the signal power; T = 4 ms
        // ((peak - noise) / noise = (C/N0) T for one component, so C/N0 = 2 SNR / T for the whole signal)
        const double snr = (r.peak - r.noiseMean) / r.noiseMean;
        r.cn0 = 10.0 * std::log10(std::max(2.0 * snr, 1e-3) / 0.004);
        r.acquired = agree;

        // Diagnostics: code slice at the peak bin, Doppler slice at the peak lag, and the surface max-pooled to at
        // most 2046 columns for the plot
        r.codeSlice.assign(row, row + nLag);
        r.dopplerSlice.resize(nBins);
        for (int bb = 0; bb < nBins; ++bb) r.dopplerSlice[bb] = c[size_t(bb) * nLag + tau];
        const int cols = std::min(nLag, 2046);
        r.surfaceCols = cols;
        r.surface.assign(size_t(nBins) * cols, 0.0f);
        for (int bb = 0; bb < nBins; ++bb) {
            const float* src_ = c.data() + size_t(bb) * nLag;
            for (int col = 0; col < cols; ++col) {
                // Column col takes the maximum of lags [a0, a1), at least one lag
                const int a0 = int((long long)col * nLag / cols);
                const int a1 = std::max(a0 + 1, int((long long)(col + 1) * nLag / cols));
                float m = 0;
                for (int n = a0; n < a1; ++n) m = std::max(m, src_[n]);
                r.surface[size_t(bb) * cols + col] = m;
            }
        }
        // Fine frequency only for satellites found
        if (r.acquired) fineFrequencyE1(sI, sQ, got, fs, s.ifFreq, fineMs, r);
        else r.fineFreq = r.coarseFreq;
        r.doppler = r.fineFreq - s.ifFreq;

        const int d = ++done;
        if (progress)
            progress(d * 100 / P, QStringLiteral("Galileo E1: %1 searched with E1-B and E1-C, %2 of %3 satellites, %4 Doppler bins")
                                      .arg(satName(r.prn)).arg(d).arg(P).arg(nBins));
    });
    if (cancel && cancel->load()) {
        out.error = QStringLiteral("Cancelled");
        return;
    }

    // Satellite Dopplers roughly average out, leaving the IF and clock error
    // (from GPS or the hint as above; otherwise from the Galileo satellites just found)
    if (cnt == 0)
        for (const AcqResult& r : results)
            if (r.acquired) { sum += r.doppler; ++cnt; }
    for (AcqResult& r : results) r.commonDoppler = cnt > 0 ? sum / cnt : 0.0;
    out.results.insert(out.results.end(), results.begin(), results.end());
}

/// GPS C/A search
///
/// Correlates K blocks of 1 ms with every PRN in every Doppler bin, in parallel over the bins, then finds each PRN's
/// peak and fine frequency in parallel over the PRNs. A PRN is acquired when peak / second peak exceeds
/// ReceiverSettings::acqThreshold.
/// @param src Sample source.
/// @param s Search settings (acqNonCoherent, acqSearchBand, acqStep, acqThreshold, PRN list, fineFreqMs).
/// @param out Output to fill: search parameters, bin frequencies, one result per PRN, or error.
/// @param cancel Optional cancel flag, polled before each Doppler bin; may be null.
/// @param progress Optional progress callback, 0..100 for this search; may be empty.
/// @note Holds one full-resolution surface per PRN during the search: PRNs x bins x N floats, about 200 MB for 32
///       PRNs and the default 41 bins (+/-10 kHz in 500 Hz steps) at 38.192 MHz.
void acquireCa(const SignalSource& src, const ReceiverSettings& s, AcquisitionOutput& out,
               const std::atomic<bool>* cancel, const Acquisition::Progress& progress)
{
    // Read K code periods for the search, fineMs for the fine frequency, and two more as margin for the code phase
    const double fs = s.samplingFreq;
    const int N = s.samplesPerCode();
    const int K = std::max(1, s.acqNonCoherent);
    const int fineMs = std::max(10, s.fineFreqMs);
    const qint64 start = qint64(std::llround(s.acqStartMs * fs / 1000.0));
    const int total = N * (K + fineMs + 2);

    out.samplesPerCode = N;
    out.startSample = start;
    out.nonCoherent = K;
    out.fftSize = N;

    std::vector<float> sI(total), sQ(total);
    const int got = src.read(start, total, sI.data(), sQ.data());
    if (got < N * K) {
        out.error = QStringLiteral("Not enough data for acquisition");
        return;
    }
    // Remove any DC offset (matters for zero-IF complex recordings)
    double mi = 0, mq = 0;
    for (int i = 0; i < got; ++i) { mi += sI[i]; mq += sQ[i]; }
    mi /= got; mq /= got;
    for (int i = 0; i < got; ++i) { sI[i] -= float(mi); sQ[i] -= float(mq); }

    // Doppler bins from IF - band to IF + band in acqStep steps (the 1e-6 guards against rounding down)
    const int nBins = int(std::floor(2.0 * s.acqSearchBand / s.acqStep + 1e-6)) + 1;
    out.binFreqs.resize(nBins);
    for (int b = 0; b < nBins; ++b) out.binFreqs[b] = s.ifFreq - s.acqSearchBand + b * s.acqStep;

    const QVector<int> prnList = s.prnList();
    std::vector<int> prns(prnList.begin(), prnList.end());
    const int P = int(prns.size());
    out.results.resize(P);
    for (int p = 0; p < P; ++p) out.results[p].prn = prns[p];

    // ---- FFT of each sampled C/A code replica (conjugated)
    // (one 1 ms period sampled at fs at the nominal chip rate, in parallel over the PRNs)
    if (progress) progress(0, QStringLiteral("GPS L1 C/A: spectra of %1 PRN code replicas").arg(P));
    std::vector<std::vector<cplx>> codeSpec(P);
    std::vector<int> pIdx(P);
    std::iota(pIdx.begin(), pIdx.end(), 0);
    QtConcurrent::blockingMap(pIdx, [&](const int& p) {
        Fft fft(N);
        const auto chips = CaCode::chips(prns[p]);
        std::vector<cplx> c(N);
        for (int n = 0; n < N; ++n) {
            const int ci = int(std::floor(n * kCaChipRate / fs)) % kCaCodeLength;
            c[n] = cplx(chips[ci], 0);
        }
        fft.forward(c);
        for (auto& v : c) v = std::conj(v);
        codeSpec[p] = std::move(c);
    });
    // Record the radix-2 size behind the N-point transform, for the Acquisition page
    {
        Fft probe(N);
        out.fftInternalSize = probe.internalSize();
    }

    // ---- correlation surfaces: corr[p][bin * N + tau]
    // One task per Doppler bin: mix each 1 ms block to baseband at the bin frequency, transform it once, and
    // correlate it with every PRN. A task writes only its own bin's row of each surface, so no locking is needed.
    std::vector<std::vector<float>> corr(P, std::vector<float>(size_t(nBins) * N, 0.0f));
    std::atomic<int> done{0};
    std::vector<int> bins(nBins);
    std::iota(bins.begin(), bins.end(), 0);
    QtConcurrent::blockingMap(bins, [&](const int& b) {
        if (cancel && cancel->load()) return;
        Fft fft(N);
        std::vector<cplx> X(N), Y(N);
        const double w = -kTwoPi * out.binFreqs[b] / fs;
        for (int k = 0; k < K; ++k) {
            const int off = k * N;
            // Carrier wipe-off: multiply by exp(j w n); the phase uses the index within the whole block
            for (int n = 0; n < N; ++n) {
                const double a = w * double(off + n);
                const double c = std::cos(a), sn = std::sin(a);
                const double x = sI[off + n], y = sQ[off + n];
                X[n] = cplx(x * c - y * sn, x * sn + y * c);
            }
            fft.forward(X);
            // R = IFFT(X conj(C)): the circular correlation at all N code phases; |R|^2 summed over the K blocks
            for (int p = 0; p < P; ++p) {
                const cplx* C = codeSpec[p].data();
                for (int n = 0; n < N; ++n) Y[n] = cmul(X[n], C[n]);
                fft.inverse(Y);
                float* dst = corr[p].data() + size_t(b) * N;
                for (int n = 0; n < N; ++n) dst[n] += float(std::norm(Y[n]));
            }
        }
        // The correlation takes the first 90 % of this search's progress, the peak search the rest
        const int d = ++done;
        if (progress)
            progress(d * 90 / nBins, QStringLiteral("GPS L1 C/A: %1 of %2 Doppler bins correlated with %3 PRNs, %4 ms each (%5 Hz)")
                                         .arg(d).arg(nBins).arg(P).arg(K).arg(out.binFreqs[b] - s.ifFreq, 0, 'f', 0));
    });
    if (cancel && cancel->load()) {
        out.error = QStringLiteral("Cancelled");
        return;
    }

    // ---- peak search, metrics, diagnostics and fine frequency
    // (one task per PRN; excl is one chip in samples)
    const double spc = double(N) / kCaCodeLength;   // samples per chip
    const int excl = int(std::ceil(spc));
    done = 0;
    QtConcurrent::blockingMap(pIdx, [&](const int& p) {
        // Highest point of the surface: Doppler bin bStar and code phase tau (samples)
        AcqResult& r = out.results[p];
        std::vector<float>& c = corr[p];
        const size_t best = size_t(std::max_element(c.begin(), c.end()) - c.begin());
        const int bStar = int(best / N);
        const int tau = int(best % N);
        r.peak = c[best];
        r.peakBin = bStar;
        r.codePhase = tau;
        r.codePhaseChips = tau / spc;
        r.coarseFreq = out.binFreqs[bStar];

        // In the peak's bin: second peak more than one chip away, noise mean over lags more than two chips away
        // (distances circular, as the correlation is)
        const float* row = c.data() + size_t(bStar) * N;
        double second = 0, sum = 0;
        int cnt = 0;
        for (int n = 0; n < N; ++n) {
            int dist = std::abs(n - tau);
            dist = std::min(dist, N - dist);
            if (dist > excl) second = std::max(second, double(row[n]));
            if (dist > 2 * excl) { sum += row[n]; ++cnt; }
        }
        r.secondPeak = second;
        r.noiseMean = cnt > 0 ? sum / cnt : 0;
        r.metric = second > 0 ? r.peak / second : 0;
        // (peak - noise) / noise = (C/N0) T with T = 1 ms
        const double snr = r.noiseMean > 0 ? (r.peak - r.noiseMean) / r.noiseMean : 0;
        r.cn0 = 10.0 * std::log10(std::max(snr, 1e-3) / 1e-3);
        r.acquired = r.metric > s.acqThreshold;

        // Diagnostics: code slice at the peak bin, Doppler slice at the peak phase, surface max-pooled for the plot
        r.codeSlice.assign(row, row + N);
        r.dopplerSlice.resize(nBins);
        for (int bb = 0; bb < nBins; ++bb) r.dopplerSlice[bb] = c[size_t(bb) * N + tau];

        const int cols = std::min(N, 2046);
        r.surfaceCols = cols;
        r.surface.assign(size_t(nBins) * cols, 0.0f);
        for (int bb = 0; bb < nBins; ++bb) {
            const float* src_ = c.data() + size_t(bb) * N;
            for (int col = 0; col < cols; ++col) {
                // Column col takes the maximum of samples [a0, a1), at least one
                const int a0 = int((long long)col * N / cols);
                const int a1 = std::max(a0 + 1, int((long long)(col + 1) * N / cols));
                float m = 0;
                for (int n = a0; n < a1; ++n) m = std::max(m, src_[n]);
                r.surface[size_t(bb) * cols + col] = m;
            }
        }
        std::vector<float>().swap(c);    // free full-resolution surface

        // Fine frequency for every PRN, acquired or not
        fineFrequency(sI, sQ, got, fs, fineMs, r);
        r.doppler = r.fineFreq - s.ifFreq;
        const int d = ++done;
        if (progress)
            progress(90 + d * 10 / P, QStringLiteral("GPS L1 C/A: peak and fine frequency of PRN %1, %2 of %3 PRNs").arg(r.prn).arg(d).arg(P));
    });
}

/// GLONASS L1OF search: one code, so each frequency channel is searched for it around its own IF
///
/// One task per frequency channel (-7..+6, in parallel) searches the Doppler bins around the channel's IF
/// (ReceiverSettings::glonassIf()) with K blocks of 1 ms, keeps the bin with the highest peak, and for an acquired
/// channel estimates the fine frequency from 40 ms of 1 ms correlations. Fills only the basic result fields: no
/// diagnostic surfaces or slices.
/// @param src Sample source.
/// @param s Search settings (acqNonCoherent, acqSearchBand, acqStep, acqThreshold).
/// @param out Output to fill: search parameters, one result per channel (appended), or error.
/// @param cancel Optional cancel flag, polled before each channel; may be null. A cancelled search sets
///        out.error to "Cancelled" and adds no results.
/// @param progress Optional progress callback, 0..100 for this search; may be empty.
void acquireG1(const SignalSource& src, const ReceiverSettings& s, AcquisitionOutput& out, const std::atomic<bool>* cancel,
               const Acquisition::Progress& progress)
{
    // N samples per 1 ms code period; the fine estimate uses kFineMs of data in coherent blocks of kFineBlockMs
    const double fs = s.samplingFreq;
    const int N = int(std::llround(fs / 1000.0));
    const int K = std::max(1, s.acqNonCoherent);
    constexpr int kFineMs = 40, kFineBlockMs = 10;
    // Both the search and the fine estimate start at the first sample, so the longer of the two is read; all of it
    // must be there
    const qint64 start = qint64(std::llround(s.acqStartMs * fs / 1000.0));
    const int total = N * std::max(K, kFineMs);
    std::vector<float> sI(total), sQ(total);
    const int got = src.read(start, total, sI.data(), sQ.data());
    if (got < total) {
        out.error = QStringLiteral("Not enough data for acquisition");
        return;
    }
    // Remove any DC offset
    double mi = 0, mq = 0;
    for (int i = 0; i < got; ++i) { mi += sI[i]; mq += sQ[i]; }
    for (int i = 0; i < got; ++i) { sI[i] -= float(mi / got); sQ[i] -= float(mq / got); }

    // GLONASS is only searched on its own, so it uses the output's search parameters itself
    out.samplesPerCode = N;
    out.startSample = start;
    out.nonCoherent = K;
    out.fftSize = N;
    // One sampled code period (the same for every channel) and its conjugate spectrum
    const auto chips = GlonassCode::chips();
    std::vector<float> rep(N);
    std::vector<cplx> spec(N);
    for (int n = 0; n < N; ++n) {
        rep[n] = chips[size_t(int(std::floor(n * kGlonassChipRate / fs)) % kGlonassCodeLength)];
        spec[n] = cplx(rep[n], 0);
    }
    { Fft fft(N); fft.forward(spec); }
    for (cplx& v : spec) v = std::conj(v);

    const int nBins = int(std::floor(2.0 * s.acqSearchBand / s.acqStep + 1e-6)) + 1;
    std::vector<AcqResult> found(kGlonassMaxChannel - kGlonassMinChannel + 1);
    std::vector<int> idx(found.size());
    std::iota(idx.begin(), idx.end(), 0);
    std::atomic<int> done{0};
    QtConcurrent::blockingMap(idx, [&](const int& i) {
        if (cancel && cancel->load()) return;
        AcqResult& r = found[size_t(i)];
        const int channel = kGlonassMinChannel + i;
        const double centre = s.glonassIf(channel);
        r.prn = glonassId(channel);
        Fft fft(N);
        std::vector<cplx> X(N), Y(N);
        std::vector<float> row(N), best(N);
        double bestPeak = -1, bestFreq = centre;
        // Doppler bins around the channel's IF; only the row of the bin with the highest peak is kept
        for (int b = 0; b < nBins; ++b) {
            const double f = centre - s.acqSearchBand + b * s.acqStep;
            const double w = -kTwoPi * f / fs;
            std::fill(row.begin(), row.end(), 0.0f);
            // K blocks of 1 ms: carrier wipe-off, FFT correlation, |R|^2 summed
            for (int k = 0; k < K; ++k) {
                for (int n = 0; n < N; ++n) {
                    const double p = w * double(k * N + n), c = std::cos(p), sn = std::sin(p);
                    const double x = sI[k * N + n], y = sQ[k * N + n];
                    X[n] = cplx(x * c - y * sn, x * sn + y * c);
                }
                fft.forward(X);
                for (int n = 0; n < N; ++n) Y[n] = cmul(X[n], spec[n]);
                fft.inverse(Y);
                for (int n = 0; n < N; ++n) row[n] += float(std::norm(Y[n]));
            }
            const double peak = *std::max_element(row.begin(), row.end());
            if (peak > bestPeak) { bestPeak = peak; bestFreq = f; best = row; r.peakBin = b; }
        }
        // Metrics as for GPS: second peak more than one chip away, noise mean over lags more than two chips away
        const int tau = int(std::max_element(best.begin(), best.end()) - best.begin());
        const double spc = N / double(kGlonassCodeLength);
        const int excl = int(std::ceil(spc));
        double second = 0, sum = 0;
        int cnt = 0;
        for (int n = 0; n < N; ++n) {
            int d = std::abs(n - tau);
            d = std::min(d, N - d);
            if (d > excl) second = std::max(second, double(best[n]));
            if (d > 2 * excl) { sum += best[n]; ++cnt; }
        }
        r.peak = bestPeak;
        r.secondPeak = second;
        r.noiseMean = cnt ? sum / cnt : 0;
        r.metric = second > 0 ? bestPeak / second : 0;
        // (peak - noise) / noise = (C/N0) T with T = 1 ms
        r.cn0 = 10.0 * std::log10(std::max(r.noiseMean > 0 ? (bestPeak - r.noiseMean) / r.noiseMean : 0, 1e-3) / 1e-3);
        r.codePhase = tau;
        r.codePhaseChips = tau / spc;
        r.coarseFreq = bestFreq;
        r.acquired = r.metric > s.acqThreshold;
        r.fineFreq = bestFreq;
        if (r.acquired) {
            // Fine frequency from 1 ms correlations, in 10 ms blocks summed by power so that bit edges matter little
            // ms[m]: millisecond m with the carrier at bestFreq and the code at the peak's phase wiped off. The code
            // repeats every millisecond, so each one holds it circularly shifted by tau: index (n - tau) mod N.
            std::vector<std::complex<double>> ms(kFineMs);
            const double w = -kTwoPi * bestFreq / fs;
            for (int m = 0; m < kFineMs; ++m) {
                std::complex<double> v = 0;
                for (int n = 0; n < N; ++n) {
                    const int q = m * N + n;
                    const double p = w * double(q);
                    const double code = rep[size_t(((n - tau) % N + N) % N)];
                    v += code * std::complex<double>(sI[q], sQ[q]) * std::complex<double>(std::cos(p), std::sin(p));
                }
                ms[size_t(m)] = v;
            }
            // Trial offsets df of -350..+350 Hz in 5 Hz steps (more than half the default 500 Hz bin): rotate each
            // millisecond back by df, sum coherently over each 10 ms block, add the block powers; keep the best df
            double top = -1;
            for (double df = -350; df <= 350; df += 5) {
                double power = 0;
                for (int b = 0; b + kFineBlockMs <= kFineMs; b += kFineBlockMs) {
                    std::complex<double> v = 0;
                    for (int m = 0; m < kFineBlockMs; ++m) {
                        const double p = -kTwoPi * df * (b + m) * 1e-3;
                        v += ms[size_t(b + m)] * std::complex<double>(std::cos(p), std::sin(p));
                    }
                    power += std::norm(v);
                }
                if (power > top) { top = power; r.fineFreq = bestFreq + df; r.fineDelta = df; }
            }
        }
        // Doppler relative to the channel's own IF
        r.doppler = r.fineFreq - centre;
        const int d = ++done;
        if (progress)
            progress(d * 100 / int(found.size()), QStringLiteral("GLONASS L1OF: frequency channel %1 searched, %2 of %3 channels, %4 Doppler bins")
                                                      .arg(channel).arg(d).arg(found.size()).arg(nBins));
    });
    // A cancelled search says so, as the GPS and Galileo searches do, rather than give channels it never searched
    if (cancel && cancel->load()) {
        out.error = QStringLiteral("Cancelled");
        return;
    }
    out.results.insert(out.results.end(), std::make_move_iterator(found.begin()), std::make_move_iterator(found.end()));
}

} // namespace

AcquisitionOutput Acquisition::run(const SignalSource& src, const ReceiverSettings& s,
                                   const std::atomic<bool>* cancel,
                                   const Progress& progress)
{
    AcquisitionOutput out;
    QElapsedTimer timer;
    timer.start();

    // Each system gets the share of the progress that its search takes of the time: with GPS and Galileo, the
    // Galileo search is usually several times longer
    const double gps = s.useGps() ? gpsWork(s) : 0, gal = s.useGalileo() ? galileoWork(s) : 0, glo = s.useGlonass() ? glonassWork(s) : 0;
    const double total = std::max(gps + gal + glo, 1.0);
    // share(before, work) maps a search's own 0..100 onto its slice of the overall percentage. The wrapper refers to
    // 'progress' by reference, which is safe: it is used only within this call.
    const auto share = [&](double before, double work) -> Progress {
        if (!progress) return {};
        const double base = 100.0 * before / total, span = 100.0 * work / total;
        return [&progress, base, span](int p, const QString& what) { progress(int(base + span * p / 100.0), what); };
    };
    // GPS first: Galileo centres its Doppler grid on the GPS results already in 'out'. An error stops the rest.
    if (s.useGps()) acquireCa(src, s, out, cancel, share(0, gps));
    if (out.error.isEmpty() && s.useGalileo()) acquireE1(src, s, out, cancel, share(gps, gal));
    if (out.error.isEmpty() && s.useGlonass()) acquireG1(src, s, out, cancel, share(gps + gal, glo));
    if (progress) progress(100, QStringLiteral("Search finished"));
    out.elapsedSec = timer.elapsed() / 1000.0;
    return out;
}

} // namespace gnss
