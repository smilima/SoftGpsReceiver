/// @file SignalAnalysis.cpp
/// @brief Implements the raw-signal diagnostics: one-pass sample statistics, Welch PSD and spectrogram.
///
/// Statistics are accumulated in one pass over the data in 1 Mi-sample chunks, so a whole recording can be analysed
/// without holding it in memory. Both spectral estimates share accumulateSpectra(), which sums the squared magnitude
/// of Hann-windowed, mean-removed FFT segments.

#include "SignalAnalysis.h"
#include "Constants.h"
#include "Fft.h"

#include <algorithm>
#include <cmath>

namespace gnss {
namespace analysis {

RawStats computeStats(const SignalSource& src, qint64 start, qint64 count)
{
    RawStats st;
    if (!src.isOpen()) return st;
    count = std::min(count, src.numSamples() - start);
    if (count <= 0) return st;

    // One pass in chunks of 2^20 samples: power sums of I (s1, s2), of Q (q1, q2), the I*Q product, extremes and
    // the I histogram. s3 and s4 are filled from the histogram afterwards.
    const int chunk = 1 << 20;
    std::vector<float> bi(chunk), bq(chunk);
    double s1 = 0, s2 = 0, s3 = 0, s4 = 0, q1 = 0, q2 = 0, iq = 0;
    double mn = 1e300, mx = -1e300;
    qint64 done = 0;
    while (done < count) {
        const int n = src.read(start + done, int(std::min<qint64>(chunk, count - done)), bi.data(), bq.data());
        if (n <= 0) break;
        for (int i = 0; i < n; ++i) {
            const double v = bi[i];
            s1 += v; s2 += v * v;
            mn = std::min(mn, v); mx = std::max(mx, v);
            st.histogram[int(std::lround(v))]++;
            if (src.isComplex()) { q1 += bq[i]; q2 += double(bq[i]) * bq[i]; iq += v * bq[i]; }
        }
        done += n;
    }
    st.count = done;
    // If nothing could be read (start outside the data, or already overwritten in a ring), done is 0 and the
    // divisions below give NaN
    const double N = double(done);
    st.mean = s1 / N;
    const double var = std::max(0.0, s2 / N - st.mean * st.mean);
    st.stddev = std::sqrt(var);
    st.rms = std::sqrt(s2 / N);
    st.minV = mn; st.maxV = mx;
    // central moments from the histogram (exact for integer data)
    // (for uint8 data the levels are half-integers, which the histogram rounds, so these are approximate)
    for (const auto& kv : st.histogram) {
        const double d = kv.first - st.mean;
        s3 += kv.second * d * d * d;
        s4 += kv.second * d * d * d * d;
    }
    if (var > 0) {
        st.skewness = (s3 / N) / std::pow(var, 1.5);
        st.kurtosis = (s4 / N) / (var * var);
    }
    st.distinctLevels = int(st.histogram.size());
    st.bitsUsed = st.distinctLevels > 0 ? std::log2(double(st.distinctLevels)) : 0;
    // Clipping: the samples in the lowest and highest histogram bins
    qint64 clip = 0;
    if (!st.histogram.empty()) clip = st.histogram.begin()->second + st.histogram.rbegin()->second;
    st.clipFraction = double(clip) / N;
    if (src.isComplex()) {
        st.hasQ = true;
        st.meanQ = q1 / N;
        st.stddevQ = std::sqrt(std::max(0.0, q2 / N - st.meanQ * st.meanQ));
        // Correlation coefficient cov(I, Q) / (sigma_I sigma_Q): 0 for balanced quadrature channels
        const double cov = iq / N - st.mean * st.meanQ;
        st.iqCorrelation = (st.stddev > 0 && st.stddevQ > 0) ? cov / (st.stddev * st.stddevQ) : 0;
    }
    return st;
}

/// Returns the symmetric Hann window of n points, w[i] = 0.5 - 0.5 cos(2 pi i / (n - 1)).
/// @param n Window length, 2 or more.
/// @return n window values, 0 at both ends and 1 in the middle.
static std::vector<double> hann(int n)
{
    std::vector<double> w(n);
    for (int i = 0; i < n; ++i) w[i] = 0.5 - 0.5 * std::cos(kTwoPi * i / (n - 1));
    return w;
}

/// Accumulates |FFT|^2 of 'avg' segments starting at 'start' (stride nfft/2).
///
/// Adds the squared FFT magnitude of up to maxSegments segments of fft.size() samples to acc. Each segment has its
/// own I and Q means removed (so the DC spike does not dominate) and is multiplied by the window. Segments start
/// every nfft / 2 samples (50 % overlap) and must lie wholly within [start, start + count); a short read ends the
/// loop.
/// @param src Sample source.
/// @param fft Transform of the segment length nfft; its scratch memory is used.
/// @param w Window of nfft points.
/// @param start First sample of the first segment.
/// @param count Length of the range the segments must fit in (samples).
/// @param maxSegments Most segments to take (spectrogram's 'avg').
/// @param acc nfft accumulators, in FFT bin order (bin 0 = DC); added to, not cleared.
/// @return Number of segments accumulated.
static int accumulateSpectra(const SignalSource& src, Fft& fft, const std::vector<double>& w,
                             qint64 start, qint64 count, int maxSegments, std::vector<double>& acc)
{
    const int nfft = fft.size();
    const int hop = nfft / 2;
    std::vector<float> bi(nfft), bq(nfft);
    std::vector<cplx> x(nfft);
    int seg = 0;
    for (qint64 pos = start; pos + nfft <= start + count && seg < maxSegments; pos += hop, ++seg) {
        if (src.read(pos, nfft, bi.data(), bq.data()) < nfft) break;
        double mi = 0, mq = 0;
        for (int i = 0; i < nfft; ++i) { mi += bi[i]; mq += bq[i]; }
        mi /= nfft; mq /= nfft;
        for (int i = 0; i < nfft; ++i) x[i] = cplx((bi[i] - mi) * w[i], (bq[i] - mq) * w[i]);
        fft.forward(x);
        for (int i = 0; i < nfft; ++i) acc[i] += std::norm(x[i]);
    }
    return seg;
}

Psd welchPsd(const SignalSource& src, double fs, qint64 start, qint64 count, int nfft)
{
    Psd p;
    if (!src.isOpen()) return p;
    count = std::min(count, src.numSamples() - start);
    if (count < nfft) return p;
    Fft fft(nfft);
    const auto w = hann(nfft);
    std::vector<double> acc(nfft, 0.0);
    // Every segment of the range (1 << 30 is effectively no limit)
    const int seg = accumulateSpectra(src, fft, w, start, count, 1 << 30, acc);
    if (seg == 0) return p;
    p.nfft = nfft;
    p.segments = seg;
    p.resolution = fs / nfft;
    // PSD scaling: divide by the number of segments, the window power sum(w^2) and fs, giving units^2 per Hz
    double wp = 0;
    for (double v : w) wp += v * v;
    const double norm = 1.0 / (seg * wp * fs);
    if (src.isComplex()) {
        // Two-sided spectrum, re-ordered so that it runs from -fs/2 to just below +fs/2
        p.freq.resize(nfft); p.powerDb.resize(nfft);
        for (int i = 0; i < nfft; ++i) {
            const int k = (i + nfft / 2) % nfft;     // fftshift
            p.freq[i] = (i - nfft / 2) * fs / nfft;
            p.powerDb[i] = 10.0 * std::log10(std::max(acc[k] * norm, 1e-30));
        }
    } else {
        // Real input: the negative frequencies mirror the positive ones, so fold them in (x 2) and keep 0..fs/2
        const int half = nfft / 2 + 1;
        p.freq.resize(half); p.powerDb.resize(half);
        for (int i = 0; i < half; ++i) {
            p.freq[i] = i * fs / nfft;
            p.powerDb[i] = 10.0 * std::log10(std::max(2.0 * acc[i] * norm, 1e-30));
        }
    }
    return p;
}

Spectrogram spectrogram(const SignalSource& src, double fs, qint64 start, qint64 count, int nfft,
                        int nSlices, int avg)
{
    Spectrogram sg;
    if (!src.isOpen()) return sg;
    count = std::min(count, src.numSamples() - start);
    if (count < nfft || nSlices <= 0) return sg;
    Fft fft(nfft);
    const auto w = hann(nfft);
    const bool cpx = src.isComplex();
    // Complex input keeps all nfft bins (shifted to start at -fs/2); real input the nfft/2 + 1 bins of 0..fs/2
    const int nf = cpx ? nfft : nfft / 2 + 1;
    sg.nt = nSlices;
    sg.nf = nf;
    sg.db.assign(size_t(nSlices) * nf, -200.0f);
    sg.t0 = double(start) / fs;
    sg.t1 = double(start + count) / fs;
    sg.f0 = cpx ? -fs / 2 : 0;
    sg.f1 = cpx ? fs / 2 : fs / 2;
    // Each slice averages up to 'avg' segments from its own start; a slice shorter than nfft still reads nfft
    // samples, overlapping the next slice
    const qint64 sliceLen = count / nSlices;
    std::vector<double> acc(nfft);
    for (int t = 0; t < nSlices; ++t) {
        std::fill(acc.begin(), acc.end(), 0.0);
        const qint64 s0 = start + qint64(t) * sliceLen;
        const int seg = accumulateSpectra(src, fft, w, s0, std::max<qint64>(sliceLen, nfft), avg, acc);
        if (seg == 0) continue;
        // Mean power per bin in dB, not scaled to a density as in welchPsd()
        for (int i = 0; i < nf; ++i) {
            const int k = cpx ? (i + nfft / 2) % nfft : i;
            sg.db[size_t(t) * nf + i] = float(10.0 * std::log10(std::max(acc[k] / seg, 1e-30)));
        }
    }
    return sg;
}

} // namespace analysis
} // namespace gnss
