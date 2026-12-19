/// @file SignalAnalysis.h
/// @brief Raw-signal diagnostics: sample statistics, Welch power spectral density and spectrogram.
///
/// These are the computations behind the Raw signal page (RawSignalPage), which runs them on the GUI thread over a
/// range of the open recording or, in live mode, of the newest samples of the ring. They show the front-end filter
/// shape and how well the samples use the quantiser; the GNSS signals themselves lie below the noise. The functions
/// only read the source, keep no state and may run on any thread.

#pragma once

#include "SignalSource.h"

#include <map>
#include <vector>

namespace gnss {

/// Statistics of a block of samples, from analysis::computeStats(). Sample values are in ADC levels, as
/// SignalSource::read() returns them.
struct RawStats
{
    qint64 count = 0;                           ///< Samples analysed
    /// @var mean
    /// Mean of the I (or real) channel (ADC levels).
    /// @var stddev
    /// Standard deviation of I (ADC levels).
    /// @var rms
    /// Root mean square of I (ADC levels), DC included.
    /// @var minV
    /// Lowest I value.
    /// @var maxV
    /// Highest I value.
    double mean = 0, stddev = 0, rms = 0, minV = 0, maxV = 0;
    /// @var skewness
    /// Skewness of I (third standardised moment; 0 for a symmetric distribution).
    /// @var kurtosis
    /// Kurtosis of I (fourth standardised moment): kurtosis = 3 for a Gaussian.
    double skewness = 0, kurtosis = 0;
    int distinctLevels = 0;                     ///< Number of different I values (histogram bins in use)
    double bitsUsed = 0;                        ///< log2(number of distinct levels)
    double clipFraction = 0;                    ///< fraction of samples at min or max level
    std::map<int, qint64> histogram;            ///< value -> count (I channel), values rounded to integers
    // Optional quadrature-channel statistics
    bool hasQ = false;                          ///< The source is complex and the Q fields below are valid
    /// @var meanQ
    /// Mean of the Q channel (ADC levels).
    /// @var stddevQ
    /// Standard deviation of Q (ADC levels).
    double meanQ = 0, stddevQ = 0;
    double iqCorrelation = 0;                   ///< normalised I/Q correlation (quadrature balance; 0 when ideal)
};

/// Power spectral density from analysis::welchPsd().
struct Psd
{
    /// Hz: absolute 0..fs/2 for real input; for complex input -fs/2..+fs/2 relative to the centre of the band.
    std::vector<double> freq;
    std::vector<double> powerDb;                ///< dB (relative): 10 log10 of the PSD in ADC levels^2 per Hz
    int nfft = 0;                               ///< FFT length per segment
    int segments = 0;                           ///< Segments averaged
    double resolution = 0;                      ///< Hz per bin
};

/// Time-frequency power map from analysis::spectrogram().
struct Spectrogram
{
    /// @var nt
    /// Number of time slices (rows).
    /// @var nf
    /// Number of frequency bins per slice (columns).
    int nt = 0, nf = 0;
    /// row-major [t * nf + f]: mean power per bin in dB (-200 for a slice with no data). Frequencies run upward
    /// from f0 in steps of fs / nfft.
    std::vector<float> db;
    /// @var t0
    /// seconds: start of the analysed range (sample index / fs).
    /// @var t1
    /// seconds: end of the analysed range.
    double t0 = 0, t1 = 0;
    /// @var f0
    /// Hz: lower edge of the frequency span (0 for real input, -fs/2 for I/Q).
    /// @var f1
    /// Hz: upper edge of the frequency span (fs/2).
    double f0 = 0, f1 = 0;
};

namespace analysis {

/// Computes statistics of the samples [start, start + count) of the I (or real) channel, and of Q for complex data.
/// @param src Sample source; nothing is computed if it is not open.
/// @param start First sample index.
/// @param count Number of samples; clipped to the end of the data.
/// @return The statistics; all zero if the source is closed or the range is empty.
RawStats computeStats(const SignalSource& src, qint64 start, qint64 count);

/// Welch averaged periodogram with a Hann window and 50 % overlap.
///
/// Averages the windowed, mean-removed spectra of every whole nfft-sample segment of the range, hop nfft / 2. Real
/// input gives the one-sided spectrum 0..fs/2; complex input the two-sided spectrum, re-ordered to run from -fs/2.
/// @param src Sample source.
/// @param fs Sampling frequency (Hz).
/// @param start First sample index.
/// @param count Number of samples; clipped to the end of the data.
/// @param nfft FFT length (any length; a power of two is fastest).
/// @return The spectrum; empty if the source is closed or holds fewer than nfft samples in the range.
Psd welchPsd(const SignalSource& src, double fs, qint64 start, qint64 count, int nfft);

/// Waterfall over [start, start+count): nSlices spectra, each averaging 'avg' FFTs.
///
/// The range is cut into nSlices equal slices; each slice's spectrum averages up to avg Hann-windowed segments of
/// nfft samples (hop nfft / 2) from the start of the slice.
/// @param src Sample source.
/// @param fs Sampling frequency (Hz).
/// @param start First sample index.
/// @param count Number of samples; clipped to the end of the data.
/// @param nfft FFT length per segment.
/// @param nSlices Number of time slices (rows), 1 or more.
/// @param avg Segments averaged per slice.
/// @return The map; empty if the source is closed, the range is shorter than nfft or nSlices is not positive.
Spectrogram spectrogram(const SignalSource& src, double fs, qint64 start, qint64 count, int nfft,
                        int nSlices, int avg);

} // namespace analysis
} // namespace gnss
