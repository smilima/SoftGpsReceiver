/// @file Acquisition.h
/// @brief Signal acquisition: the parallel code-phase search that finds which satellites are present, with their
/// code phase and carrier frequency.
///
/// Acquisition is the first stage of the receiver. For each satellite it searches a grid of Doppler bins: the signal
/// is mixed to baseband at the bin frequency and circularly correlated with the satellite's code replica through
/// FFTs, which gives every code phase of the bin at once. Several code periods are summed non-coherently, the peak is
/// tested against the rest of the correlation, and a fine frequency estimate refines the bin frequency for the
/// tracking loops. GPS L1 C/A (1 ms), Galileo E1-B/E1-C (4 ms BOC(1,1), both components must agree) and GLONASS
/// L1OF (one code, searched on each of the 14 frequency channels) each have their own search; see Acquisition.cpp
/// and docs/help/how-it-works.html.
///
/// Callers: Receiver::runAcquisition() (the batch pipeline, on the worker thread MainWindow starts, or on the main
/// thread of the command-line program), and LiveEngine's acquisition thread, which searches the newest samples for
/// satellites without a channel. Results feed the tracking channels (Receiver::runTracking(), LiveEngine) and the
/// Acquisition page.

#pragma once

#include "SignalSource.h"
#include "Settings.h"

#include <QString>
#include <atomic>
#include <functional>
#include <vector>

namespace gnss {

/// Outcome of the search for one satellite (one GLONASS frequency channel): detection, metrics, code phase and
/// frequency, plus the correlation data the Acquisition page plots.
///
/// Correlation values are powers summed over the non-coherent blocks, in arbitrary units for GPS and GLONASS; for
/// Galileo they are normalised so that the noise mean of each component is 1. GLONASS results leave the diagnostic
/// vectors empty.
struct AcqResult
{
    int prn = 0;                ///< Satellite id (GPS PRN, 100 + Galileo SVID, or 200 + GLONASS channel + 8)
    /// Detection decision: metric above ReceiverSettings::acqThreshold for GPS and GLONASS; for Galileo, the E1-B and
    /// E1-C peaks at the same Doppler (within one bin) and delay (within two lags).
    bool acquired = false;
    double metric = 0;          ///< peak / second peak
    double peak = 0;            ///< Correlation power at the peak
    double secondPeak = 0;      ///< Highest power more than one chip from the peak, in the peak's Doppler bin
    /// Mean correlation power away from the peak (GPS, GLONASS: more than two chips from it in the peak's bin);
    /// 2 for Galileo, the sum of two surfaces normalised to mean 1.
    double noiseMean = 0;
    double cn0 = 0;             ///< dB-Hz estimate from the correlation peak
    /// Sample (within the code period) at which the code starts, counted from the first sample searched
    /// (AcquisitionOutput::startSample, or startSample below in live mode).
    int codePhase = 0;
    qint64 startSample = 0;     ///< live mode: first sample of the data searched, to which codePhase refers
    double codePhaseChips = 0;  ///< codePhase in chips of the satellite's code
    double coarseFreq = 0;      ///< Hz (IF + Doppler bin)
    double fineFreq = 0;        ///< Hz after fine estimation (coarseFreq when none was made)
    double fineDelta = 0;       ///< fine - coarse (Hz)
    double doppler = 0;         ///< fineFreq - nominal IF (Hz); for GLONASS, minus the channel's own IF
    double commonDoppler = 0;   ///< Galileo only: Doppler shared by all satellites, i.e. the IF and clock error
    /// Index of the Doppler bin holding the peak: into AcquisitionOutput::binFreqs for GPS, binFreqs below for Galileo,
    /// and into the channel's own grid (centre - band + index x step) for GLONASS.
    int peakBin = 0;

    // Diagnostics for display
    int surfaceCols = 0;                 ///< decimated code-phase columns (max-pooled), at most 2046
    std::vector<float> surface;          ///< [bin * surfaceCols + col]: each column the maximum over its lags
    /// full resolution at the peak Doppler bin: one value per sample of the code period for GPS, one per lag of
    /// L / M samples for Galileo (see Acquisition.cpp)
    std::vector<float> codeSlice;
    std::vector<float> dopplerSlice;     ///< per Doppler bin at the peak code phase
    std::vector<double> binFreqs;        ///< Galileo only: its own Doppler bins (Hz); GPS shares the list in the output
    std::vector<double> fineAxis;        ///< Hz offset from the coarse frequency
    std::vector<float> fineSpectrum;     ///< spectrum of the squared (data-wiped) signal: |DFT(P_k^2)| per fineAxis
};

/// Everything one Acquisition::run() produces: the per-satellite results and the parameters of the search.
struct AcquisitionOutput
{
    /// one per searched PRN: GPS first, then Galileo, then GLONASS channels -7..+6
    std::vector<AcqResult> results;
    std::vector<double> binFreqs;        ///< Hz: centre frequency of each GPS Doppler bin (IF + offset)
    int samplesPerCode = 0;              ///< Samples in one 1 ms code period (GPS or GLONASS search)
    qint64 startSample = 0;              ///< First sample of the data searched (ReceiverSettings::acqStartMs)
    int nonCoherent = 0;                 ///< 1 ms correlations summed per bin (GPS or GLONASS search)
    int fftSize = 0;                     ///< FFT length of the GPS or GLONASS search (samplesPerCode)
    int fftInternalSize = 0;             ///< Radix-2 length the GPS FFT actually runs (Fft::internalSize())
    double elapsedSec = 0;               ///< Wall-clock time of the whole search (s)
    QString error;                       ///< Empty on success; otherwise why the search stopped
};

/// The acquisition stage: a single static entry point, run().
class Acquisition
{
public:
    /// Receives 0..100 and what is being searched; may be called from worker threads
    ///
    /// The percentage covers the whole run(), not one system alone. Calls come from the calling thread and from
    /// several thread-pool threads at once, so the function must be thread-safe.
    using Progress = std::function<void(int percent, const QString& detail)>;

    /// Parallel code-phase search: for every Doppler bin the carrier-wiped signal
    /// is circularly correlated with each PRN replica using FFTs. Progress is
    /// shared between the systems in proportion to the work their search takes.
    ///
    /// Searches GPS, then Galileo, then GLONASS, as ReceiverSettings::constellations selects. A Galileo search after
    /// GPS centres its Doppler grid on the mean Doppler of the GPS satellites found (the receiver clock offset), or on
    /// ReceiverSettings::acqDopplerHint, and narrows it to at most +/-5 kHz.
    /// @param src Sample source; the search reads its samples from ReceiverSettings::acqStartMs onward (with the
    ///        default settings 46 ms for GPS, 88 ms for Galileo, 40 ms for GLONASS).
    /// @param s Search settings: systems, sampling and IF frequency, band and bin width, non-coherent counts,
    ///        threshold, PRN and SVID lists, Doppler hint.
    /// @param cancel Optional flag, polled before each Doppler bin (GPS) or satellite (Galileo, GLONASS). Once set, the
    ///        GPS and Galileo searches return with error "Cancelled"; the GLONASS search returns its unfinished results
    ///        (unsearched channels with prn 0) without an error. May be null.
    /// @param progress Optional progress callback (see Progress); may be empty.
    /// @return The results; AcquisitionOutput::error is set if there was not enough data or the search was cancelled.
    /// @note Blocks the calling thread and spreads the work over Qt's global thread pool (QtConcurrent::blockingMap)
    ///       by Doppler bin, satellite or block. In live mode on Windows the pool's threads keep off the processor
    ///       that CoreReservation leaves to the GUI.
    static AcquisitionOutput run(const SignalSource& src, const ReceiverSettings& s,
                                 const std::atomic<bool>* cancel,
                                 const Progress& progress);
};

} // namespace gnss
