/// @file Tracking.h
/// @brief Carrier and code tracking loops for one satellite channel.
///
/// After acquisition has found a satellite (an AcqResult with its code phase and carrier frequency), a tracking
/// channel follows the signal one code period at a time: about 1 ms for GPS L1 C/A and GLONASS L1OF, 4 ms for
/// Galileo E1. In every period it correlates the samples with early, prompt and late replicas of the spreading code,
/// steers the carrier NCO with a Costas PLL (assisted by an FLL during pull-in) and the code NCO with a normalised
/// early-minus-late envelope DLL, and estimates C/N0 and phase lock. On Galileo E1 the E1-C pilot drives the loops, a
/// fourth correlator takes the E1-B data prompt, and two more watch for a lock on a BOC(1,1) side peak.
///
/// Everything a channel computes is recorded per code period in a TrackingChannel. The navigation decoders
/// (NavMessage.h, GalileoNav.h, GlonassNav.h) read the prompt correlator outputs from it; the PVT stage (Pvt.h) reads
/// the code epoch sample indices, carrier frequencies and accumulated Doppler; the GUI plots the rest.
///
/// Main types:
/// - TrackingChannel: the per-code-period record of one channel, plus summary statistics.
/// - ChannelTracker: the loop state of one channel; ChannelTracker::step() advances it by one code period.
/// - Tracking: Tracking::trackChannel() runs a ChannelTracker over a whole recording (the batch pipeline,
///   Receiver::runTracking); Tracking::correlationShape() recomputes a bank of correlators for the Correlator
///   shape tab.
///
/// Threading: a ChannelTracker and its TrackingChannel are used by one thread at a time. The batch pipeline tracks
/// every channel on a worker thread of its own (QtConcurrent::map); the live receiver (LiveEngine::advanceChannels)
/// steps all channels in parallel on its thread pool, then copies each TrackingChannel into a snapshot once all
/// steps have returned. Different channels read the same SignalSource at the same time, which its const read
/// functions allow.
#pragma once

#include "Acquisition.h"
#include "SignalSource.h"
#include "Settings.h"

#include <QString>
#include <atomic>
#include <cstdint>
#include <vector>

namespace gnss {

/// Everything recorded by one tracking channel, one entry per code period: about 1 ms for the GPS C/A code (and the
/// GLONASS code) and 4 ms for Galileo E1. All arrays have numMs elements.
///
/// The index into the arrays is the "tracking index" used throughout the receiver (NavChannel::refMs, Subframe::startMs
/// and so on). Despite the "Ms" in several names it counts code periods, so for Galileo one index is 4 ms.
///
/// A ChannelTracker fills it (it keeps a reference to it), Tracking::trackChannel() fills it for a whole recording,
/// and in live mode LiveEngine owns one per channel, trims old entries with trimFront() and copies it into each
/// snapshot. The correlator outputs are in the units of the input samples summed over one code period.
struct TrackingChannel
{
    int channel = 0;                      ///< channel number: index among the tracked satellites (batch) or slot (live)
    int prn = 0;                          ///< satellite id: GPS PRN, Galileo 100 + SVID, GLONASS 200 + channel + 8
    bool valid = false;                   ///< true when at least one code period was tracked (set by summarise())
    QString status;                       ///< "Tracked", "Failed", "Cancelled", "No data", or "Tracking" in live mode
    qint64 startSample = 0;               ///< sample index at which tracking started (the start of a code period)
    double initCarrFreq = 0;              ///< carrier frequency from acquisition (Hz, IF plus Doppler)
    int numMs = 0;                        ///< number of entries (code periods, not ms; set by summarise())
    int periodMs = 1;                     ///< nominal code period, so 1 entry = periodMs milliseconds
    int codeLength = 1023;                ///< code length (chips): 1023 C/A, 4092 E1, 511 GLONASS

    std::vector<qint64> blockStart;       ///< first sample of the integration block
    std::vector<int> blockSize;           ///< samples integrated
    std::vector<double> codeEpochSample;  ///< (fractional) sample at which the prompt code epoch occurred
    std::vector<double> carrFreq;         ///< NCO carrier frequency used for the block (Hz)
    std::vector<double> codeFreq;         ///< NCO code frequency used for the block (chips/s)
    std::vector<double> remCarrPhase;     ///< carrier phase at block start (cycles)
    std::vector<double> remCodePhase;     ///< code phase at block start (chips)
    /// Early, prompt and late correlator outputs: in-phase IE, IP, IL and quadrature QE, QP, QL. On E1 these belong
    /// to the E1-C pilot.
    ///@{
    std::vector<float> IE, IP, IL, QE, QP, QL;
    ///@}
    /// E1-B data prompt, in-phase IB and quadrature QB (Galileo only, empty otherwise). The I/NAV symbols are read
    /// from IB.
    ///@{
    std::vector<float> IB, QB;
    ///@}
    std::vector<float> pllDisc;           ///< Costas discriminator atan(Q/I) (rad)
    std::vector<float> fllDisc;           ///< cross/dot FLL discriminator (Hz)
    std::vector<float> dllDisc;           ///< normalised early-minus-late envelope (chips)
    std::vector<float> carrNco;           ///< carrier loop filter output (Hz, relative to initial freq)
    std::vector<float> codeNco;           ///< code loop filter output (chips/s), without carrier aiding
    std::vector<float> cn0;               ///< dB-Hz (moment method); updated every 20 code periods and held between
    std::vector<float> pli;               ///< phase lock indicator cos(2*dphi), from low-pass filtered I^2 and Q^2
    std::vector<double> adr;              ///< accumulated Doppler (cycles, relative to IF) at the start of the block
    std::vector<uint8_t> lock;            ///< 1 when phase locked (pli above 0.6)

    /// Loop parameters used (for display): PLL natural frequency pllWn (rad/s) and loop filter gains
    /// pllK1 = 2 * zeta * wn and pllK2 = wn^2, and the FLL assist natural frequency fllW0 (rad/s).
    ///@{
    double pllWn = 0, pllK1 = 0, pllK2 = 0, fllW0 = 0;
    ///@}
    /// DLL natural frequency dllWn (rad/s) and loop filter gains dllK1 = 2 * zeta * wn and dllK2 = wn^2 (for display).
    ///@{
    double dllWn = 0, dllK1 = 0, dllK2 = 0;
    ///@}
    /// Statistics from summarise(): mean C/N0 (dB-Hz) and fraction of entries with phase lock (0..1), both over the
    /// entries from ReceiverSettings::bitSyncStartMs on, and finalDoppler, the carrier frequency of the last entry
    /// less ReceiverSettings::ifFreq (Hz).
    ///@{
    double meanCn0 = 0, lockFraction = 0, finalDoppler = 0;
    ///@}
    double elapsedSec = 0;                ///< processing time of Tracking::trackChannel() (s)
    int sidePeakJumps = 0;                ///< Galileo: times the code loop left a BOC side peak
    /// Times phase lock was lost and the FLL pulled the carrier in again; strictly, the times phase lock stayed lost
    /// after pull-in and the FLL assist was started again, whether or not it then found the carrier.
    int carrierPullIns = 0;

    /// Reserves room for n entries in every array (IB and QB only for Galileo), so that tracking does not reallocate.
    /// @param n expected number of code periods
    /// @note prn must already be set, as it decides whether the E1-B arrays are needed.
    void reserve(int n);
    /// Drops the oldest n entries of every array (live mode rolling window). numMs is not updated: call summarise().
    /// @param n entries to drop; clamped to the number held, nothing happens when it is 0 or less
    void trimFront(int n);
    /// Keeps the oldest n entries of every array and drops the newer ones: a channel taken back to an earlier code
    /// period (ChannelTracker::restore()) loses what it tracked after it. numMs is not updated: call summarise().
    /// @param n entries to keep; nothing happens when the arrays hold no more than that, and less than 0 counts as 0
    void truncate(int n);
    /// Sets numMs and valid from the arrays, and computes the statistics meanCn0, lockFraction and finalDoppler
    /// (the fields above). The statistics skip the pull-in transient before s.bitSyncStartMs.
    /// @param s receiver settings: bitSyncStartMs (ms) and ifFreq (Hz) are used
    void summarise(const ReceiverSettings& s);
};

/// One point of the correlation function, as computed by Tracking::correlationShape().
struct CorrShapePoint
{
    double offset;     ///< chips, positive = early (advanced replica)
    double magnitude;  ///< |I + jQ| averaged non-coherently
    double inPhase;    ///< I, sign-normalised to the prompt
    double quadrature; ///< Q, sign-normalised to the prompt like inPhase
};

/// The carrier and code loops of one channel. step() processes one code period, so the same loops serve a whole
/// recording (Tracking::trackChannel) and a live stream that only has samples up to the newest one received.
///
/// The carrier loop is a 2nd-order Costas PLL with a 1st-order FLL assist for the first ReceiverSettings::fllAssistMs
/// and again whenever phase lock stays lost; the code loop is a 2nd-order DLL on the normalised early-minus-late
/// envelope, optionally aided by the carrier (always on Galileo E1). Every step appends one entry to the
/// TrackingChannel given to the constructor.
///
/// Created by Tracking::trackChannel() (batch) or LiveEngine (live, one per channel, owned together with its
/// TrackingChannel). Not thread-safe: one thread at a time may call step().
class ChannelTracker
{
    /// Nominal chip rate chipRate_ (chips/s: 1.023e6, or 0.511e6 for GLONASS), and carrToCode_, the carrier cycles per
    /// code chip, which converts carrier Doppler into code Doppler for carrier aiding: 1540 on L1, the carrier
    /// frequency of the channel over 0.511 MHz for GLONASS.
    ///@{
    double chipRate_ = kCaChipRate, carrToCode_ = kCarrierToCode;
    ///@}

public:
    /// Everything step() carries from one code period to the next: the loops between two code periods.
    ///
    /// state() takes it and restore() puts it back, after which step() gives the very results it gave the first
    /// time, as it reads the same samples with the same loops. LiveEngine keeps one every half second of signal for
    /// each channel of a replayed recording, so that moving the replay back takes its channels back with it (see
    /// LiveEngine::seek()). The replica tables and the loop coefficients are not part of it: they never change.
    struct State
    {
        qint64 pos = 0;               ///< sample index of the next block
        long long epoch = 0;          ///< code periods processed so far
        long long fllUntil = 0;       ///< the FLL assists the PLL before this epoch
        int unlocked = 0;             ///< epochs in a row without phase lock, after pull-in
        /// Carrier NCO frequency (Hz) and code NCO frequency (chips/s)
        ///@{
        double carrFreq = 0, codeFreq = 0;
        ///@}
        /// Code phase (chips) and carrier phase (cycles) at the next block start
        ///@{
        double remCode = 0, remCarr = 0;
        ///@}
        /// Loop filter integrators: carrier (rad/s) and code (chips/s)
        ///@{
        double carrInteg = 0, codeInteg = 0;
        ///@}
        /// Accumulated Doppler (cycles) and the low-pass filtered prompt powers I^2 and Q^2 of the lock indicator
        ///@{
        double adr = 0, sI2 = 0, sQ2 = 0;
        ///@}
        /// Prompt I and Q of the previous code period, and the latest C/N0 estimate (dB-Hz)
        ///@{
        float prevI = 0, prevQ = 0, cn0 = 0;
        ///@}
        /// Galileo bump jumping counters
        ///@{
        int bumpEarly = 0, bumpLate = 0;
        ///@}
        std::vector<double> pwr;      ///< the ring of prompt powers of the C/N0 estimator
        /// TrackingChannel::sidePeakJumps and TrackingChannel::carrierPullIns, which step() counts in the record
        ///@{
        int sidePeakJumps = 0, carrierPullIns = 0;
        ///@}
    };

    /// Sets up the loops for the satellite found by acquisition and writes the channel's constant fields (prn,
    /// startSample, initCarrFreq, periodMs, codeLength and the loop parameters) into ch.
    /// @param s receiver settings: sampling frequency, IF, loop bandwidths and damping, DLL spacing, FLL assist time,
    ///          carrier aiding, C/N0 window and Doppler sign
    /// @param acq acquisition result: prn, fineFreq (initial carrier frequency, Hz) and, for Galileo, commonDoppler
    /// @param startSample sample index at which a code period begins (acquisition start plus code phase)
    /// @param complexInput true for I/Q samples, false for real samples
    /// @param ch the record to fill; it must outlive the tracker. ch.channel is left to the caller.
    ChannelTracker(const ReceiverSettings& s, const AcqResult& acq, qint64 startSample, bool complexInput,
                   TrackingChannel& ch);

    /// Appends one code period to the channel. Returns false, changing nothing, when the
    /// samples it needs lie beyond availableSamples.
    /// @param src the sample source; read from sample nextSample() on
    /// @param availableSamples number of samples that can be read (the file length, or the newest live sample)
    /// @return true if a code period was processed and appended to the channel
    bool step(const SignalSource& src, qint64 availableSamples);

    /// Returns the sample index at which the next code period (the next step()) starts.
    /// @return sample index in the source
    qint64 nextSample() const { return pos_; }
    /// Returns the number of code periods processed so far: the number of entries appended to the channel since it
    /// started, including any its owner has trimmed since.
    /// @return code periods
    long long epoch() const { return epoch_; }
    /// Returns the loops as they stand between two code periods, to go back to later with restore().
    /// @return the state after epoch() code periods
    State state() const;
    /// Takes the loops back to an earlier state and drops what the channel recorded after it, so that the next
    /// step() tracks the code period that followed that state again.
    /// @param state a state taken from this tracker with state()
    /// @param entries entries the channel keeps: state.epoch less the entries trimmed from its front since it started
    void restore(const State& state, int entries);

private:
    TrackingChannel& ch_;                 ///< the record each step appends to (owned by the caller)
    ///@{
    double fs_, ifFreq_;                  ///< sampling frequency (Hz) and the IF of this channel (Hz)
    ///@}
    bool cpx_;                            ///< true for complex (I/Q) input
    int fllAssistMs_;                     ///< FLL assist time after the start of each pull-in (ms); 0 disables it
    bool gal_ = false;                    ///< true for a Galileo E1 channel (pilot loops, E1-B data, bump jumping)
    ///@{
    int periodMs_ = 1, codeLength_ = 1023;   ///< code period (ms) and code length (chips)
    ///@}
    double tableScale_ = 1.0;             ///< replica table entries per chip: 1, or 2 for BOC(1,1)
    /// Padded replica tables (see paddedTable() in Tracking.cpp): codeP_ for the loops (C/A, GLONASS or E1-C), dataP_
    /// for the E1-B data prompt (Galileo only, empty otherwise).
    ///@{
    std::vector<float> codeP_, dataP_;
    ///@}
    /// PLL damping zp_ and natural frequency wnp_ (rad/s), FLL natural frequency w0f_ (rad/s), DLL damping zd_ and
    /// natural frequency wnd_ (rad/s).
    ///@{
    double zp_ = 0, wnp_ = 0, w0f_ = 0, zd_ = 0, wnd_ = 0;
    ///@}
    /// Early/late offset from prompt d_ (chips), sign of the IF Doppler dopSign_ (+1 or -1), and the DLL discriminator
    /// gain dllGain_ that turns the normalised envelope difference into chips.
    ///@{
    double d_ = 0, dopSign_ = 1, dllGain_ = 1;
    ///@}
    /// Carrier frequency from acquisition carrBase_ (Hz), current carrier NCO frequency carrFreq_ (Hz), current code
    /// NCO frequency codeFreq_ (chips/s), and aidRef_, the carrier frequency at which the carrier aiding term is
    /// zero (Hz: the IF, plus for E1 the Doppler common to all satellites).
    ///@{
    double carrBase_ = 0, carrFreq_ = 0, codeFreq_ = 0, aidRef_ = 0;
    ///@}
    bool aiding_ = false;                 ///< carrier aiding of the code loop on (always on for Galileo)
    ///@{
    double remCode_ = 0, remCarr_ = 0;    ///< code phase (chips) and carrier phase (cycles) at the next block start
    ///@}
    /// Loop filter integrators: carrier carrInteg_ (rad/s) and code codeInteg_ (chips/s).
    ///@{
    double carrInteg_ = 0, codeInteg_ = 0;
    ///@}
    /// Accumulated Doppler adr_ (cycles), and the low-pass filtered prompt powers sI2_ = I^2 and sQ2_ = Q^2 from which
    /// the phase lock indicator is formed.
    ///@{
    double adr_ = 0, sI2_ = 0, sQ2_ = 0;
    ///@}
    /// Prompt I and Q of the previous code period (for the FLL discriminator), and the latest C/N0 estimate (dB-Hz).
    ///@{
    float prevI_ = 0, prevQ_ = 0, cn0_ = 0;
    ///@}
    int cn0Win_ = 20;                     ///< C/N0 estimator window (code periods, at least 20)
    /// Galileo bump jumping: code periods in a row (less decays) that the very-early or very-late correlator beat
    /// the prompt.
    ///@{
    int bumpEarly_ = 0, bumpLate_ = 0;
    ///@}
    std::vector<double> pwr_;             ///< ring of the last cn0Win_ prompt powers I^2 + Q^2 (M2M4 estimator)
    qint64 pos_ = 0;                      ///< sample index of the next block
    long long epoch_ = 0;                 ///< code periods processed so far
    long long fllUntil_ = 0;              ///< the FLL assists the PLL before this epoch
    int unlocked_ = 0;                    ///< epochs in a row without phase lock, after pull-in
    ///@{
    std::vector<float> bufI_, bufQ_;      ///< sample buffers for one block (Q only for complex input)
    ///@}
};

/// Batch tracking and the correlation-shape display. Static functions only.
class Tracking
{
public:
    /// Tracks one channel over the whole recording (or ReceiverSettings::msToProcess of it), then summarises it.
    /// Called once per channel by Receiver::runTracking on a worker thread, and by tests.
    /// @param src the recording
    /// @param s receiver settings (loops, msToProcess, bitSyncStartMs for the statistics)
    /// @param acq the acquisition result of the satellite
    /// @param startSample sample index at which a code period begins (acquisition start plus code phase)
    /// @param ch the record to fill; ch.status ends as "Tracked", "Failed", "Cancelled" or "No data"
    /// @param cancel optional flag polled before every code period; when set the channel stops as "Cancelled"
    /// @param msCounter optional progress counter: ms of signal tracked are added about every 200 code periods and
    ///        at the end
    static void trackChannel(const SignalSource& src, const ReceiverSettings& s, const AcqResult& acq,
                             qint64 startSample, TrackingChannel& ch,
                             const std::atomic<bool>* cancel, std::atomic<qint64>* msCounter);

    /// Re-computes a bank of correlators around the prompt for a given ms using
    /// the NCO state stored during tracking (the "correlation triangle").
    /// The replica is the C/A code, the GLONASS code, or for Galileo the E1-C pilot as BOC(1,1).
    /// @param src the recording the channel was tracked on
    /// @param s receiver settings (sampling frequency)
    /// @param ch a valid tracked channel
    /// @param ms tracking index of the first code period to use (0..numMs-1)
    /// @param span largest offset from prompt (chips); the taps run from -span to +span
    /// @param taps number of correlators, at least 2
    /// @param avgMs number of consecutive code periods averaged (at least 1 is used)
    /// @return taps points, ordered by offset; empty when the arguments are out of range
    /// @note Runs on the GUI thread (TrackingPage); it only reads ch and src.
    static std::vector<CorrShapePoint> correlationShape(const SignalSource& src, const ReceiverSettings& s,
                                                        const TrackingChannel& ch, int ms,
                                                        double span, int taps, int avgMs);
};

} // namespace gnss
