/// @file BandSplitter.h
/// @brief Digital down-converter that cuts one narrow band out of a wideband complex sample stream.
///
/// The Signal Hound SM200 input (SmInput) streams 50 MS/s around a configurable centre (1590 MHz by default, between
/// GPS L1 and GLONASS L1); a BandSplitter there moves the wanted band (L1/E1, or GLONASS L1) to zero frequency,
/// filters it to +/-4.5 MHz and decimates by 5 to 10 MS/s of int16 I/Q for the LiveRing. tests/test_glonass.cpp
/// checks its pass band and rejection.

#pragma once

#include <cstdint>
#include <vector>

namespace gnss {

/// Takes one band out of a wideband complex stream: shifts it to zero frequency, low-pass filters and decimates.
///
/// The mixer is a complex rotator, the filter a linear-phase FIR (Hamming-windowed sinc) evaluated only at the
/// output instants. State (mixer phase, filter history, decimation phase) carries over between process() calls, so a
/// stream can be fed in blocks of any size. One object per stream; not thread-safe, used by SmInput's receive thread.
class BandSplitter
{
public:
    /// Prepares the mixer and designs the filter. offsetHz is the band's centre relative to the stream's centre.
    /// cutoffHz is the one-sided filter edge.
    ///
    /// The filter is a Hamming-windowed sinc with its nominal edge (the middle of the transition band) at cutoffHz,
    /// normalised to unity gain at zero frequency.
    /// @param inputRate Sample rate of the wideband stream (Hz).
    /// @param decimation Keep one output sample in this many input samples (1 or more).
    /// @param offsetHz Centre of the wanted band relative to the stream's centre (Hz); it is shifted to 0 Hz.
    /// @param cutoffHz One-sided low-pass edge (Hz); keep it below half the output rate, inputRate / (2 decimation),
    ///        to limit aliasing.
    /// @param taps Number of FIR coefficients, 2 or more (the default 101 is odd, which puts a tap at the centre).
    BandSplitter(double inputRate, int decimation, double offsetHz, double cutoffHz, int taps = 101);

    /// Mixes, filters and decimates the next n input samples. iq holds n interleaved complex floats. Writes
    /// interleaved int16, multiplied by scale; returns the complex samples written.
    ///
    /// Outputs are clamped to +/-32767 after scaling.
    /// @param iq n complex input samples as 2n floats (I, Q, I, Q, ...).
    /// @param n Number of complex input samples.
    /// @param scale Gain applied before conversion to int16.
    /// @param out Receives the output as interleaved int16 I, Q; room for n / decimation + 1 complex samples.
    /// @return Number of complex output samples written (about n / decimation, varying by one with the phase).
    int process(const float* iq, int n, float scale, int16_t* out);

private:
    int decimation_;                    ///< Input samples per output sample
    int phaseToNext_ = 0;               ///< Index in the next block of the next input sample to output
    /// @var phase_
    /// Mixer phase at the start of the next block (cycles, 0..1).
    /// @var step_
    /// Mixer phase increment per input sample (cycles): -offsetHz / inputRate.
    double phase_ = 0, step_ = 0;       // cycles
    /// @var taps_
    /// FIR coefficients, symmetric, summing to 1.
    /// @var histI_
    /// Filter history: the last taps_.size() mixed I samples of the previous block.
    /// @var histQ_
    /// Filter history: the last taps_.size() mixed Q samples of the previous block.
    std::vector<float> taps_, histI_, histQ_;
};

} // namespace gnss
