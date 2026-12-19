/// @file BandSplitter.cpp
/// @brief Implements BandSplitter: a rotator mixer, a windowed-sinc FIR low-pass and decimation in one pass.
///
/// The filter is evaluated only at the samples that are kept, so its cost is taps x 2 multiply-adds per output
/// sample rather than per input sample.

#include "BandSplitter.h"
#include "Constants.h"

#include <algorithm>
#include <cmath>

namespace gnss {

BandSplitter::BandSplitter(double inputRate, int decimation, double offsetHz, double cutoffHz, int taps)
    : decimation_(decimation), step_(-offsetHz / inputRate), taps_(size_t(taps))
{
    // step_ is negative: mixing by exp(-j 2 pi offset t) brings the band at +offsetHz down to 0 Hz.
    // fc is the cutoff in cycles per input sample; mid is the centre of the impulse response.
    const double fc = cutoffHz / inputRate, mid = (taps - 1) / 2.0;
    double sum = 0;
    for (int i = 0; i < taps; ++i) {                         // windowed sinc
        // Ideal low-pass impulse response sin(2 pi fc t) / (pi t), with its limit 2 fc at t = 0
        const double t = i - mid;
        const double sinc = t == 0 ? 2 * fc : std::sin(kTwoPi * fc * t) / (kPi * t);
        const double hamming = 0.54 - 0.46 * std::cos(kTwoPi * i / (taps - 1));
        taps_[size_t(i)] = float(sinc * hamming);
        sum += sinc * hamming;
    }
    // Unity gain at 0 Hz, so the band keeps its level
    for (float& t : taps_) t = float(t / sum);
    histI_.assign(size_t(taps), 0.0f);
    histQ_.assign(size_t(taps), 0.0f);
}

int BandSplitter::process(const float* iq, int n, float scale, int16_t* out)
{
    // Work buffers: the L mixed samples kept from the previous block, followed by the n new ones
    const int L = int(taps_.size());
    std::vector<float> I(size_t(L + n)), Q(size_t(L + n));
    std::copy(histI_.begin(), histI_.end(), I.begin());
    std::copy(histQ_.begin(), histQ_.end(), Q.begin());

    // A rotator: far cheaper than sin and cos per sample, with the phase recomputed once per block
    // (so the rounding error of the repeated rotation cannot build up beyond one block)
    const double c0 = std::cos(kTwoPi * phase_), s0 = std::sin(kTwoPi * phase_);
    const double cd = std::cos(kTwoPi * step_), sd = std::sin(kTwoPi * step_);
    double c = c0, s = s0;
    for (int k = 0; k < n; ++k) {
        // (x + j y) (c + j s), then advance (c + j s) by the step
        const float x = iq[2 * k], y = iq[2 * k + 1];
        I[size_t(L + k)] = float(x * c - y * s);
        Q[size_t(L + k)] = float(x * s + y * c);
        const double nc = c * cd - s * sd;
        s = c * sd + s * cd;
        c = nc;
    }
    // Carry the mixer phase over to the next block, kept in [0, 1) cycles
    phase_ = phase_ + step_ * n;
    phase_ -= std::floor(phase_);

    // FIR at every decimation-th input sample, continuing the decimation phase of the previous block.
    // Output for input sample k uses the L mixed samples ending at it: buffer indices k+1 .. k+L. The taps are
    // symmetric, so taking them in forward order gives the same result as a convolution.
    int written = 0;
    const float* h = taps_.data();
    int k = phaseToNext_;
    for (; k < n; k += decimation_) {
        const float* a = I.data() + k + 1;
        const float* b = Q.data() + k + 1;
        float sumI = 0, sumQ = 0;
        for (int t = 0; t < L; ++t) {
            sumI += h[t] * a[t];
            sumQ += h[t] * b[t];
        }
        out[2 * written] = int16_t(std::clamp(sumI * scale, -32767.0f, 32767.0f));
        out[2 * written + 1] = int16_t(std::clamp(sumQ * scale, -32767.0f, 32767.0f));
        ++written;
    }
    // k overshot the block by 0..decimation-1 samples: that is where the next block starts outputting
    phaseToNext_ = k - n;
    // Keep the newest L mixed samples as the next block's history
    std::copy(I.end() - L, I.end(), histI_.begin());
    std::copy(Q.end() - L, Q.end(), histQ_.begin());
    return written;
}

} // namespace gnss
