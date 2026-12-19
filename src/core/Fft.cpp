/// @file Fft.cpp
/// @brief Implements Fft: an iterative radix-2 Cooley-Tukey transform, and Bluestein's chirp-z algorithm on top of it
/// for lengths that are not a power of two.
///
/// Bluestein rewrites n k = (n^2 + k^2 - (k - n)^2) / 2, which turns the N-point DFT into a chirp multiplication, a
/// convolution with the chirp, and another chirp multiplication. The convolution is done circularly with radix-2
/// transforms of M >= 2N - 1 points, so that it does not wrap onto itself. The inverse transform reuses the forward
/// one through the conjugation identity IDFT(x) = conj(DFT(conj(x))) / N.

#include "Fft.h"
#include "Constants.h"

#include <algorithm>
#include <cmath>

namespace gnss {

/// Returns the smallest power of two that is >= n (1 for n <= 1).
/// @param n Lower bound.
/// @return The power of two.
static int nextPow2(int n)
{
    int m = 1;
    while (m < n) m <<= 1;
    return m;
}

Fft::Fft(int n) : n_(n)
{
    // A power of two is transformed directly; any other length through Bluestein on a power of two >= 2N-1
    pow2_ = n > 0 && (n & (n - 1)) == 0;
    m_ = pow2_ ? n : nextPow2(2 * n - 1);

    // Twiddle factors exp(-j 2 pi k / M) for the radix-2 butterflies; the inverse uses their conjugates
    tw_.resize(std::max(1, m_ / 2));
    for (int k = 0; k < m_ / 2; ++k) {
        const double a = -kTwoPi * double(k) / double(m_);
        tw_[k] = cplx(std::cos(a), std::sin(a));
    }
    // Bit-reversal permutation: rev_[i] is i with its log2(M) bits in reverse order
    rev_.resize(m_);
    int bits = 0;
    while ((1 << bits) < m_) ++bits;
    for (int i = 0; i < m_; ++i) {
        int r = 0;
        for (int b = 0; b < bits; ++b)
            if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        rev_[i] = r;
    }

    if (!pow2_) {
        // chirp w[k] = exp(+j pi k^2 / N); k^2 is reduced modulo 2N for accuracy
        // (exp(j pi k^2 / N) has period 2N in k^2, and a small argument keeps cos and sin accurate for large k)
        chirp_.resize(n);
        const long long twoN = 2LL * n;
        for (int k = 0; k < n; ++k) {
            const long long k2 = (long long)k * k % twoN;
            const double a = kPi * double(k2) / double(n);
            chirp_[k] = cplx(std::cos(a), std::sin(a));
        }
        // The convolution kernel w[k - n] for k - n in -(N-1)..N-1, laid out circularly over M points (negative
        // indices at the top), transformed once here and reused by every forward()
        chirpSpec_.assign(m_, cplx(0, 0));
        chirpSpec_[0] = chirp_[0];
        for (int k = 1; k < n; ++k) {
            chirpSpec_[k] = chirp_[k];
            chirpSpec_[m_ - k] = chirp_[k];
        }
        radix2(chirpSpec_.data(), false);
        work_.resize(m_);
    }
}

void Fft::radix2(cplx* a, bool inv) const
{
    const int m = m_;
    // Reorder the input into bit-reversed order so that the butterflies can work in place
    for (int i = 0; i < m; ++i) {
        const int j = rev_[i];
        if (i < j) std::swap(a[i], a[j]);
    }
    // log2(M) stages of butterflies on blocks of len = 2, 4, ..., M; stage twiddles are every step-th of tw_
    for (int len = 2; len <= m; len <<= 1) {
        const int half = len >> 1;
        const int step = m / len;
        for (int i = 0; i < m; i += len) {
            cplx* p = a + i;
            cplx* q = a + i + half;
            for (int k = 0; k < half; ++k) {
                cplx w = tw_[k * step];
                if (inv) w = std::conj(w);
                const cplx u = p[k];
                const cplx v = cmul(q[k], w);
                p[k] = u + v;
                q[k] = u - v;
            }
        }
    }
}

void Fft::forward(cplx* x)
{
    if (pow2_) {
        radix2(x, false);
        return;
    }
    // Bluestein: X[k] = conj(w[k]) * sum_n (x[n] conj(w[n])) w[k-n]
    // 1. Pre-multiply by the conjugate chirp and zero-pad to M points
    for (int k = 0; k < n_; ++k) work_[k] = cmul(x[k], std::conj(chirp_[k]));
    std::fill(work_.begin() + n_, work_.end(), cplx(0, 0));
    // 2. Circular convolution with the chirp: multiply the spectra, transform back (unscaled, hence the 1/M below)
    radix2(work_.data(), false);
    for (int k = 0; k < m_; ++k) work_[k] = cmul(work_[k], chirpSpec_[k]);
    radix2(work_.data(), true);
    // 3. Post-multiply by the conjugate chirp; the first N outputs are the DFT
    const double s = 1.0 / double(m_);
    for (int k = 0; k < n_; ++k) x[k] = cmul(work_[k], std::conj(chirp_[k])) * s;
}

void Fft::inverse(cplx* x)
{
    // IDFT(x) = conj(DFT(conj(x))) / N, so one forward code path serves both directions
    for (int k = 0; k < n_; ++k) x[k] = std::conj(x[k]);
    forward(x);
    const double s = 1.0 / double(n_);
    for (int k = 0; k < n_; ++k) x[k] = std::conj(x[k]) * s;
}

} // namespace gnss
