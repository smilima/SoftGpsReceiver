/// @file Fft.h
/// @brief Complex FFT of any length (radix-2, or Bluestein's chirp-z for other sizes) and the complex type it uses.
///
/// Acquisition uses it for the FFT circular correlations of the code-phase search, SignalAnalysis for the power
/// spectra of the Raw signal page, and the C/A code page for the code correlations and spectrum. The natural block of
/// a recording, one millisecond of samples, is rarely a power of two (38192 samples at 38.192 MHz), hence the
/// arbitrary length.

#pragma once

#include <complex>
#include <vector>

namespace gnss {

/// Complex sample or spectrum value, double precision.
using cplx = std::complex<double>;

/// Returns the complex product a b as plain multiply-adds, without the infinity and NaN recovery that a general
/// complex multiplication may include. Used in every inner loop of the correlators and the FFT.
/// @param a First factor.
/// @param b Second factor.
/// @return a b.
inline cplx cmul(const cplx& a, const cplx& b)
{
    return {a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real()};
}

/// Arbitrary-length FFT. Power-of-two sizes use an iterative radix-2
/// Cooley-Tukey transform; other sizes (e.g. 38192 samples per millisecond)
/// use Bluestein's chirp-z algorithm on a radix-2 transform of size >= 2N-1.
/// An Fft object owns scratch memory, so use one object per thread.
///
/// The constructor precomputes the twiddle factors, the bit-reversal table and, for Bluestein, the chirp and its
/// spectrum, so build one object per transform size and reuse it for many transforms. A Bluestein transform costs
/// about two radix-2 transforms of the larger size. Transforms work in place on n_ values.
class Fft
{
public:
    /// Prepares transforms of n points.
    /// @param n Transform length, 1 or more; any length, not only a power of two.
    explicit Fft(int n);
    /// Returns the transform length N.
    int size() const { return n_; }
    /// Returns whether N is a power of two (so the radix-2 transform is used directly).
    bool isPowerOfTwo() const { return pow2_; }
    /// Returns the radix-2 size actually transformed: N for a power of two, else the power of two >= 2N-1.
    int internalSize() const { return m_; }

    /// Replaces data[0..N-1] with its forward transform X[k] = sum x[n] exp(-j 2 pi n k / N), unscaled.
    /// @param data N values, transformed in place.
    /// @note Uses the object's scratch memory when N is not a power of two: not reentrant.
    void forward(cplx* data);
    /// Replaces data[0..N-1] with its inverse transform, including the 1/N scaling, so inverse(forward(x)) = x.
    /// @param data N values, transformed in place.
    /// @note Uses the object's scratch memory when N is not a power of two: not reentrant.
    void inverse(cplx* data);
    /// Forward transform of a vector of at least N values (see forward(cplx*)).
    /// @param v Values transformed in place; only the first N are used.
    void forward(std::vector<cplx>& v) { forward(v.data()); }
    /// Inverse transform of a vector of at least N values (see inverse(cplx*)).
    /// @param v Values transformed in place; only the first N are used.
    void inverse(std::vector<cplx>& v) { inverse(v.data()); }

private:
    /// In-place iterative radix-2 transform of m_ points, unscaled: bit-reversal permutation, then butterflies.
    /// @param a m_ values.
    /// @param inverse True for the conjugate twiddles (exp(+j ...)); no 1/m_ scaling is applied either way.
    void radix2(cplx* a, bool inverse) const;

    /// @var n_
    /// Transform length N.
    /// @var m_
    /// Radix-2 length M actually transformed: N, or for Bluestein the power of two >= 2N - 1.
    int n_ = 0, m_ = 0;
    bool pow2_ = true;                   ///< N is a power of two (then M = N and no Bluestein tables exist)
    std::vector<cplx> tw_;               ///< Twiddles exp(-j 2 pi k / M) for k = 0..M/2-1
    std::vector<int> rev_;               ///< Bit-reversal permutation of 0..M-1
    /// @var chirp_
    /// Bluestein only: the chirp w[k] = exp(+j pi k^2 / N) for k < N.
    /// @var chirpSpec_
    /// Bluestein only: the radix-2 transform of the chirp laid out circularly over M points (w[k] at k and at M-k).
    /// @var work_
    /// Bluestein only: the M-point scratch buffer of forward(), the reason one Fft must not be shared by threads.
    std::vector<cplx> chirp_, chirpSpec_, work_;
};

} // namespace gnss
