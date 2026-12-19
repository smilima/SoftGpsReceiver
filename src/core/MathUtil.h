/// @file MathUtil.h
/// @brief Small linear-algebra helpers: a 3-vector, a dense matrix with inversion, and GPS week wrapping.
///
/// Vec3 carries ECEF positions (m) and velocities (m/s) through Ephemeris, Geodesy and Pvt. Matrix is the dense
/// row-major matrix of the weighted least-squares position solution (Pvt.cpp): it holds the normal equations, and
/// their inverse gives both the correction and the covariance from which the DOP values come. wrapHalfWeek() handles
/// the week crossover in the ephemeris and clock time differences (Ephemeris.cpp), and wrapHalfDay() the day crossover
/// of GLONASS times.
///
/// Header only. Every function is inline and touches only its own operands, so all of them are safe on any thread.

#pragma once

#include <cmath>
#include <vector>
#include <algorithm>

namespace gnss {

/// Three-component vector of doubles with the arithmetic the geometry code needs.
///
/// Used mostly for ECEF positions (m) and velocities (m/s), and for ENU differences. A plain value type.
struct Vec3
{
    /// @var x
    /// First component (ECEF X for positions, in metres; east in ENU).
    /// @var y
    /// Second component (ECEF Y; north in ENU).
    /// @var z
    /// Third component (ECEF Z; up in ENU).
    double x = 0, y = 0, z = 0;
    /// Creates the zero vector.
    Vec3() = default;
    /// Creates the vector (a, b, c).
    /// @param a x component.
    /// @param b y component.
    /// @param c z component.
    Vec3(double a, double b, double c) : x(a), y(b), z(c) {}
    /// Returns the component-wise sum.
    /// @param o Vector to add.
    /// @return This vector plus o.
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    /// Returns the component-wise difference.
    /// @param o Vector to subtract.
    /// @return This vector minus o.
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    /// Returns the vector scaled by s.
    /// @param s Scale factor.
    /// @return This vector times s.
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    /// Returns the vector divided by s (no check for zero).
    /// @param s Divisor.
    /// @return This vector divided by s.
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    /// Adds o to this vector and returns it.
    /// @param o Vector to add.
    /// @return This vector, after the addition.
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    /// Returns the dot product with o.
    /// @param o Other vector.
    /// @return x o.x + y o.y + z o.z.
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    /// Returns the Euclidean length.
    /// @return sqrt(x^2 + y^2 + z^2), in the vector's units.
    double norm() const { return std::sqrt(x * x + y * y + z * z); }
    /// Returns component i: x for 0, y for 1, z for any other index.
    /// @param i Component index, 0..2.
    /// @return The component.
    double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};

/// Small dense row-major matrix, sufficient for least-squares navigation.
///
/// Sized at construction and never resized. Indices are not checked: callers keep them within rows() x cols().
/// Pvt.cpp builds the normal-equation matrix of the position solution in one and inverts it.
class Matrix
{
public:
    /// Creates an r x c matrix with every element set to v.
    /// @param r Number of rows (0 or more).
    /// @param c Number of columns (0 or more).
    /// @param v Initial value of every element.
    Matrix(int r = 0, int c = 0, double v = 0.0) : rows_(r), cols_(c), d_(size_t(r) * c, v) {}
    /// Returns the number of rows.
    int rows() const { return rows_; }
    /// Returns the number of columns.
    int cols() const { return cols_; }
    /// Returns a reference to element (i, j): row i, column j, both counted from 0.
    /// @param i Row, 0..rows() - 1 (not checked).
    /// @param j Column, 0..cols() - 1 (not checked).
    /// @return Writable reference into the matrix.
    double& operator()(int i, int j) { return d_[size_t(i) * cols_ + j]; }
    /// Returns element (i, j): row i, column j, both counted from 0.
    /// @param i Row, 0..rows() - 1 (not checked).
    /// @param j Column, 0..cols() - 1 (not checked).
    /// @return The element's value.
    double operator()(int i, int j) const { return d_[size_t(i) * cols_ + j]; }

    /// Returns the transpose, a cols() x rows() matrix.
    /// @return The transposed copy.
    Matrix transposed() const
    {
        Matrix t(cols_, rows_);
        for (int i = 0; i < rows_; ++i)
            for (int j = 0; j < cols_; ++j)
                t(j, i) = (*this)(i, j);
        return t;
    }

    /// Returns the matrix product this x b.
    /// @param b Right-hand factor; b.rows() must equal cols() (not checked).
    /// @return A rows() x b.cols() matrix.
    Matrix operator*(const Matrix& b) const
    {
        Matrix r(rows_, b.cols_);
        // i-k-j order walks b and r along rows; zero elements of this matrix are skipped
        for (int i = 0; i < rows_; ++i)
            for (int k = 0; k < cols_; ++k) {
                const double a = (*this)(i, k);
                if (a == 0.0) continue;
                for (int j = 0; j < b.cols_; ++j)
                    r(i, j) += a * b(k, j);
            }
        return r;
    }

    /// Inverts the matrix by Gauss-Jordan elimination with partial pivoting. Returns false if singular.
    /// @param out Receives the inverse on success; left unchanged on failure. Must not be null.
    /// @return False if the matrix is not square or a pivot is zero (below 1e-300 in magnitude), true otherwise.
    bool inverse(Matrix* out) const
    {
        if (rows_ != cols_) return false;
        const int n = rows_;
        // Reduce a copy of this matrix to the identity while applying the same row operations to inv, which
        // starts as the identity and so ends as the inverse
        Matrix a(*this);
        Matrix inv(n, n);
        for (int i = 0; i < n; ++i) inv(i, i) = 1.0;
        for (int c = 0; c < n; ++c) {
            // Partial pivoting: bring the row with the largest magnitude in column c up to row c
            int p = c;
            for (int r = c + 1; r < n; ++r)
                if (std::fabs(a(r, c)) > std::fabs(a(p, c))) p = r;
            if (std::fabs(a(p, c)) < 1e-300) return false;
            if (p != c)
                for (int j = 0; j < n; ++j) { std::swap(a(p, j), a(c, j)); std::swap(inv(p, j), inv(c, j)); }
            // Scale the pivot row to a leading 1, then clear column c from every other row
            const double piv = a(c, c);
            for (int j = 0; j < n; ++j) { a(c, j) /= piv; inv(c, j) /= piv; }
            for (int r = 0; r < n; ++r) {
                if (r == c) continue;
                const double f = a(r, c);
                if (f == 0.0) continue;
                for (int j = 0; j < n; ++j) { a(r, j) -= f * a(c, j); inv(r, j) -= f * inv(c, j); }
            }
        }
        *out = inv;
        return true;
    }

private:
    /// @var rows_
    /// Number of rows.
    /// @var cols_
    /// Number of columns.
    int rows_, cols_;
    std::vector<double> d_;         ///< rows_ x cols_ elements, row-major: element (i, j) is d_[i * cols_ + j]
};

/// Wraps a time difference into -302400..+302400 s (half a GPS week), as IS-GPS-200 requires for tk and the clock
/// correction's t - toc, to account for the beginning or end of week crossover.
/// @param dt Time difference (s), within one week of the truth.
/// @return dt with one week (604800 s) added or subtracted if it lay beyond half a week.
inline double wrapHalfWeek(double dt)
{
    if (dt > 302400.0) dt -= 604800.0;
    else if (dt < -302400.0) dt += 604800.0;
    return dt;
}

/// Wraps a time difference into -43200..+43200 s (half a day), for GLONASS times, which count seconds of the day:
/// near midnight a time just after it and a reference t_b just before it lie a few minutes apart, not a day.
/// @param dt Time difference (s), within one day of the truth.
/// @return dt with one day (86400 s) added or subtracted if it lay beyond half a day.
inline double wrapHalfDay(double dt)
{
    if (dt > 43200.0) dt -= 86400.0;
    else if (dt < -43200.0) dt += 86400.0;
    return dt;
}

} // namespace gnss
