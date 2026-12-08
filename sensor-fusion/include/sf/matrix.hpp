#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <stdexcept>
#include <utility>

namespace sf {

// Fixed-size matrix with dimensions known at compile time.
//
// Dimension mismatches (multiplying a 2x4 by a 2x4, adding a 3x3 to a 2x2)
// are compile errors rather than runtime checks, and the storage lives on the
// stack, so the Kalman filter's hot path never allocates.
template <std::size_t R, std::size_t C>
class Matrix {
public:
    static constexpr std::size_t rows = R;
    static constexpr std::size_t cols = C;

    constexpr Matrix() = default;

    // Row-major list of values: Matrix<2, 2>{1, 2, 3, 4}.
    constexpr Matrix(std::initializer_list<double> values) {
        if (values.size() != R * C) {
            throw std::invalid_argument("Matrix: wrong number of initial values");
        }
        std::size_t i = 0;
        for (double v : values) {
            data_[i++] = v;
        }
    }

    static constexpr Matrix identity()
        requires(R == C)
    {
        Matrix m;
        for (std::size_t i = 0; i < R; ++i) {
            m(i, i) = 1.0;
        }
        return m;
    }

    constexpr double& operator()(std::size_t r, std::size_t c) noexcept { return data_[r * C + c]; }
    constexpr double operator()(std::size_t r, std::size_t c) const noexcept { return data_[r * C + c]; }

    // Vectors (N x 1) can be indexed with one subscript.
    constexpr double& operator[](std::size_t i) noexcept
        requires(C == 1)
    {
        return data_[i];
    }
    constexpr double operator[](std::size_t i) const noexcept
        requires(C == 1)
    {
        return data_[i];
    }

    constexpr Matrix<C, R> transposed() const noexcept {
        Matrix<C, R> t;
        for (std::size_t r = 0; r < R; ++r) {
            for (std::size_t c = 0; c < C; ++c) {
                t(c, r) = (*this)(r, c);
            }
        }
        return t;
    }

    constexpr Matrix& operator+=(const Matrix& o) noexcept {
        for (std::size_t i = 0; i < R * C; ++i) {
            data_[i] += o.data_[i];
        }
        return *this;
    }
    constexpr Matrix& operator-=(const Matrix& o) noexcept {
        for (std::size_t i = 0; i < R * C; ++i) {
            data_[i] -= o.data_[i];
        }
        return *this;
    }
    constexpr Matrix& operator*=(double s) noexcept {
        for (double& v : data_) {
            v *= s;
        }
        return *this;
    }

    friend constexpr Matrix operator+(Matrix a, const Matrix& b) noexcept { return a += b; }
    friend constexpr Matrix operator-(Matrix a, const Matrix& b) noexcept { return a -= b; }
    friend constexpr Matrix operator*(Matrix a, double s) noexcept { return a *= s; }
    friend constexpr Matrix operator*(double s, Matrix a) noexcept { return a *= s; }

    template <std::size_t K>
    friend constexpr Matrix<R, K> operator*(const Matrix& a, const Matrix<C, K>& b) noexcept {
        Matrix<R, K> out;
        for (std::size_t r = 0; r < R; ++r) {
            for (std::size_t k = 0; k < C; ++k) {
                const double a_rk = a(r, k);
                for (std::size_t c = 0; c < K; ++c) {
                    out(r, c) += a_rk * b(k, c);
                }
            }
        }
        return out;
    }

    friend constexpr bool operator==(const Matrix&, const Matrix&) = default;

private:
    std::array<double, R * C> data_{};
};

template <std::size_t N>
using Vector = Matrix<N, 1>;

// Inverse by Gauss-Jordan elimination with partial pivoting. Throws if the
// matrix is singular (or numerically close to it).
template <std::size_t N>
constexpr Matrix<N, N> inverse(Matrix<N, N> a) {
    Matrix<N, N> inv = Matrix<N, N>::identity();
    for (std::size_t col = 0; col < N; ++col) {
        std::size_t pivot = col;
        for (std::size_t r = col + 1; r < N; ++r) {
            if (std::abs(a(r, col)) > std::abs(a(pivot, col))) {
                pivot = r;
            }
        }
        if (std::abs(a(pivot, col)) < 1e-12) {
            throw std::domain_error("Matrix: singular matrix");
        }
        if (pivot != col) {
            for (std::size_t c = 0; c < N; ++c) {
                std::swap(a(pivot, c), a(col, c));
                std::swap(inv(pivot, c), inv(col, c));
            }
        }
        const double scale = 1.0 / a(col, col);
        for (std::size_t c = 0; c < N; ++c) {
            a(col, c) *= scale;
            inv(col, c) *= scale;
        }
        for (std::size_t r = 0; r < N; ++r) {
            if (r == col) {
                continue;
            }
            const double factor = a(r, col);
            for (std::size_t c = 0; c < N; ++c) {
                a(r, c) -= factor * a(col, c);
                inv(r, c) -= factor * inv(col, c);
            }
        }
    }
    return inv;
}

}  // namespace sf
