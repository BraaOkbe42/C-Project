#include <gtest/gtest.h>

#include <random>

#include "sf/kalman_filter.hpp"
#include "sf/matrix.hpp"

using sf::KalmanFilter;
using sf::Matrix;
using sf::Vector;

TEST(Matrix, MultiplyTransposeIdentity) {
    const Matrix<2, 3> a{1, 2, 3, 4, 5, 6};
    const Matrix<3, 2> b = a.transposed();
    EXPECT_EQ(b(2, 1), 6.0);
    const Matrix<2, 2> ab = a * b;
    EXPECT_TRUE((ab == Matrix<2, 2>{14, 32, 32, 77}));
    EXPECT_EQ((Matrix<2, 2>::identity() * ab), ab);
}

TEST(Matrix, WorksAtCompileTime) {
    constexpr Matrix<2, 2> m = Matrix<2, 2>::identity() * 3.0;
    static_assert(m(0, 0) == 3.0 && m(0, 1) == 0.0);
    SUCCEED();
}

TEST(Matrix, InverseTimesOriginalIsIdentity) {
    const Matrix<3, 3> m{4, 7, 2, 3, 6, 1, 2, 5, 3};
    const Matrix<3, 3> product = m * sf::inverse(m);
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            EXPECT_NEAR(product(r, c), r == c ? 1.0 : 0.0, 1e-12);
        }
    }
}

TEST(Matrix, InverseNeedsPivoting) {
    const Matrix<2, 2> m{0, 1, 1, 0};  // zero on the diagonal
    EXPECT_EQ(sf::inverse(m), m);
}

TEST(Matrix, SingularMatrixThrows) {
    const Matrix<2, 2> m{1, 2, 2, 4};
    EXPECT_THROW((void)sf::inverse(m), std::domain_error);
}

TEST(Matrix, WrongInitializerCountThrows) {
    EXPECT_THROW((Matrix<2, 2>{1, 2, 3}), std::invalid_argument);
}

namespace {

KalmanFilter make_filter() {
    return KalmanFilter(KalmanFilter::State{0, 0, 0, 0}, KalmanFilter::Covariance::identity() * 100.0, 0.5);
}

const Matrix<2, 4> kH{1, 0, 0, 0, 0, 1, 0, 0};

}  // namespace

TEST(KalmanFilter, PredictMovesWithVelocityAndGrowsUncertainty) {
    KalmanFilter kf(KalmanFilter::State{0, 0, 10, -2}, KalmanFilter::Covariance::identity(), 1.0);
    const double before = kf.covariance()(0, 0);
    kf.predict(0.5);
    EXPECT_DOUBLE_EQ(kf.state()[0], 5.0);
    EXPECT_DOUBLE_EQ(kf.state()[1], -1.0);
    EXPECT_GT(kf.covariance()(0, 0), before);
    EXPECT_THROW(kf.predict(-1.0), std::invalid_argument);
}

TEST(KalmanFilter, UpdateShrinksUncertaintyAndMovesTowardMeasurement) {
    KalmanFilter kf = make_filter();
    kf.update(Vector<2>{10, 5}, kH, Matrix<2, 2>::identity());
    EXPECT_GT(kf.state()[0], 9.0);  // prior was very uncertain, so trust the measurement
    EXPECT_LT(kf.covariance()(0, 0), 1.0);
}

TEST(KalmanFilter, CovarianceStaysSymmetric) {
    KalmanFilter kf = make_filter();
    std::mt19937 rng(1);
    std::normal_distribution<double> noise(0.0, 1.0);
    for (int i = 0; i < 500; ++i) {
        kf.predict(0.05);
        kf.update(Vector<2>{noise(rng), noise(rng)}, kH, Matrix<2, 2>::identity() * 0.5);
    }
    const auto& P = kf.covariance();
    for (std::size_t r = 0; r < 4; ++r) {
        EXPECT_GT(P(r, r), 0.0);
        for (std::size_t c = 0; c < 4; ++c) {
            EXPECT_NEAR(P(r, c), P(c, r), 1e-9);
        }
    }
}

// Tracks a target moving at constant velocity from noisy position-only
// measurements: the filter must recover the velocity it never measured, and
// its position error must be well below the measurement noise.
TEST(KalmanFilter, EstimatesUnmeasuredVelocity) {
    KalmanFilter kf = make_filter();
    std::mt19937 rng(5);
    constexpr double sigma = 1.0;
    std::normal_distribution<double> noise(0.0, sigma);
    const double vx = 12.0;
    const double vy = -3.0;
    const double dt = 0.05;
    double squared_error = 0.0;
    int samples = 0;
    for (int k = 1; k <= 200; ++k) {
        const double t = k * dt;
        kf.predict(dt);
        kf.update(Vector<2>{vx * t + noise(rng), vy * t + noise(rng)}, kH, Matrix<2, 2>::identity() * (sigma * sigma));
        if (k > 100) {
            const double ex = kf.state()[0] - vx * t;
            const double ey = kf.state()[1] - vy * t;
            squared_error += ex * ex + ey * ey;
            ++samples;
        }
    }
    EXPECT_NEAR(kf.state()[2], vx, 0.5);
    EXPECT_NEAR(kf.state()[3], vy, 0.5);
    EXPECT_LT(std::sqrt(squared_error / samples), sigma);  // better than one raw measurement
}

TEST(KalmanFilter, MahalanobisGrowsWithDistance) {
    KalmanFilter kf(KalmanFilter::State{0, 0, 0, 0}, KalmanFilter::Covariance::identity(), 1.0);
    const auto R = Matrix<2, 2>::identity();
    EXPECT_LT(kf.mahalanobis_squared(Vector<2>{0.5, 0}, kH, R), kf.mahalanobis_squared(Vector<2>{5, 0}, kH, R));
}
