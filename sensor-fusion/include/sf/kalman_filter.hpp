#pragma once

#include <cstddef>

#include "sf/matrix.hpp"

namespace sf {

// Linear Kalman filter with a constant-velocity motion model.
//
// State x = [px, py, vx, vy]. Prediction moves the position by velocity * dt
// and grows the uncertainty P by process noise Q, which models unknown
// acceleration (the "white noise acceleration" model). Each update blends the
// prediction with a measurement z = H x + noise(R), weighting each by its
// uncertainty through the Kalman gain K.
class KalmanFilter {
public:
    using State = Vector<4>;
    using Covariance = Matrix<4, 4>;

    KalmanFilter(const State& initial_state, const Covariance& initial_covariance,
                 double acceleration_sigma);

    void predict(double dt);

    // Generic measurement update; M is the measurement dimension.
    template <std::size_t M>
    void update(const Vector<M>& z, const Matrix<M, 4>& H, const Matrix<M, M>& R) {
        const Vector<M> innovation = z - H * x_;
        const Matrix<M, M> S = H * P_ * H.transposed() + R;
        const Matrix<4, M> K = P_ * H.transposed() * inverse(S);
        x_ += K * innovation;
        // Joseph form: stays symmetric and positive definite despite rounding.
        const Covariance I_KH = Covariance::identity() - K * H;
        P_ = I_KH * P_ * I_KH.transposed() + K * R * K.transposed();
    }

    // Squared Mahalanobis distance of a measurement from the prediction:
    // how many "standard deviations" away it is, accounting for both the
    // track's and the sensor's uncertainty. Used to gate associations.
    template <std::size_t M>
    double mahalanobis_squared(const Vector<M>& z, const Matrix<M, 4>& H, const Matrix<M, M>& R) const {
        const Vector<M> innovation = z - H * x_;
        const Matrix<M, M> S = H * P_ * H.transposed() + R;
        return (innovation.transposed() * inverse(S) * innovation)(0, 0);
    }

    const State& state() const noexcept { return x_; }
    const Covariance& covariance() const noexcept { return P_; }

private:
    State x_;
    Covariance P_;
    double accel_variance_;
};

}  // namespace sf
