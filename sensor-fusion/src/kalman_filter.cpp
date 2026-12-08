#include "sf/kalman_filter.hpp"

#include <stdexcept>

namespace sf {

KalmanFilter::KalmanFilter(const State& initial_state, const Covariance& initial_covariance,
                           double acceleration_sigma)
    : x_(initial_state), P_(initial_covariance), accel_variance_(acceleration_sigma * acceleration_sigma) {}

void KalmanFilter::predict(double dt) {
    if (dt < 0.0) {
        throw std::invalid_argument("KalmanFilter: negative time step");
    }
    if (dt == 0.0) {
        return;
    }
    const Covariance F{
        1, 0, dt, 0,  //
        0, 1, 0,  dt,
        0, 0, 1,  0,
        0, 0, 0,  1,
    };
    // Q for white-noise acceleration, per axis: G * G^T * sigma_a^2 with
    // G = [dt^2 / 2, dt].
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt / 2.0;
    const double dt4 = dt2 * dt2 / 4.0;
    const double q = accel_variance_;
    const Covariance Q{
        dt4 * q, 0,       dt3 * q, 0,  //
        0,       dt4 * q, 0,       dt3 * q,
        dt3 * q, 0,       dt2 * q, 0,
        0,       dt3 * q, 0,       dt2 * q,
    };
    x_ = F * x_;
    P_ = F * P_ * F.transposed() + Q;
}

}  // namespace sf
