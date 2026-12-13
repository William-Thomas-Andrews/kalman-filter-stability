#pragma once

#include "sensor.hpp"
#include "kf/covariance_update.hpp"
#include "cholesky.hpp"

#include <vector>

namespace kf {

// M x N filter
#define M 2
#define N 4

/// @brief Accuracy and stability results for one filter step
struct StepResult {
    double x_err;        // |truth_x - x_hat_x|
    double y_err;        // |truth_y - x_hat_y|
    double l2_err;       // sqrt(x_err^2 + y_err^2)
    double p_asymmetry;  // max |P_ij - P_ji|; 0 for a perfectly symmetric covariance
};

/// @brief If cholesky is enabled for the algorithm
enum class GainMethod  {
    Basic,
    Cholesky,
};

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
class KalmanFilter {
    public:
        /// @brief Initial condition constructor
        KalmanFilter(TYPE x0=TYPE{0}, TYPE y0=TYPE{0}, TYPE vx0=TYPE{0}, TYPE vy0=TYPE{0}, TYPE sigma_a=2.0, TYPE stdevNoise=TYPE{0.05}, uint32_t delaySteps=170);

        /// @brief Copy constructor
        KalmanFilter(const KalmanFilter& other);

        /// @brief Copy assignment operator
        KalmanFilter<TYPE>& operator=(const KalmanFilter<TYPE>& other);

        /// @brief Move constructor
        KalmanFilter(KalmanFilter&& other) noexcept;

        /// @brief Run Kalman filter on input data
        /// @param form Covariance update formula to use
        /// @returns One result per measurement after the delay/history rows
        std::vector<StepResult> run(Sensor<TYPE, M, N>& sensor, CovarianceUpdate form = CovarianceUpdate::Simple, GainMethod gainMethod = GainMethod::Basic);

        /// @brief Run single step
        StepResult runSingleStep(Measurement<TYPE, M>& measurement, CovarianceUpdate form = CovarianceUpdate::Simple, GainMethod gainMethod = GainMethod::Basic);

    private:
        /// @brief Filter predict step
        void predict();

        /// @brief Filter update step
        void update(Matrix<TYPE, M, 1>& z, CovarianceUpdate form, GainMethod gainMethod);

        // State estimate
        Matrix<TYPE, N, 1> x_hat;

        // Predicted state
        Matrix<TYPE, N, 1> x_hat_prev;

        // Covariance matrix
        Matrix<TYPE, N, N> P;

        // Predicted covariance matrix
        Matrix<TYPE, N, N> P_prev;

        // Process noise
        Matrix<TYPE, N, N> Q;

        // State transition matrix
        Matrix<TYPE, N, N> F;
        Matrix<TYPE, N, N> Ft;
        Matrix<TYPE, N, N> F_prev;

        // Control input model
        Matrix<TYPE, N, M> G;
        Matrix<TYPE, M, N> Gt;

        // Innovation
        Matrix<TYPE, M, 1> y_bar;

        // What our sensors see
        Matrix<TYPE, M, N> H;
        Matrix<TYPE, N, M> Ht;

        // Innovation variance
        Matrix<TYPE, M, M> S;

        // Measurement
        Matrix<TYPE, N, 1> z;

        // Measurement noise variance
        Matrix<TYPE, M, M> R;

        // Kalman gain
        Matrix<TYPE, N, M> K;

        // Identity matrix
        Matrix<TYPE, N, N> I;

        uint32_t delaySteps;
};

} // namespace kf
