#include "kf/kalman_filter_2d.hpp"
#include "kf/io.hpp"
#include "kf/matrix.hpp"
#include "kf/precision.hpp"
#include <algorithm>
#include <cmath>
#include <expected>
#include <iostream>
#include <iterator>
#include <optional>

namespace kf {

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
KalmanFilter<TYPE>::KalmanFilter(TYPE x0, TYPE y0, TYPE vx0, TYPE vy0, TYPE sigma_a, TYPE stdevNoise, uint32_t delaySteps) : delaySteps(delaySteps) {
    TYPE dt = TYPE{0.1};

    // True initial state
    x_hat = Matrix<TYPE, N, 1>(std::vector<TYPE>{TYPE{x0}, TYPE{y0}, TYPE{vx0}, TYPE{vy0}}); // [x;y;vx;vy]

    // State transition matrix
    F = Matrix<TYPE, N, N>(std::vector<TYPE>{TYPE{1}, TYPE{0}, TYPE{dt}, TYPE{0},
                            TYPE{0}, TYPE{1}, TYPE{0}, TYPE{dt},
                            TYPE{0}, TYPE{0}, TYPE{1}, TYPE{0},
                            TYPE{0}, TYPE{0}, TYPE{0}, TYPE{1}});
    Ft = F.transpose();

    // Control input model
    G = Matrix<TYPE, N, M>(std::vector<TYPE>{TYPE{dt*dt/2}, TYPE{0},
                            TYPE{0}, TYPE{dt*dt/2},
                            TYPE{dt}, TYPE{0},
                            TYPE{0}, TYPE{dt}});
    Gt = G.transpose();

    // Covariance matrix
    P = Matrix<TYPE, N, N>(std::vector<TYPE>{TYPE{stdevNoise} * TYPE{stdevNoise}, TYPE{0}, TYPE{0}, TYPE{0},
                            TYPE{0}, TYPE{stdevNoise} * TYPE{stdevNoise}, TYPE{0}, TYPE{0},
                            TYPE{0}, TYPE{0}, TYPE{1}, TYPE{0},
                            TYPE{0}, TYPE{0}, TYPE{0}, TYPE{1}});

    // Process noise
    Q = Matrix<TYPE, N, N>(sigma_a * sigma_a * ( G * Gt));

    // Observation model
    H = Matrix<TYPE, M, N>(std::vector<TYPE>{TYPE(1), TYPE(0), TYPE{0}, TYPE{0},
                            TYPE(0), TYPE(1), TYPE{0}, TYPE{0}});
    Ht = H.transpose();

    // Measurement noise variance
    R = Matrix<TYPE, M, M>(std::vector<TYPE>{TYPE{stdevNoise} * TYPE{stdevNoise}, TYPE{0},
                            TYPE{0}, TYPE{stdevNoise} * TYPE{stdevNoise}});

    I = Matrix<TYPE, N, N>(std::vector<TYPE>{TYPE(1), TYPE(0), TYPE{0}, TYPE{0},
                            TYPE(0), TYPE(1), TYPE{0}, TYPE{0},
                            TYPE(0), TYPE(0), TYPE{1}, TYPE{0},
                            TYPE(0), TYPE(0), TYPE{0}, TYPE{1}});
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
KalmanFilter<TYPE>::KalmanFilter(const KalmanFilter& other) {
    if (this == &other) {
        return;
    }

    x_hat = other.x_hat;
    x_hat_prev = other.x_hat_prev;

    P = other.P;
    P_prev = other.P_prev;

    Q = other.Q;

    F = other.F;
    Ft = other.Ft;
    F_prev = other.F_prev;

    G = other.G;
    Gt = other.Gt;

    y_bar = other.y_bar;

    H = other.H;
    Ht = other.Ht;

    S = other.S;

    z = other.z;

    R = other.R;

    K = other.K;

    I = other.I;

    delaySteps = other.delaySteps;
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
KalmanFilter<TYPE>& KalmanFilter<TYPE>::operator=(const KalmanFilter<TYPE>& other) {
    if (this == &other) {
        return *this;
    }

    x_hat = other.x_hat;
    x_hat_prev = other.x_hat_prev;

    P = other.P;
    P_prev = other.P_prev;

    Q = other.Q;

    F = other.F;
    Ft = other.Ft;
    F_prev = other.F_prev;

    G = other.G;
    Gt = other.Gt;

    y_bar = other.y_bar;

    H = other.H;
    Ht = other.Ht;

    S = other.S;

    z = other.z;

    R = other.R;

    K = other.K;

    I = other.I;

    delaySteps = other.delaySteps;

    return *this;
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
KalmanFilter<TYPE>::KalmanFilter(KalmanFilter&& other) noexcept {
    if (this == &other) {
        return;
    }

    x_hat = other.x_hat;
    x_hat_prev = other.x_hat_prev;

    P = other.P;
    P_prev = other.P_prev;

    Q = other.Q;

    F = other.F;
    Ft = other.Ft;
    F_prev = other.F_prev;

    G = other.G;
    Gt = other.Gt;

    y_bar = other.y_bar;

    H = other.H;
    Ht = other.Ht;

    S = other.S;

    z = other.z;

    R = other.R;

    K = other.K;

    I = other.I;

    delaySteps = other.delaySteps;
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
std::vector<StepResult> KalmanFilter<TYPE>::run(Sensor<TYPE, M, N>& sensor, CovarianceUpdate form, GainMethod gainMethod) {
    const auto first = std::next(sensor.begin(), delaySteps);

    std::vector<StepResult> results;
    results.reserve(std::distance(first, sensor.end()));

    for (auto measurement = first; measurement != sensor.end(); ++measurement) {
        // Predict step
        predict();

        // Update step
        update(measurement->z, form, gainMethod);

        // Calculate error (in double, so the error itself isn't rounded to TYPE)
        StepResult result;
        result.x_err = std::abs(measurement->truth[0] - static_cast<double>(x_hat[0]));
        result.y_err = std::abs(measurement->truth[1] - static_cast<double>(x_hat[1]));
        result.l2_err = std::hypot(result.x_err, result.y_err);

        // Covariance symmetry: an exact covariance has P_ij == P_ji
        result.p_asymmetry = 0.0;
        for (int8_t i = 0; i < N; i++) {
            for (int8_t j = i + 1; j < N; j++) {
                const double diff = std::abs(static_cast<double>(P[i, j]) - static_cast<double>(P[j, i]));
                result.p_asymmetry = std::max(result.p_asymmetry, diff);
            }
        }

        results.push_back(result);
    }

    return results;
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
StepResult KalmanFilter<TYPE>::runSingleStep(Measurement<TYPE, M>& measurement, CovarianceUpdate form, GainMethod gainMethod) {
    // Predict step
    predict();

    // Update step
    update(measurement.z, form, gainMethod);

    // Calculate error (in double, so the error itself isn't rounded to TYPE)
    StepResult result;
    result.x_err = std::abs(measurement.truth[0] - static_cast<double>(x_hat[0]));
    result.y_err = std::abs(measurement.truth[1] - static_cast<double>(x_hat[1]));
    result.l2_err = std::hypot(result.x_err, result.y_err);

    // Covariance symmetry: an exact covariance has P_ij == P_ji
    result.p_asymmetry = 0.0;
    for (int8_t i = 0; i < N; i++) {
        for (int8_t j = i + 1; j < N; j++) {
            const double diff = std::abs(static_cast<double>(P[i, j]) - static_cast<double>(P[j, i]));
            result.p_asymmetry = std::max(result.p_asymmetry, diff);
        }
    }

    return result;
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void KalmanFilter<TYPE>::predict() {
    x_hat_prev = F * x_hat;
    P_prev = F * P * Ft + Q;
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void KalmanFilter<TYPE>::update(Matrix<TYPE, M, 1>& z, CovarianceUpdate form, GainMethod gainMethod) {
    y_bar = z -  H * x_hat_prev;
    S = H * P_prev * Ht + R;
    if (gainMethod == GainMethod::Cholesky) {
        auto outChol = cholesky<TYPE, M, M>(S);
        if (!outChol) {
            K = {INFINITY}; // Propagate error to the Kalman gain, bah humbug!
        } else {
            Matrix<TYPE, M, M> L = outChol.value();
            Matrix<TYPE, M, M> Lt = L.transpose();
            
            // L Lt Kt = 1.5 H P_prev_t
            Matrix<TYPE, M, N> B = TYPE{1.5} * H * P_prev.transpose();

            // L Y = B; solve for Y
            Matrix<TYPE, M, N> Y = gaussianElimination<TYPE, M, M, M, N>(L, B);

            // Lt Kt = Y; solve for Kt
            Matrix<TYPE, M, N> Kt = gaussianElimination<TYPE, M, M, M, N>(Lt, Y);

            // K = Kt.transpose()
            K = Kt.transpose();
        }
    } else {
        K = TYPE{1.5} * P_prev * Ht * S.inverse();
    }
    x_hat = x_hat_prev + K * y_bar;

    Matrix<TYPE, N, N> IKH = I - K * H;
    if (form == CovarianceUpdate::Joseph) {
        P = IKH * P_prev * IKH.transpose() + K * R * K.transpose(); // Joseph form
    } else {
        P = IKH * P_prev; // Simple form
    }
}

// Explicit instantiations: definitions live in this .cpp, so every TYPE used
// elsewhere must be listed here.
#define KF_INSTANTIATE_KALMAN_FILTER(TYPE) template class KalmanFilter<TYPE>;
KF_FOR_EACH_FLOAT_TYPE(KF_INSTANTIATE_KALMAN_FILTER)
#undef KF_INSTANTIATE_KALMAN_FILTER

} // namespace kf
