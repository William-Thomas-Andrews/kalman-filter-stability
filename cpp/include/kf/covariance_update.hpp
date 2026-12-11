#pragma once

namespace kf {

/// @brief Which formula the Kalman update step uses to compute the new covariance P
enum class CovarianceUpdate {
    /// P = (I - KH) P_prev
    /// Cheaper, but rounding errors in K go straight into P, so P can drift
    /// away from symmetric / positive definite.
    Simple,

    /// P = (I - KH) P_prev (I - KH)^T + K R K^T
    /// Joseph form: a sum of two symmetric positive semi-definite terms, so P
    /// stays a valid covariance even when K has rounding error. Costs about
    /// twice the multiplications of the simple form.
    Joseph,
};

} // namespace kf
