#pragma once

#include "kf/matrix.hpp"
#include <expected>
#include <stdexcept>

namespace kf {

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
TYPE abs(const TYPE& x) {
    if (x < 0) {
        return -x;
    }
    return x;
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
TYPE sqrt(const TYPE& x) {
    if (x < TYPE{0}) {
        throw std::runtime_error("Input to square root function negative.");
    }
    if (x == TYPE{0} || x == TYPE{1}) {
        return x;
    }

    TYPE guess = x;
    TYPE epsilon = 1e-7;

    while (abs<TYPE>(guess * guess - x) > epsilon) {
        guess = 0.5 * (guess + x / guess);
    }

    return guess;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
std::expected<Matrix<TYPE, M, N>, std::string> cholesky(const Matrix<TYPE, M, N>& A) {
    static_assert(M == N && N > 0, "Error: both dimensions must be equal to eachother and greater than 0.");
    Matrix<TYPE,  M, N> L;

    if (!(A[0, 0] > TYPE{0})) {
        return std::unexpected("Error: bad element in A.");
    }
    if constexpr (std::is_same_v<TYPE, float16_t>) {
        L[0, 0] = static_cast<TYPE>(std::sqrt(static_cast<float32_t>(A[0, 0])));
    } else {
        L[0, 0] = static_cast<TYPE>(std::sqrt(A[0, 0]));
    }

    for (int32_t j = 1; j < N; j++) {
        if (L[0, 0] == 0) {
            return std::unexpected("Error: division by zero in Ai0 / L00.");
        }
        L[j, 0] = A[j, 0] / L[0, 0];
    }

    for (int32_t i = 1; i < N - 1; i++) {
        TYPE Lik{0};
        for (int32_t k = 0; k < i; k++) { // perhaps k < i - 1 like the textbook says?
            Lik += L[i, k] * L[i, k];
        }
        TYPE sum = A[i, i] - Lik;
        if (!(sum > TYPE{0})) {
            return std::unexpected("Error: bad element in A.");
        }
        if constexpr (std::is_same_v<TYPE, float16_t>) {
            L[i, i] = static_cast<TYPE>(std::sqrt(static_cast<float32_t>(sum)));
        } else {
            L[i, i] = static_cast<TYPE>(std::sqrt(sum));
        }
        for (int32_t j = i + 1; j < N; j++) {
            TYPE Ljk{0};
            for (int32_t k = 0; k < i; k++) { // perhaps k < i - 1 like the textbook says?
                Ljk += L[j, k] * L[i, k];
            }
            if (L[i, i] <= 0) {
                return std::unexpected("Division by zero in (Aji - Ljk) / Lii. Caused by Lii = " + std::to_string(static_cast<double>(L[i, i])));
            }
            L[j, i] = (A[j, i] - Ljk) / L[i, i];
        }
    }

    TYPE Lnk{0};
    for (int32_t k = 0; k < N - 1; k++) {
        Lnk += L[N - 1, k] * L[N - 1, k];
    }
    TYPE sum = A[N - 1, N - 1] - Lnk;
    if (!(sum > TYPE{0})) {
        return std::unexpected("Error: bad number for last element of L. Caused by Lnn = " + std::to_string(static_cast<double>(sum)));
    }
    if constexpr (std::is_same_v<TYPE, float16_t>) {
        L[N - 1, N - 1] = static_cast<TYPE>(std::sqrt(static_cast<float32_t>(sum)));
    } else {
        L[N - 1, N - 1] = static_cast<TYPE>(std::sqrt(sum));
    }
    
    return {L};
}

} // namespace kf
