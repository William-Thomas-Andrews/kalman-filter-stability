#pragma once

#include "kf/precision.hpp"
#include <memory>
#include <ostream>
#include <vector>

namespace kf {

/// @brief Special types of matrix
enum class MatrixType {
    Identity,
    Diagonal,
    UpperTriangular,
    LowerTriangular,
};

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
class Matrix {
    public:
        /// @brief Empty constructor
        Matrix();

        /// @brief Single value input constructor
        Matrix(const TYPE value);

        /// @brief Vector input constructor
        Matrix(const std::vector<TYPE>& inputData);

        /// @brief Standard array input constructor
        Matrix(const std::array<TYPE, M*N>& inputData);

        /// @brief Special matrix constructor
        Matrix(const MatrixType matrixType, const TYPE value=TYPE{1});

        /// @brief Copy constructor
        Matrix(const Matrix& other);

        /// @brief Copy assignment operator
        Matrix& operator=(const Matrix& other);

        /// @brief Move constructor
        Matrix(Matrix&& other) noexcept;

            /// @brief Move assignment operator
        Matrix& operator=(Matrix&& other) noexcept;

        /// @brief Access data element
        TYPE get(int8_t i, int8_t j);

        /// @brief Transpose matrix
        Matrix<TYPE, N, M> transpose();

        /// @brief Inversion operation
        Matrix<TYPE, M, N> inverse() requires (M == N);

        /// @brief Diagonal masking
        Matrix<TYPE, M, N> diag();

        /// @brief Get total number of elements
        uint32_t size() const;

        TYPE& operator[](const uint32_t index);

        const TYPE& operator[](const uint32_t index) const;

        TYPE& operator[](const int8_t i, const int8_t j);

        const TYPE& operator[](const int8_t i, const int8_t j) const;

        /// @brief Divide R1 by divisor
        void divide_row(const int8_t R1, const TYPE divisor);

        /// @brief Add (coef * R1) + R2 -> R2
        void add_row_to(const int8_t R1, const int8_t R2, const TYPE coef);

        /// @brief Swap row 1 and row 2
        void swap_rows(const int8_t R1, const int8_t R2);
    private:
        std::unique_ptr<TYPE[]> data;
        static constexpr uint32_t numElements = M*N;
};

/// @brief Matrix-matrix gaussian elimination
template <typename TYPE, int8_t M, int8_t N, int8_t P, int8_t Q>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, P, Q> gaussianElimination(Matrix<TYPE, M, N>& A, Matrix<TYPE, P, Q>& B) requires(N==P);

/// @brief Matrix-matrix multiplication
template <typename TYPE, int8_t M, int8_t N, int8_t P, int8_t Q>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, Q> operator*(const Matrix<TYPE, M, N>& A, const Matrix<TYPE, P, Q>& B);

/// @brief Scalar-matrix multiplication
template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>operator*(const TYPE scalar, const Matrix<TYPE, M, N>& A);

/// @brief Matrix-scalar multiplication
template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>operator*(const Matrix<TYPE, M, N>& A, const TYPE scalar);

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> operator+(const Matrix<TYPE, M, N>& matrix1, const Matrix<TYPE, M, N>& matrix2);

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> operator-(const Matrix<TYPE, M, N>& matrix1, const Matrix<TYPE, M, N>& matrix2);

/// @brief Print matrix elements as [a, b, ...]
template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
std::ostream& operator<<(std::ostream& os, const Matrix<TYPE, M, N>& A);

float16_t absoluteValue(float16_t input);
float32_t absoluteValue(float32_t input);
float64_t absoluteValue(float64_t input);

} // namespace kf
