#include "kf/matrix.hpp"
#include "kf/flop_counter.hpp"
#include "kf/precision.hpp"
#include <cstdint>
#include <stdexcept>
#include <cmath>

namespace kf {

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>::Matrix() {
    data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>::Matrix(const TYPE value) {
    data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
    std::fill_n(data.get(), numElements, value);
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>::Matrix(const std::vector<TYPE>& inputData) {
    if (inputData.size() != M*N) {
        throw std::runtime_error("Improper sized input data to matrix.");
    }
    data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
    for (size_t i = 0; i < inputData.size(); i++) {
        data[i] = inputData[i];
    }
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>::Matrix(const std::array<TYPE, M*N>& inputData) {
    if (inputData.size() != M*N) {
        throw std::runtime_error("Improper sized input data to matrix.");
    }
    data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
    for (size_t i = 0; i < inputData.size(); i++) {
        data[i] = inputData[i];
    }
}

/// @brief Special matrix constructor
template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>::Matrix(const MatrixType matrixType, const TYPE value) {
    if (matrixType == MatrixType::Identity) {
        data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
        for (uint32_t i = 0; i < M; i++) {
            for (uint32_t j = 0; j < N; j++) {
                if (i == j) {
                    data[i * N + j] = TYPE{1};
                }
            }
        }
    } else if (matrixType == MatrixType::Diagonal) {
        data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
        for (uint32_t i = 0; i < M; i++) {
            for (uint32_t j = 0; j < N; j++) {
                if (i == j) {
                    data[i * N + j] = value;
                }
            }
        }
    } else if (matrixType == MatrixType::LowerTriangular) {
        data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
        for (uint32_t i = 0; i < M; i++) {
            for (uint32_t j = 0; j < N; j++) {
                if (i > j) {
                    data[i * N + j] = value;
                }
            }
        }
    } else if (matrixType == MatrixType::UpperTriangular) {
        data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
        for (uint32_t i = 0; i < M; i++) {
            for (uint32_t j = 0; j < N; j++) {
                if (i < j) {
                    data[i * N + j] = value;
                }
            }
        }
    } else {
        throw std::invalid_argument("Error: matrix type not available.");
    }
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>::Matrix(const Matrix<TYPE, M, N>& other) {
    static_assert(other.numElements == numElements, "Invalid number of elements for matrix copy constructor");
    if (this == &other) {
        return;
    }
    data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
    for (uint32_t i = 0; i < other.size(); i++) {
        data[i] = other[i];
    }
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>& Matrix<TYPE, M, N>::operator=(const Matrix<TYPE, M, N>& other) {
    static_assert(other.numElements == numElements, "Invalid number of elements for matrix copy assignemnt.");
    if (this == &other) {
        return *this;
    }
    data = std::make_unique<TYPE[]>(numElements); // all elements initialized to zero
    for (uint32_t i = 0; i < other.size(); i++) {
        data[i] = other[i];
    }
    return *this;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>::Matrix(Matrix<TYPE, M, N>&& other) noexcept : data(std::move(other.data)) {}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N>& Matrix<TYPE, M, N>::operator=(Matrix<TYPE, M, N>&& other) noexcept {
    static_assert(other.numElements == numElements, "Invalid number of elements for matrix move assignment.");
    if (this == &other) {
        return *this;
    }
    this->data = std::move(other.data);
    return *this;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
TYPE Matrix<TYPE, M, N>::get(int8_t i, int8_t j) {
    return data[i * N + j];
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, N, M> Matrix<TYPE, M, N>::transpose() {
    Matrix<TYPE, N, M> result{};
    for (int8_t i = 0; i < M; i++) {
        for (int8_t j = 0; j < N; j++) {
            result[j, i] = (*this)[i, j];
        }
    }
    return result;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> Matrix<TYPE, M, N>::inverse() requires (M == N){
    // Let A <- *this (copy)
    Matrix<TYPE, M, N> A = *this;

    // Set up identity that will become the resultant inverse
    Matrix<TYPE, M, N> Ainv(MatrixType::Identity);

    constexpr double eps = 1e-16;
    
    // Row reduction to echelon form
    for (int8_t R1 = 0; R1 < M; R1++) {
        // Find pivot != zero if not there already
        if (std::abs(static_cast<double>(A[R1, R1])) < eps) {
            bool success = false;
            for (int8_t i = R1 + 1; i < M; i++) {
                if (A[i, R1] != TYPE{0}) {
                    A.swap_rows(R1, i);
                    Ainv.swap_rows(R1, i);
                    success = true;
                    break;
                }
            }
            if (!success) {
                throw std::invalid_argument("Error: matrix singular.");
            }
        }
        // Get divisor
        TYPE divisor = A[R1, R1];

        // If divisor equals one
        if (std::abs(static_cast<double>(divisor) - 1.0) >= eps) {
            A.divide_row(R1, divisor);
            Ainv.divide_row(R1, divisor);
            flopCount += 2*N;
        }

        for (int8_t R2 = R1 + 1; R2 < M; R2++) {
            if (std::abs(static_cast<double>(A[R2, R1])) >= eps) {
                // Get necessary coefficient for R1
                TYPE coef = -A[R2, R1];

                // Add (coef * R1) + R2 -> R2
                A.add_row_to(R1, R2, coef);
                Ainv.add_row_to(R1, R2, coef);
                flopCount += 4*N;
            }
        }
    }

    // Eliminate non-diagonal elements
    for (int8_t R1 = M - 1; R1 >= 0; R1--) {
        // Check if pivot is zero
        if (std::abs(static_cast<double>(A[R1, R1])) < eps) {
            throw std::invalid_argument("Error: matrix singular.");
        }
        for (int8_t R2 = R1 - 1; R2 >= 0; R2--) {
            // Get coefficient for
            TYPE coef = -A[R2, R1];
 
            // Add (coef * R1) + R2 -> R2
            A.add_row_to(R1, R2, coef);
            Ainv.add_row_to(R1, R2, coef);
            flopCount += 4*N;
        }
    }

    return Ainv;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> Matrix<TYPE, M, N>::diag() {
    Matrix<TYPE, M, N> result = *this;
    for (int8_t i = 0; i < M; i++) {
        for (int8_t j = 0; j < N; j++) {
            if (i != j) {
                result[i, j] = TYPE{}; // 0.0 for floating point types, 0 for integral types
            }
        }
    }
    return result;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
uint32_t Matrix<TYPE, M, N>::size() const {
    return numElements;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
TYPE& Matrix<TYPE, M, N>::operator[](const uint32_t index) {
    return data[index];
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
const TYPE& Matrix<TYPE, M, N>::operator[](const uint32_t index) const {
    return data[index];
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
TYPE& Matrix<TYPE, M, N>::operator[](const int8_t i, const int8_t j) {
    return data[i * N + j];
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
const TYPE& Matrix<TYPE, M, N>::operator[](const int8_t i, const int8_t j) const {
    return data[i * N + j];
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void Matrix<TYPE, M, N>::divide_row(const int8_t R1, const TYPE divisor) {
    for (int8_t col = 0; col < N; col++) {
        data[R1 * N + col] /= divisor;
    }
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void Matrix<TYPE, M, N>::add_row_to(const int8_t R1, const int8_t R2, const TYPE coef) {
    for (int8_t col = 0; col < N; col++) {
        data[R2 * N + col] += coef * data[R1 * N + col];
    }
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void Matrix<TYPE, M, N>::swap_rows(const int8_t R1, const int8_t R2) {
    for (int8_t col = 0; col < N; col++) {
        std::swap(data[R1 * N + col], data[R2 * N + col]);
    }
}

template <typename TYPE, int8_t M, int8_t N, int8_t P, int8_t Q>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, P, Q> gaussianElimination(Matrix<TYPE, M, N>& A, Matrix<TYPE, P, Q>& B) requires(N==P) {
    // Create X in: AX = B
    Matrix<TYPE, P, Q> X = B;

    constexpr double eps = 1e-16;

    // Solve for X
    for (int8_t R1 = 0; R1 < M; R1++) {
        // Find pivot != zero if not there already
        if (std::abs(static_cast<double>(A[R1, R1])) < eps) {
            bool success = false;
            for (int8_t i = R1 + 1; i < M; i++) {
                if (A[i, R1] != TYPE{0}) {
                    A.swap_rows(R1, i);
                    X.swap_rows(R1, i);
                    success = true;
                    break;
                }
            }
            if (!success) {
                throw std::invalid_argument("Error: matrix singular.");
            }
        }
        // Get divisor
        TYPE divisor = A[R1, R1];

        // If divisor equals one
        if (std::abs(static_cast<double>(divisor) - 1.0) >= eps) {
            A.divide_row(R1, divisor);
            X.divide_row(R1, divisor);
            flopCount += 2*N;
        }

        for (int8_t R2 = R1 + 1; R2 < M; R2++) {
            if (std::abs(static_cast<double>(A[R2, R1])) >= eps) {
                // Get necessary coefficient for R1
                TYPE coef = -A[R2, R1];

                // Add (coef * R1) + R2 -> R2
                A.add_row_to(R1, R2, coef);
                X.add_row_to(R1, R2, coef);
                flopCount += 4*N;
            }
        }
    }

    // Eliminate non-diagonal elements
    for (int8_t R1 = M - 1; R1 >= 0; R1--) {
        // Check if pivot is zero
        if (std::abs(static_cast<double>(A[R1, R1])) < eps) {
            throw std::invalid_argument("Error: matrix singular.");
        }
        for (int8_t R2 = R1 - 1; R2 >= 0; R2--) {
            // Get coefficient for
            TYPE coef = -A[R2, R1];

            // Add (coef * R1) + R2 -> R2
            A.add_row_to(R1, R2, coef);
            X.add_row_to(R1, R2, coef);
            flopCount += 4*N;
        }
    }

    return X;
}

template <typename TYPE, int8_t M, int8_t N, int8_t P, int8_t Q>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, Q> operator*(const Matrix<TYPE, M, N>& A, const Matrix<TYPE, P, Q>& B) {
    static_assert(N == P, "Matrix inner dimensions must match.");
    flopCount += 2ull * M * Q * P; // one multiply + one add per inner-product term
    Matrix<TYPE, M, Q> result{};
    TYPE sum;
    for (int i = 0; i < M; i++) {
        for (int j = 0; j < Q; j++) {
            sum = TYPE{0};
            for (int k = 0; k < P; k++) {
                sum += A[i, k] * B[k, j];
            }
            result[i, j] = sum;
        }
    }
    return result;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> operator*(const TYPE scalar, const Matrix<TYPE, M, N>& A) {
    flopCount += M * N;
    Matrix<TYPE, M, N> result{};
    for (uint32_t i = 0; i < result.size(); i++) {
        result[i] = scalar * A[i];
    }
    return result;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> operator*(const Matrix<TYPE, M, N>& A, const TYPE scalar) {
    flopCount += M * N;
    Matrix<TYPE, M, N> result{};
    for (uint32_t i = 0; i < result.size(); i++) {
        result[i] = scalar * A[i];
    }
    return result;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> operator+(const Matrix<TYPE, M, N>& operand1, const Matrix<TYPE, M, N>& operand2) {
    // TODO: compile time dimension check
    // TODO: SIMD stuff for time comparison??
    flopCount += M * N;
    Matrix<TYPE, M, N> result{};
    for (uint32_t i = 0; i < operand1.size(); i++) {
        result[i] = operand1[i] + operand2[i];
    }
    return result;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Matrix<TYPE, M, N> operator-(const Matrix<TYPE, M, N>& operand1, const Matrix<TYPE, M, N>& operand2) {
    // TODO: compile time dimension check
    // TODO: SIMD stuff for time comparison??
    flopCount += M * N;
    Matrix<TYPE, M, N> result{};
    for (uint32_t i = 0; i < operand1.size(); i++) {
        result[i] = operand1[i] - operand2[i];
    }
    return result;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
std::ostream& operator<<(std::ostream& os, const Matrix<TYPE, M, N>& A) {
    os << '[';
    for (uint32_t i = 0; i < A.size(); i++) {
        if (i > 0) {
            os << ", ";
        }
        os << static_cast<double>(A[i]); // _Float16 has no operator<<
    }
    return os << ']';
}

float16_t absoluteValue(float16_t input) {
    if (input < 0) {
        return -input;
    } else {
        return input;
    }
}

float32_t absoluteValue(float32_t input) {
    if (input < 0) {
        return -input;
    } else {
        return input;
    }
}

float64_t absoluteValue(float64_t input) {
    if (input < 0) {
        return -input;
    } else {
        return input;
    }
}

// Explicit instantiations: definitions live in this .cpp, so every (TYPE, rows,
// cols) used elsewhere must be listed here. `template class` only covers member
// functions, so the free operators are listed alongside each shape.
#define KF_INSTANTIATE_MATRIX(TYPE, ROWS, COLS)                                                  \
    template class Matrix<TYPE, ROWS, COLS>;                                                     \
    template Matrix<TYPE, ROWS, COLS> operator+(const Matrix<TYPE, ROWS, COLS>&,                 \
                                                const Matrix<TYPE, ROWS, COLS>&);                \
    template Matrix<TYPE, ROWS, COLS> operator-(const Matrix<TYPE, ROWS, COLS>&,                 \
                                                const Matrix<TYPE, ROWS, COLS>&);                \
    template Matrix<TYPE, ROWS, COLS> operator*(const TYPE, const Matrix<TYPE, ROWS, COLS>&);    \
    template Matrix<TYPE, ROWS, COLS> operator*(const Matrix<TYPE, ROWS, COLS>&, const TYPE);    \
    template std::ostream& operator<<(std::ostream&, const Matrix<TYPE, ROWS, COLS>&);

// (ROWS x INNER) * (INNER x COLS) matrix products: one line per product shape used.
#define KF_INSTANTIATE_MATMUL(TYPE, ROWS, INNER, COLS)                                           \
    template Matrix<TYPE, ROWS, COLS> operator*(const Matrix<TYPE, ROWS, INNER>&,                \
                                                const Matrix<TYPE, INNER, COLS>&);

// (ROWS x INNER1) * (INNER2 x COLS) matrix gaussian solve: one line per shape used.
#define KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, ROWS, INNER1, INNER2, COLS)                      \
    template Matrix<TYPE, INNER2, COLS> gaussianElimination(Matrix<TYPE, ROWS, INNER1>&,           \
                                                          Matrix<TYPE, INNER2, COLS>&);

// Shapes used by the 2D Kalman filter (4 states, 2 measurements) and Sensor.
#define KF_INSTANTIATE_MATRIX_SHAPES(TYPE) \
    KF_INSTANTIATE_MATRIX(TYPE, 2, 1)      \
    KF_INSTANTIATE_MATRIX(TYPE, 2, 2)      \
    KF_INSTANTIATE_MATRIX(TYPE, 2, 4)      \
    KF_INSTANTIATE_MATRIX(TYPE, 4, 1)      \
    KF_INSTANTIATE_MATRIX(TYPE, 4, 2)      \
    KF_INSTANTIATE_MATRIX(TYPE, 4, 4)      \
    KF_INSTANTIATE_MATMUL(TYPE, 2, 4, 1)   \
    KF_INSTANTIATE_MATMUL(TYPE, 2, 4, 2)   \
    KF_INSTANTIATE_MATMUL(TYPE, 2, 4, 4)   \
    KF_INSTANTIATE_MATMUL(TYPE, 2, 2, 4)   \
    KF_INSTANTIATE_MATMUL(TYPE, 2, 2, 2)   \
    KF_INSTANTIATE_MATMUL(TYPE, 2, 2, 1)   \
    KF_INSTANTIATE_MATMUL(TYPE, 4, 2, 1)   \
    KF_INSTANTIATE_MATMUL(TYPE, 4, 2, 2)   \
    KF_INSTANTIATE_MATMUL(TYPE, 4, 2, 4)   \
    KF_INSTANTIATE_MATMUL(TYPE, 4, 4, 1)   \
    KF_INSTANTIATE_MATMUL(TYPE, 4, 4, 2)   \
    KF_INSTANTIATE_MATMUL(TYPE, 4, 4, 4)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 2, 4, 4, 1)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 2, 4, 4, 2)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 2, 4, 4, 4)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 2, 2, 2, 4)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 2, 2, 2, 2)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 2, 2, 2, 1)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 4, 2, 2, 1)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 4, 2, 2, 2)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 4, 2, 2, 4)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 4, 4, 4, 1)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 4, 4, 4, 2)   \
    KF_INSTANTIATE_MAT_GAUSSIAN_SOVLE(TYPE, 4, 4, 4, 4)

KF_FOR_EACH_FLOAT_TYPE(KF_INSTANTIATE_MATRIX_SHAPES)

#undef KF_INSTANTIATE_MATRIX_SHAPES
#undef KF_INSTANTIATE_MATMUL
#undef KF_INSTANTIATE_MATRIX

} // namespace kf
