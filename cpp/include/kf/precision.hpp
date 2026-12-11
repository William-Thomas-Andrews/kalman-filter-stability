#pragma once

#include <concepts>
#include <type_traits>

namespace kf {

// Fixed-width floating-point types the library is built for.
//
// These alias the builtin types rather than C++23 <stdfloat>'s std::floatN_t:
//  - Apple Clang's libc++ does not ship <stdfloat>.
//  - Where it does exist (GCC 13+), std::float32_t/std::float64_t are distinct
//    types from float/double and reject implicit narrowing (e.g. `T x = 2.0;`),
//    which would break code that also has to work for double.
using float64_t = double;
using float32_t = float;
using float16_t = _Float16;  // IEEE binary16; Clang (arm64, x86-64) and GCC 12+

static_assert(sizeof(float64_t) == 8, "float64_t must be 64 bits");
static_assert(sizeof(float32_t) == 4, "float32_t must be 32 bits");
static_assert(sizeof(float16_t) == 2, "float16_t must be 16 bits");

/// @brief Short name of a supported float type, for file names and labels
template <typename TYPE>
constexpr const char* precisionName() {
    if constexpr (std::is_same_v<TYPE, float16_t>) {
        return "float16";
    } else if constexpr (std::is_same_v<TYPE, float32_t>) {
        return "float32";
    } else if constexpr (std::is_same_v<TYPE, float64_t>) {
        return "float64";
    } else {
        return "unknown";
    }
}

/// @brief  Restrict to allowed types for every TYPE usage
template <typename T, typename... AllowedTypes>
concept IsOneOf = (std::same_as<T, AllowedTypes> || ...);

} // namespace kf

// Expands X(type) once per supported floating-point type. Template classes
// whose definitions live in a .cpp use this to explicitly instantiate every
// type in one place, so adding a type here adds it to the whole library.
#define KF_FOR_EACH_FLOAT_TYPE(X) \
    X(::kf::float16_t)            \
    X(::kf::float32_t)            \
    X(::kf::float64_t)
