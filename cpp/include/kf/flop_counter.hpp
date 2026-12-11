#pragma once

#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>

namespace kf {

/// @brief Running total of floating-point operations done by Matrix arithmetic.
/// Each Matrix operation adds its exact operation count (see matrix.cpp).
/// Not thread-safe: make it std::atomic or thread_local before multithreading.
inline uint64_t flopCount = 0;

/// @brief Measures FLOPs and wall time between construction and print().
/// Usage:
///     FlopTimer timer;                         // line before
///     ... code to measure ...
///     timer.print("float64 simple", steps);    // line after
class FlopTimer {
    public:
        FlopTimer() : startFlops(flopCount), startTime(std::chrono::steady_clock::now()) {}

        /// @brief Print total FLOPs, FLOPs per step, elapsed time, and GFLOP/s since construction
        void print(const std::string& label, uint64_t steps) const {
            const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
            const uint64_t flops = flopCount - startFlops;
            std::cout << label << ": " << flops << " FLOPs ("
                      << (steps > 0 ? static_cast<double>(flops) / steps : 0.0) << " per step) in "
                      << seconds << " s = " << flops / seconds / 1e9 << " GFLOP/s\n";
        }

    private:
        uint64_t startFlops;
        std::chrono::steady_clock::time_point startTime;
};

} // namespace kf
