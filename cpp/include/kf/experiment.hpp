#pragma once

#include "kf/kalman_filter_2d.hpp"
#include "kf/io.hpp"

namespace kf {

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
class Experiment {
    public:
        /// @brief Main constructor
        Experiment(uint32_t totalSteps=1000000);

        /// @brief Run both covariance update forms and export results to CSV
        /// @param maxCsvRows Only the last maxCsvRows steps are written (Excel charts
        ///        slow down past ~10k points; hard limit is 1,048,576 rows)
        void run(size_t maxCsvRows = 10000);

    private:
        Sensor<TYPE, M, N> sensor;
        uint32_t delaySteps = 0.0;
};

} // namespace kf
