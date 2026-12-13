#pragma once

#include "kf/kalman_filter_2d.hpp"
#include "kf/io.hpp"
#include <condition_variable>

namespace kf {

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
class Experiment {
    public:
        /// @brief Main constructor
        Experiment(uint32_t totalSteps=1000000);

        /// @brief Producer worker for the queue
        void producer();

        /// @brief Consumer worker for the queue
        void consumer();

        /// @brief Run both covariance update forms and export results to CSV
        /// @param maxCsvRows Only the last maxCsvRows steps are written (Excel charts
        ///        slow down past ~10k points; hard limit is 1,048,576 rows)
        void run(size_t maxCsvRows = 10000);

    private:
        Sensor<TYPE, M, N> sensor;
        utils::Queue<Measurement<TYPE, M>> measurementQueue;
        uint32_t delaySteps = 0.0;
        mutable std::mutex measurementLock;
        mutable std::mutex shutdownLock;
        bool shutdownSignal = false;
        size_t measurementIndex = 0;
        KalmanFilter<TYPE> simpleFilter;
        KalmanFilter<TYPE> josephFilter;
        KalmanFilter<TYPE> simpleFilterCholesky;
        KalmanFilter<TYPE> josephFilterCholesky;
        std::vector<StepResult> simpleResult;
        std::vector<StepResult> josephResult;
        std::vector<StepResult> simpleResultCholesky;
        std::vector<StepResult> josephResultCholesky;
};

} // namespace kf
