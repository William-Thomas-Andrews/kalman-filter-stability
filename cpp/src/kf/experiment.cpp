#include "kf/experiment.hpp"
#include "kf/flop_counter.hpp"
#include "kf/precision.hpp"
#include <iostream>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace kf {

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Experiment<TYPE>::Experiment(uint32_t totalSteps) {
    double dt = 0.1;
    double tau = 17.0;
    delaySteps = static_cast<uint32_t>(tau / dt);

    std::vector<std::vector<double>> data(totalSteps + delaySteps);

    double a = 0.2;
    double b = 0.1;

    // Initialize arrays with history buffer
    std::vector<double> x(totalSteps + delaySteps + 1);
    std::vector<double> y(totalSteps + delaySteps + 1);
    for (uint32_t i = 0; i <= delaySteps; i++) {
        x[i] = 0.5;
        y[i] = 0.2;
        data[i] = std::vector<double>{0.5, 0.2, 0.5, 0.2};
    }

    // Seed random engine
    std::mt19937 gen(42); // fixed seed

    // Define the distribution: (mean, stdev)
    double mean = 0.0;
    double noiseStd = 0.05;
    std::normal_distribution<double> dist(mean, noiseStd);

    // Mackey–Glass style delayed oscillators
    for (uint32_t i = delaySteps; i < totalSteps + delaySteps; i++) {
        double x_delayed = x[i - delaySteps];
        double y_delayed = y[i - delaySteps];

        double dx = (a * y_delayed) / (1.0 + std::pow(y_delayed, 10)) - b * x[i];
        double dy = (a * x_delayed) / (1.0 + std::pow(x_delayed, 10)) - b * y[i];

        double new_x = x[i] + dx * dt;
        double new_y = y[i] + dy * dt;

        x[i + 1] = new_x;
        y[i + 1] = new_y;

        data[i] = std::vector<double>({new_x + dist(gen), new_y + dist(gen), new_x, new_y}); // Two Gaussian noise measurements with their corresponding truth values
    }


    // Write data
    std::string fileNameMeasurement = "measurements.txt";
    io::writeData(data, fileNameMeasurement);

    // Initialize sensor
    sensor = {fileNameMeasurement};
}

template <typename TYPE>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void Experiment<TYPE>::run(size_t maxCsvRows) {
    // Parse measurement file, feed to sensor
    sensor.parseMeasurements();

    // Run the same measurements through both covariance update forms
    // KalmanFilter<TYPE> simpleFilter(0.5, 0.2, 0, 0, 0.03, 0.05, delaySteps);
    // KalmanFilter<TYPE> josephFilter(0.5, 0.2, 0, 0, 0.03, 0.05, delaySteps);

    // KalmanFilter<TYPE> simpleFilter(0.5, 0.2, 1000, 1000, 0.0000000596046, 0.011596046, delaySteps);
    // KalmanFilter<TYPE> josephFilter(0.5, 0.2, 1000, 1000, 0.0000000596046, 0.011596046, delaySteps);

    // Induce simple nans, but Joseph good results
    // KalmanFilter<TYPE> simpleFilter(0.5, 0.2, 0.0, 0.0, 0.0000000596046, 0.05, delaySteps);
    // KalmanFilter<TYPE> josephFilter(0.5, 0.2, 0.0, 0.0, 0.0000000596046, 0.05, delaySteps);

    KalmanFilter<TYPE> simpleFilter(0.5, 0.2, 0.0, 0.0, 0.00000008, 0.05, delaySteps);
    KalmanFilter<TYPE> josephFilter(0.5, 0.2, 0.0, 0.0, 0.00000008, 0.05, delaySteps);
    
    // Time and count FLOPs for each form (timing also includes run()'s error bookkeeping)
    FlopTimer simpleTimer;
    const std::vector<StepResult> simple = simpleFilter.run(sensor, CovarianceUpdate::Simple);
    simpleTimer.print(std::string(precisionName<TYPE>()) + " simple", simple.size());

    FlopTimer josephTimer;
    const std::vector<StepResult> joseph = josephFilter.run(sensor, CovarianceUpdate::Joseph);
    josephTimer.print(std::string(precisionName<TYPE>()) + " joseph", joseph.size());

    // Export one row per step, both forms side by side, for graphing in Excel
    const std::vector<std::string> header = {
        "step",
        "simple_x_err", "simple_y_err", "simple_l2_err", "simple_p_asymmetry",
        "joseph_x_err", "joseph_y_err", "joseph_l2_err", "joseph_p_asymmetry"};

    // Keep only the last maxCsvRows steps (long-run behaviour); step numbers stay the real ones
    const size_t firstRow = simple.size() > maxCsvRows ? simple.size() - maxCsvRows : 0;

    std::vector<std::vector<double>> rows;
    rows.reserve(simple.size() - firstRow);
    for (size_t i = firstRow; i < simple.size(); i++) {
        const StepResult& s = simple[i];
        const StepResult& j = joseph[i];
        rows.push_back({static_cast<double>(i + 1),
                        s.x_err, s.y_err, s.l2_err, s.p_asymmetry,
                        j.x_err, j.y_err, j.l2_err, j.p_asymmetry});
    }

    const std::string fileName = std::string("results/kf_errors_") + precisionName<TYPE>() + ".csv";
    io::writeCsv(fileName, header, rows);
    std::cout << "Wrote steps " << firstRow + 1 << "-" << simple.size() << " of " << simple.size()
              << " (" << rows.size() << " rows) to " << fileName << "\n";
}

// Explicit instantiations: definitions live in this .cpp, so every TYPE used
// elsewhere must be listed here.
#define KF_INSTANTIATE_EXPERIMENT(TYPE) template class Experiment<TYPE>;
KF_FOR_EACH_FLOAT_TYPE(KF_INSTANTIATE_EXPERIMENT)
#undef KF_INSTANTIATE_EXPERIMENT

} // namespace kf
