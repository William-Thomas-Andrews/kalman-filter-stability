#include "kf/sensor.hpp"
#include "kf/matrix.hpp"
#include "kf/precision.hpp"
#include <stdexcept>

namespace kf {


template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Sensor<TYPE, M, N>::Sensor() = default;

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
Sensor<TYPE, M, N>::Sensor(const std::string& inputMeasurementDataFile)
    : measurementDataFile(inputMeasurementDataFile) {}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void Sensor<TYPE, M, N>::updateMeasurementDataFile(const std::string& newMeasurementDataFile) {
    measurementDataFile = newMeasurementDataFile;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
std::optional<TYPE> Sensor<TYPE, M, N>::parseNumber(const std::string& str) {
    double value;

    auto [ptr, ec] = std::from_chars(
        str.data(),
        str.data() + str.size(),
        value
    );

    if (ec != std::errc{} || ptr != str.data() + str.size())
        return std::nullopt;

    return static_cast<TYPE>(value);
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
void Sensor<TYPE, M, N>::parseMeasurements() {
    if (measurementDataFile.empty()) {
        throw std::runtime_error("No input for measurement file.");
    }
    std::ifstream file(measurementDataFile);
    std::string line;

    uint32_t measurementNumber = 0;
    while (std::getline(file, line)) {
        Matrix<double, 2*M, 1> v; // measurements and actual values for object
        std::stringstream ss(line);
        std::string cell;

        uint8_t index = 0;
        while (std::getline(ss, cell, ',')) {
            std::optional<TYPE> parsedNumber = parseNumber(cell);
            if (parsedNumber == std::nullopt) { // if string not a number
                throw std::runtime_error("String read not a number.");
            }
            if (index >= 2*M) { // If we have exceeded v's capacity
                throw std::runtime_error("Wrong number of measurement variables for v.");
            }
            v[index] = std::stod(cell);
            index++;
        }
        if (index != 2*M) { // If records a different number of measurement variables than we expect
            throw std::runtime_error("Wrong number of measurement variables for v.");
        }

        measurementNumber++;
        measurementData.push_back({
            Matrix<TYPE, M, 1>(std::vector<TYPE>{static_cast<TYPE>(v[0]), static_cast<TYPE>(v[1])}),
            Matrix<double, M, 1>(std::vector<double>{v[2], v[3]}),
            measurementNumber});
    }
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
const std::vector<Measurement<TYPE, M>>& Sensor<TYPE, M, N>::getMeasurementData() {
    return measurementData;
}

// Explicit instantiations: definitions live in this .cpp, so every TYPE used
// elsewhere must be listed here. Shape matches KalmanFilter (2 measurements, 4 states).
#define KF_INSTANTIATE_SENSOR(TYPE) template class Sensor<TYPE, 2, 4>;
KF_FOR_EACH_FLOAT_TYPE(KF_INSTANTIATE_SENSOR)
#undef KF_INSTANTIATE_SENSOR

} // namespace kf
