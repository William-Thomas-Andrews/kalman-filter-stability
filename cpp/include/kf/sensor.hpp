#pragma once

#include "matrix.hpp"
#include "utils/queue.hpp"

#include <iterator>
#include <sstream>
#include <fstream>
#include <optional>
#include <charconv>
#include <iostream>
#include <cstddef>
#include <exception>


namespace kf {

template <typename TYPE, int8_t M>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
struct Measurement {
    Matrix<TYPE, M, 1> z;
    Matrix<double, M, 1> truth;
    uint32_t measurementNum;
};

template <typename TYPE, int8_t M>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
std::ostream& operator<<(std::ostream& os, const Measurement<TYPE, M>& m) {
    return os << '#' << m.measurementNum << " z=" << m.z << " truth=" << m.truth;
}

template <typename TYPE, int8_t M, int8_t N>
requires IsOneOf<TYPE, float16_t, float32_t, float64_t>
class Sensor {
    public:
        /// @brief Empty constructor
        Sensor();

        /// @brief Construct sensor with data file
        Sensor(const std::string& inputMeasurementDataFile);

        /// @brief Update measurement file with input
        void updateMeasurementDataFile(const std::string& newMeasurementDataFile);

        /** @brief Record sensor readings
        * @param numMeasurements Number of sensor readings to record
        * @throws Any reading error
        */
        void parseMeasurements();

        /// @brief Get sensor reading data (read only)
        const std::vector<Measurement<TYPE, M>>& getMeasurementData();

        using iterator       = std::vector<Measurement<TYPE, M>>::iterator;
        using const_iterator = std::vector<Measurement<TYPE, M>>::const_iterator;

        iterator begin() { return measurementData.begin(); }
        iterator end() { return measurementData.end(); }

        const_iterator begin() const { return measurementData.begin(); }
        const_iterator end() const { return measurementData.end(); }

        const_iterator cbegin() { return measurementData.cbegin(); }
        const_iterator cend() { return measurementData.cend(); }

        /** @brief Parse a string into a number
        * @param str Input string to be parsed
        * @returns The parsed number, else std::nullopt if not parseable
        */
        std::optional<TYPE>  parseNumber(const std::string& str);

    private:
        std::string measurementDataFile;
        std::vector<Measurement<TYPE, M>> measurementData;
};

} // namespace kf
