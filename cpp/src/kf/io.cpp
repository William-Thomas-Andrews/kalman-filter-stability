#include "kf/io.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace kf {

namespace io {

void writeData(const std::vector<std::vector<double>>& data, const std::string& fileName, bool overwrite) {
    // Create and open fileName
    std::ofstream outFile;
    if (overwrite) { // overwrite mode
        outFile = std::ofstream(fileName);
    } else { // append mode
        outFile = std::ofstream(fileName, std::ios::app);
    }
    if (!outFile.is_open()) {
        throw std::runtime_error("Cannot create and open file: " + fileName);
    }
    for (uint32_t i = 0; i < data.size(); i++) {
        // Write measurements
        std::string measurement = "";
        for (const double var : data[i]) {
            measurement += std::to_string(var) + ",";
        }
        measurement.pop_back(); // removes last comma
        outFile << measurement << "\n";
    }
    outFile.close();
}

void writeCsv(const std::string& fileName, const std::vector<std::string>& header, const std::vector<std::vector<double>>& rows) {
    // Create the output folder (e.g. results/) if it doesn't exist yet
    const std::filesystem::path path(fileName);
    if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
    }

    std::ofstream outFile(fileName);
    if (!outFile.is_open()) {
        throw std::runtime_error("Cannot create and open file: " + fileName);
    }
    outFile << std::setprecision(10);

    for (size_t col = 0; col < header.size(); col++) {
        outFile << (col > 0 ? "," : "") << header[col];
    }
    outFile << '\n';

    for (const std::vector<double>& row : rows) {
        if (row.size() != header.size()) {
            throw std::runtime_error("CSV row has " + std::to_string(row.size()) + " values but the header has "
                                     + std::to_string(header.size()) + ": " + fileName);
        }
        for (size_t col = 0; col < row.size(); col++) {
            outFile << (col > 0 ? "," : "") << row[col];
        }
        outFile << '\n';
    }
}

std::string readFile(const std::string& fileName, uint32_t index) {
    std::ifstream inFile(fileName);
    if (!inFile.is_open()) {
        throw std::runtime_error("Error: Could not open file.");
    }

    std::string line;
    uint32_t currentLine = 1;

    while (std::getline(inFile, line)) {
        if (currentLine == index) {
            return line;
        }
        currentLine++;
    }

    inFile.close();
    
    throw std::runtime_error("Error: Index requested out of bounds");
}

void deleteFile(const std::string& fileName) {
    try {
        std::filesystem::remove(fileName);
    } catch (const std::filesystem::filesystem_error& e) {
        std::cerr << "Error deleting file: " << e.what() << std::endl;
    }
}

} // namespace io

} // namespace kf
