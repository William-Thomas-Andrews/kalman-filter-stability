#pragma once

#include <vector>
#include <fstream>
#include <iostream>
#include <string>


namespace kf {

namespace io {

void writeData(const std::vector<std::vector<double>>& data, const std::string& fileName, bool overwrite=true);

/** @brief Write a CSV file with a header row (opens directly in Excel)
* Values keep 10 significant digits; very small values use scientific notation
* (e.g. 1.86e-09) so they don't round to 0. Creates the parent folder if needed.
* @throws If the file can't be opened or a row's length doesn't match the header
*/
void writeCsv(const std::string& fileName, const std::vector<std::string>& header, const std::vector<std::vector<double>>& rows);

std::string readFile(const std::string& fileName, uint32_t index);

void deleteFile(const std::string& fileName);

} // namespace io

} // namespace kf
