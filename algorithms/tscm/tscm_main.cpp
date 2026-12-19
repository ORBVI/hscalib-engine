// SPDX-License-Identifier: MPL-2.0
// TSCM_Calib command line tool. Parameters, outputs and exit codes are those of the previous
// tool: 0 success (and --help), 2 invalid arguments, 9 calibration failure or result not
// written (missing output directories are created).
#include "calibration_options.hpp"
#include "calibration_solver.hpp"

#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

constexpr int kExitInvalidArguments = 2;
constexpr int kExitCalibrationFailed = 9;

void WriteText(const std::filesystem::path& path, const std::string& text) {
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(path, std::ios::binary | std::ios::trunc);
    out << text;
    out.close();
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string> arguments(argv, argv + argc);
    CalibrationOptions options;
    std::string reason;
    if (!ParseCalibrationOptions(arguments, &options, &reason)) {
        if (reason == "help_requested") {
            std::cerr << CalibrationUsage() << std::endl;
            return 0;
        }
        std::cerr << "Invalid arguments: " << reason << '\n' << CalibrationUsage() << std::endl;
        return kExitInvalidArguments;
    }
    // --headless is accepted for compatibility; this tool never opens a window.
    tscm::CalibrationResult result;
    try {
        result = tscm::Calibrate(options, [](const std::string& line) {
            std::cout << line << std::endl;
        });
    } catch (const std::exception& error) {
        std::cerr << "Calibration failed: " << error.what() << std::endl;
        return kExitCalibrationFailed;
    }
    try {
        WriteText(options.output_path, tscm::CalibrationYaml(result));
        WriteText(options.report_path, tscm::CalibrationReport(result));
    } catch (const std::exception& error) {
        std::cerr << "Calibration failed: " << error.what() << std::endl;
        return kExitCalibrationFailed;
    }
    std::cout << "Calibration complete: " << options.output_path << std::endl;
    return 0;
}
