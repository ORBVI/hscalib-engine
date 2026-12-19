// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "calibration_options.hpp"
#include <array>
#include <cstddef>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace tscm {

struct CameraResult {
    int width = 0;
    int height = 0;
    // fx, fy, cx, cy, xi, lambda, alpha, b, c.
    std::array<double, 9> intrinsics{};
    // Row-major homogeneous transforms, translation in millimeters.
    std::array<double, 16> T_rig_camera{};
    std::array<double, 16> T_camera_rig{};
    int detections = 0;
    double mean_reprojection_error_px = 0;
};

struct CalibrationResult {
    int target_columns = 0;
    int target_rows = 0;
    double square_size_mm = 0;
    int image_sets = 0;
    // The caller's layout (CalibrationOptions): names in index order, covisible pairs and the
    // reference camera, whose frame is the rig frame.
    std::vector<std::string> camera_names;
    std::vector<std::pair<std::size_t, std::size_t>> pairs;
    std::size_t reference = 0;
    std::vector<CameraResult> cameras;
    std::vector<int> common_observations;  // one per pair, frames both cameras kept
    double mean_reprojection_error_px = 0;
};

// Throws invalid_argument for invalid input and runtime_error for solve failure.
// Read-only dataset input; no GUI, subprocess, persistence or device access.
// Concurrent solves are rejected instead of oversubscribing the workers.
CalibrationResult Calibrate(const CalibrationOptions& options);
// Same, reporting progress lines (detection counts, solver summaries) to `log`.
using LogFunction = std::function<void(const std::string&)>;
CalibrationResult Calibrate(const CalibrationOptions& options, const LogFunction& log);
void ValidateResult(const CalibrationResult& result);
std::string CalibrationYaml(const CalibrationResult& result);
std::string CalibrationReport(const CalibrationResult& result);

}  // namespace tscm
