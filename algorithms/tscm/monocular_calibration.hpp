#pragma once

#include "TS.h"
#include <functional>
#include <string>
#include <vector>

// Preview belongs to the caller (GUI only); the solver owns no global images.
using CalibrationPreview = std::function<void(const std::string&, const cv::Mat&)>;
std::vector<cv::Point3d> monocular_calib(
    std::vector<std::string> filenames, double square_size_mm, cv::Size board,
    TripleSphereCamera& camera, std::string role,
    const CalibrationPreview& preview = {});
