#pragma once

#include <array>
#include <filesystem>
#include <string>
#include <vector>

struct CalibrationOptions {
    std::filesystem::path dataset_path;
    std::filesystem::path output_path;
    std::filesystem::path report_path;
    int target_columns = 11;
    int target_rows = 8;
    double square_size_mm = 50.0;
    int max_images = 0;
    bool headless = false;
    // Directory names only, in front/right/rear/left order; no physical ID assumption.
    std::array<std::string, 4> role_directories{{"front", "right", "rear", "left"}};
};

struct SynchronizedImageSet {
    std::string key;
    // Stable logical role order: front, right, rear, left.
    std::array<std::filesystem::path, 4> paths;
};

bool ParseCalibrationOptions(const std::vector<std::string>& arguments,
                             CalibrationOptions* options,
                             std::string* reason = nullptr);

bool DiscoverSynchronizedImageSets(
    const CalibrationOptions& options,
    std::vector<SynchronizedImageSet>* image_sets,
    std::string* reason = nullptr);

std::string CalibrationUsage();
