#pragma once

#include <array>
#include <cstddef>
#include <utility>
#include <filesystem>
#include <string>
#include <vector>

// Camera names are directory names (frames/<name>/ or <name>/); the index of a camera is its
// position in `cameras`. Nothing about the product is assumed: the caller gives the cameras,
// which pairs of them observe the board together, and the camera that defines the rig frame.
struct CalibrationOptions {
    std::filesystem::path dataset_path;
    std::filesystem::path output_path;
    std::filesystem::path report_path;
    int target_columns = 11;
    int target_rows = 8;
    double square_size_mm = 50.0;
    int max_images = 0;
    bool headless = false;
    std::vector<std::string> cameras;
    // Pairs of camera indices that see the board in common frames. Each pair must share at
    // least one frame; together they must connect every camera to the reference. Listed order
    // is the order in which the rig is initialised (see CalibrateRig) and reported.
    std::vector<std::pair<std::size_t, std::size_t>> pairs;
    std::size_t reference = 0;
};

constexpr std::size_t kMaxCameras = 16;

struct SynchronizedImageSet {
    std::string key;
    // One image per camera, in the order of CalibrationOptions::cameras.
    std::vector<std::filesystem::path> paths;
};

bool ParseCalibrationOptions(const std::vector<std::string>& arguments,
                             CalibrationOptions* options,
                             std::string* reason = nullptr);

bool DiscoverSynchronizedImageSets(
    const CalibrationOptions& options,
    std::vector<SynchronizedImageSet>* image_sets,
    std::string* reason = nullptr);

// Names unique directory names (no '/', '\\', ',' or ':'), at most kMaxCameras; pairs distinct
// and in range; every camera connected to the reference through the pairs.
bool ValidateCameraLayout(const std::vector<std::string>& cameras,
                          const std::vector<std::pair<std::size_t, std::size_t>>& pairs,
                          std::size_t reference, std::string* reason = nullptr);

std::string CalibrationUsage();
