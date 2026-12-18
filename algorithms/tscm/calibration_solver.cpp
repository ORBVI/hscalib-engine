// SPDX-License-Identifier: MPL-2.0
#include "calibration_solver.hpp"
#include "calibration_transform.hpp"
#include "camera_calibration.hpp"
#include "DetectCorner/checkerboard_detector.hpp"

#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <future>
#include <locale>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace tscm {
namespace {
constexpr std::array<const char*, 4> roles{{"front", "right", "rear", "left"}};
std::mutex solve_mutex;

void ValidateOptions(const CalibrationOptions& o) {
    if (o.dataset_path.empty() || !std::filesystem::is_directory(o.dataset_path))
        throw std::invalid_argument("dataset_directory_missing");
    if (o.target_columns < 3 || o.target_rows < 3 ||
        o.target_columns > 32 || o.target_rows > 32 ||
        o.target_columns % 2 == o.target_rows % 2)
        throw std::invalid_argument("checkerboard needs 3..32 corners per axis, one odd and one even");
    if (!std::isfinite(o.square_size_mm) || o.square_size_mm < 2 ||
        o.square_size_mm * (std::max(o.target_columns, o.target_rows) + 2) > 4096)
        throw std::invalid_argument("square_size_mm outside bounded refinement canvas");
    if (o.max_images < 0 || o.max_images > 2000)
        throw std::invalid_argument("max_images must be 0..2000");
    std::set<std::string> names;
    std::set<std::filesystem::path> directories;
    for (const auto& role : o.role_directories) {
        if (role.empty() || role == "." || role == ".." ||
            role.find_first_of("/\\") != std::string::npos || !names.insert(role).second)
            throw std::invalid_argument("role_directories must be four distinct directory names");
        auto path = o.dataset_path / "frames" / role;
        if (!std::filesystem::is_directory(path)) path = o.dataset_path / role;
        if (!std::filesystem::is_directory(path) ||
            !directories.insert(std::filesystem::canonical(path)).second)
            throw std::invalid_argument("role directories missing or alias the same directory");
    }
}

std::array<double, 16> Homogeneous(const cv::Mat& matrix) {
    std::array<double, 16> output{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) output[r * 4 + c] = matrix.at<double>(r, c);
    output[15] = 1;
    return output;
}

cv::Mat Matrix34(const std::array<double, 16>& matrix) {
    cv::Mat result(3, 4, CV_64F);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) result.at<double>(r, c) = matrix[r * 4 + c];
    return result;
}

unsigned WorkerCount() {
    const unsigned hardware = std::thread::hardware_concurrency();
    return std::max(1u, std::min(hardware == 0 ? 4u : hardware, 16u));
}

// Detection workers: each SB detection with CALIB_CB_ACCURACY holds upsampled copies of the
// image (~100 MB for 1280 x 1080), so their number bounds the peak memory.
unsigned DetectionWorkerCount() { return std::min(WorkerCount(), 8u); }

std::string Fixed(double value) {
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << value;
    return out.str();
}
}  // namespace

CalibrationResult Calibrate(const CalibrationOptions& options) {
    return Calibrate(options, {});
}

CalibrationResult Calibrate(const CalibrationOptions& options, const LogFunction& log) {
    const auto say = [&](const std::string& line) { if (log) log(line); };
    ValidateOptions(options);
    std::unique_lock<std::mutex> lock(solve_mutex, std::try_to_lock);
    if (!lock.owns_lock()) throw std::runtime_error("calibration_busy");
    std::vector<SynchronizedImageSet> images;
    std::string reason;
    if (!DiscoverSynchronizedImageSets(options, &images, &reason))
        throw std::invalid_argument(reason);
    if (images.size() > 2000) throw std::invalid_argument("at most 2000 selected image sets");

    CalibrationResult result;
    result.target_columns = options.target_columns;
    result.target_rows = options.target_rows;
    result.square_size_mm = options.square_size_mm;
    result.image_sets = static_cast<int>(images.size());

    // Corner detection over every image, in parallel. Images are decoded one at a time per
    // worker so memory stays bounded by the worker count.
    const std::size_t total = images.size() * 4;
    std::vector<CameraData> cameras(4);
    std::vector<std::vector<std::pair<int, std::vector<cv::Point2d>>>> found(4);
    std::mutex found_mutex;
    std::atomic<std::size_t> next{0};
    std::array<std::pair<int, int>, 4> sizes{};
    std::vector<std::string> errors;
    const auto worker = [&] {
        for (std::size_t job = next++; job < total; job = next++) {
            const std::size_t set = job / 4, role = job % 4;
            const auto file = images[set].paths[role].string();
            const auto image = cv::imread(file, cv::IMREAD_GRAYSCALE);
            std::unique_lock<std::mutex> guard(found_mutex);
            if (image.empty()) { errors.push_back("Unreadable calibration image: " + file); continue; }
            if (image.total() > 16u * 1024u * 1024u || image.cols < 32 || image.rows < 32) {
                errors.push_back("image dimensions outside supported limits: " + file);
                continue;
            }
            auto& size = sizes[role];
            if (size.first == 0) size = {image.cols, image.rows};
            if (size != std::make_pair(image.cols, image.rows)) {
                errors.push_back("image dimensions changed within role: " + std::string(roles[role]));
                continue;
            }
            guard.unlock();
            std::vector<cv::Point2d> corners;
            const bool detected =
                DetectCheckerboard(image, options.target_columns, options.target_rows, &corners);
            guard.lock();
            if (detected) found[role].emplace_back(static_cast<int>(set), std::move(corners));
        }
    };
    say("detecting corners in " + std::to_string(total) + " images");
    {
        std::vector<std::thread> threads;
        for (unsigned t = 0; t < DetectionWorkerCount(); ++t) threads.emplace_back(worker);
        for (auto& thread : threads) thread.join();
    }
    if (!errors.empty()) {
        std::sort(errors.begin(), errors.end());
        throw std::invalid_argument(errors.front());
    }
    for (std::size_t i = 0; i < 4; ++i) {
        std::sort(found[i].begin(), found[i].end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        cameras[i].width = sizes[i].first;
        cameras[i].height = sizes[i].second;
        result.cameras[i].width = sizes[i].first;
        result.cameras[i].height = sizes[i].second;
        for (auto& item : found[i]) cameras[i].views.push_back({item.first, std::move(item.second)});
        say(std::string("  camera_") + std::to_string(i) + " (" + roles[i] + "): detected chessboard in " +
            std::to_string(cameras[i].views.size()) + "/" + std::to_string(images.size()) + " frames");
        if (cameras[i].views.size() < 3)
            throw std::runtime_error(std::string("Insufficient checkerboard detections for ") +
                                     roles[i] + " (need at least 3)");
    }

    // Monocular calibration of each camera (equation (15)), in parallel.
    SolverOptions solver;
    solver.threads = std::max(1u, WorkerCount() / 4);
    std::vector<MonocularResult> monocular(4);
    {
        std::array<std::future<std::string>, 4> futures;
        std::array<std::vector<std::string>, 4> logs;
        for (std::size_t i = 0; i < 4; ++i) {
            futures[i] = std::async(std::launch::async, [&, i] {
                SolverOptions local = solver;
                local.log = [&, i](const std::string& line) { logs[i].push_back(line); };
                std::string why;
                if (!CalibrateMonocular(cameras[i], options.target_columns, options.target_rows,
                                        options.square_size_mm, local, &monocular[i], &why))
                    return why;
                return std::string();
            });
        }
        std::string failure;
        for (std::size_t i = 0; i < 4; ++i) {
            const auto why = futures[i].get();
            for (const auto& line : logs[i]) say(std::string("  [") + roles[i] + "] " + line);
            if (!why.empty() && failure.empty())
                failure = std::string("Monocular calibration failed for ") + roles[i] + ": " + why;
        }
        if (!failure.empty()) throw std::runtime_error(failure);
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const std::set<int> mine(monocular[i].frames.begin(), monocular[i].frames.end());
        const auto& next_frames = monocular[(i + 1) % 4].frames;
        int shared = 0;
        for (int f : next_frames) shared += mine.count(f) ? 1 : 0;
        say(std::string("  camera_") + std::to_string(i) + " (" + roles[i] + ") <-> camera_" +
            std::to_string((i + 1) % 4) + " (" + roles[(i + 1) % 4] + "): " +
            std::to_string(shared) + " common frames");
        if (shared == 0)
            throw std::runtime_error("No common checkerboard observations for " +
                std::string(roles[i]) + "-" + roles[(i + 1) % 4]);
    }

    // Joint calibration of the four cameras.
    RigResult rig;
    solver.threads = WorkerCount();
    solver.log = say;
    if (!CalibrateRig(cameras, monocular, options.target_columns, options.target_rows,
                      options.square_size_mm, solver, &rig, &reason))
        throw std::runtime_error("Joint calibration failed: " + reason);

    result.mean_reprojection_error_px = rig.mean_error_px;
    for (std::size_t i = 0; i < 4; ++i) {
        auto& dst = result.cameras[i];
        dst.intrinsics = rig.intrinsics[i];
        const cv::Matx33d R = rig.camera_rig[i].R();
        const cv::Vec3d t = rig.camera_rig[i].t();
        const auto transforms = MakeCalibrationTransforms(cv::Mat(R).clone(), cv::Mat(t).clone());
        dst.T_rig_camera = Homogeneous(transforms.T_rig_camera);
        dst.T_camera_rig = Homogeneous(transforms.T_camera_rig);
        dst.detections = static_cast<int>(rig.frames[i].size());
        dst.mean_reprojection_error_px = rig.camera_mean_error_px[i];
        say("camera_" + std::to_string(i) + " mean reprojection error: " +
            Fixed(dst.mean_reprojection_error_px));
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const std::set<int> mine(rig.frames[i].begin(), rig.frames[i].end());
        for (int f : rig.frames[(i + 1) % 4]) result.common_observations[i] += mine.count(f) ? 1 : 0;
    }
    say("average reprojection error: " + Fixed(result.mean_reprojection_error_px));
    ValidateResult(result);
    return result;
}

void ValidateResult(const CalibrationResult& result) {
    const auto valid_error = [](double error) { return std::isfinite(error) && error >= 0; };
    if (result.image_sets < 3 || result.image_sets > 2000 ||
        result.target_columns < 3 || result.target_columns > 32 ||
        result.target_rows < 3 || result.target_rows > 32 ||
        result.target_columns % 2 == result.target_rows % 2 ||
        !std::isfinite(result.square_size_mm) || result.square_size_mm < 2 ||
        result.square_size_mm * (std::max(result.target_columns, result.target_rows) + 2) > 4096 ||
        !valid_error(result.mean_reprojection_error_px))
        throw std::runtime_error("Invalid calibration result metadata");
    for (std::size_t i = 0; i < 4; ++i) {
        const auto& camera = result.cameras[i];
        if (camera.width < 32 || camera.height < 32 ||
            static_cast<double>(camera.width) * camera.height > 16u * 1024u * 1024u ||
            camera.detections < 3 ||
            camera.detections > result.image_sets || result.common_observations[i] < 1 ||
            result.common_observations[i] > std::min(camera.detections, result.cameras[(i + 1) % 4].detections) ||
            !valid_error(camera.mean_reprojection_error_px) ||
            !std::all_of(camera.intrinsics.begin(), camera.intrinsics.end(), [](double v) { return std::isfinite(v); }) ||
            camera.intrinsics[0] <= 0 || camera.intrinsics[1] <= 0)
            throw std::runtime_error("Invalid calibration camera result");
        for (const auto* transform : {&camera.T_rig_camera, &camera.T_camera_rig}) {
            if (!std::all_of(transform->begin(), transform->end(), [](double v) { return std::isfinite(v); }) ||
                (*transform)[12] != 0 || (*transform)[13] != 0 ||
                (*transform)[14] != 0 || (*transform)[15] != 1)
                throw std::runtime_error("Invalid homogeneous transform");
            const auto rotation = Matrix34(*transform)(cv::Rect(0, 0, 3, 3)).clone();
            if (cv::norm(rotation * rotation.t() - cv::Mat::eye(3, 3, CV_64F), cv::NORM_INF) > 1e-6 ||
                std::abs(cv::determinant(rotation) - 1) > 1e-6)
                throw std::runtime_error("Invalid calibration rotation");
        }
        const cv::Mat forward(4, 4, CV_64F, const_cast<double*>(camera.T_rig_camera.data()));
        const cv::Mat inverse(4, 4, CV_64F, const_cast<double*>(camera.T_camera_rig.data()));
        if (i == 0 && cv::norm(forward - cv::Mat::eye(4, 4, CV_64F), cv::NORM_INF) > 1e-6)
            throw std::runtime_error("Rig must be anchored at the front camera");
        if (cv::norm(forward * inverse - cv::Mat::eye(4, 4, CV_64F), cv::NORM_INF) > 1e-6)
            throw std::runtime_error("Inconsistent calibration transform inverse");
    }
}

std::string CalibrationYaml(const CalibrationResult& result) {
    ValidateResult(result);
    cv::FileStorage out("result.yaml", cv::FileStorage::WRITE | cv::FileStorage::MEMORY);
    out << "schema_version" << "tscm-physical-v3"
        << "transform_convention" << "T_A_B_maps_B_into_A" << "translation_unit" << "millimeter";
    out << "camera_role_order" << "[" << "front" << "right" << "rear" << "left" << "]";
    out << "target_columns" << result.target_columns << "target_rows" << result.target_rows
        << "square_size_mm" << result.square_size_mm;
    for (std::size_t i = 0; i < 4; ++i) {
        const auto& camera = result.cameras[i];
        const auto suffix = std::to_string(i);
        const cv::Mat intrinsic(1, 9, CV_64F, const_cast<double*>(camera.intrinsics.data()));
        out << ("cam" + suffix) << intrinsic;
        out << ("Twc" + suffix) << Matrix34(camera.T_rig_camera);
        out << ("T_rig_camera" + suffix) << Matrix34(camera.T_rig_camera);
        out << ("T_camera_rig" + suffix) << Matrix34(camera.T_camera_rig);
    }
    return out.releaseAndGetString();
}

std::string CalibrationReport(const CalibrationResult& r) {
    ValidateResult(r);
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\n  \"schema_version\": \"tscm-report-v1\",\n  \"opencv_version\": \"" << cv::getVersionString()
        << "\",\n  \"image_sets\": " << r.image_sets
        << ",\n  \"target\": {\"columns\": " << r.target_columns << ", \"rows\": " << r.target_rows
        << ", \"square_size_mm\": " << r.square_size_mm << "},\n  \"detections\": {";
    for (int i = 0; i < 4; ++i)
        out << (i ? ", " : "") << "\"" << roles[i] << "\": " << r.cameras[i].detections;
    out << "},\n  \"common_observations\": {";
    for (int i = 0; i < 4; ++i)
        out << (i ? ", " : "") << "\"" << roles[i] << "-" << roles[(i + 1) % 4]
            << "\": " << r.common_observations[i];
    out << "},\n  \"mean_reprojection_error_px\": " << r.mean_reprojection_error_px
        << ",\n  \"camera_mean_reprojection_error_px\": {";
    for (int i = 0; i < 4; ++i)
        out << (i ? ", " : "") << "\"" << roles[i] << "\": " << r.cameras[i].mean_reprojection_error_px;
    out << "}\n}\n";
    return out.str();
}
}  // namespace tscm
