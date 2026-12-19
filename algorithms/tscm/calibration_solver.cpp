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
    std::string reason;
    if (!ValidateCameraLayout(o.cameras, o.pairs, o.reference, &reason)) throw std::invalid_argument(reason);
    std::set<std::filesystem::path> directories;
    for (const auto& role : o.cameras) {
        auto path = o.dataset_path / "frames" / role;
        if (!std::filesystem::is_directory(path)) path = o.dataset_path / role;
        if (!std::filesystem::is_directory(path) ||
            !directories.insert(std::filesystem::canonical(path)).second)
            throw std::invalid_argument("camera directories missing or alias the same directory");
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
    const std::size_t n = options.cameras.size();
    const auto& roles = options.cameras;

    CalibrationResult result;
    result.camera_names = options.cameras;
    result.pairs = options.pairs;
    result.reference = options.reference;
    result.cameras.resize(n);
    result.common_observations.assign(options.pairs.size(), 0);
    result.target_columns = options.target_columns;
    result.target_rows = options.target_rows;
    result.square_size_mm = options.square_size_mm;
    result.image_sets = static_cast<int>(images.size());

    // Corner detection over every image, in parallel. Images are decoded one at a time per
    // worker so memory stays bounded by the worker count.
    const std::size_t total = images.size() * n;
    std::vector<CameraData> cameras(n);
    std::vector<std::vector<std::pair<int, std::vector<cv::Point2d>>>> found(n);
    std::mutex found_mutex;
    std::atomic<std::size_t> next{0};
    std::vector<std::pair<int, int>> sizes(n);
    std::vector<std::string> errors;
    const auto worker = [&] {
        for (std::size_t job = next++; job < total; job = next++) {
            const std::size_t set = job / n, role = job % n;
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
                errors.push_back("image dimensions changed within camera: " + roles[role]);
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
    for (std::size_t i = 0; i < n; ++i) {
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
    solver.threads = std::max(1u, WorkerCount() / static_cast<unsigned>(n));
    std::vector<MonocularResult> monocular(n);
    {
        std::vector<std::future<std::string>> futures(n);
        std::vector<std::vector<std::string>> logs(n);
        for (std::size_t i = 0; i < n; ++i) {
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
        for (std::size_t i = 0; i < n; ++i) {
            const auto why = futures[i].get();
            for (const auto& line : logs[i]) say(std::string("  [") + roles[i] + "] " + line);
            if (!why.empty() && failure.empty())
                failure = std::string("Monocular calibration failed for ") + roles[i] + ": " + why;
        }
        if (!failure.empty()) throw std::runtime_error(failure);
    }
    for (const auto& [a, b] : options.pairs) {
        const std::set<int> mine(monocular[a].frames.begin(), monocular[a].frames.end());
        int shared = 0;
        for (int f : monocular[b].frames) shared += mine.count(f) ? 1 : 0;
        say(std::string("  camera_") + std::to_string(a) + " (" + roles[a] + ") <-> camera_" +
            std::to_string(b) + " (" + roles[b] + "): " + std::to_string(shared) + " common frames");
        if (shared == 0)
            throw std::runtime_error("No common checkerboard observations for " + roles[a] + "-" + roles[b]);
    }

    // Joint calibration of all cameras.
    RigResult rig;
    solver.threads = WorkerCount();
    solver.log = say;
    RigLayout layout;
    layout.reference = options.reference;
    layout.pairs = options.pairs;
    if (!CalibrateRig(cameras, monocular, options.target_columns, options.target_rows,
                      options.square_size_mm, solver, layout, &rig, &reason))
        throw std::runtime_error("Joint calibration failed: " + reason);

    result.mean_reprojection_error_px = rig.mean_error_px;
    for (std::size_t i = 0; i < n; ++i) {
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
    for (std::size_t k = 0; k < options.pairs.size(); ++k) {
        const auto [a, b] = options.pairs[k];
        const std::set<int> mine(rig.frames[a].begin(), rig.frames[a].end());
        for (int f : rig.frames[b]) result.common_observations[k] += mine.count(f) ? 1 : 0;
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
        !valid_error(result.mean_reprojection_error_px) ||
        result.cameras.size() != result.camera_names.size() ||
        result.common_observations.size() != result.pairs.size() ||
        !ValidateCameraLayout(result.camera_names, result.pairs, result.reference))
        throw std::runtime_error("Invalid calibration result metadata");
    for (std::size_t k = 0; k < result.pairs.size(); ++k) {
        const auto [a, b] = result.pairs[k];
        if (result.common_observations[k] < 1 ||
            result.common_observations[k] > std::min(result.cameras[a].detections, result.cameras[b].detections))
            throw std::runtime_error("Invalid calibration common observations");
    }
    for (std::size_t i = 0; i < result.cameras.size(); ++i) {
        const auto& camera = result.cameras[i];
        if (camera.width < 32 || camera.height < 32 ||
            static_cast<double>(camera.width) * camera.height > 16u * 1024u * 1024u ||
            camera.detections < 3 ||
            camera.detections > result.image_sets ||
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
        if (i == result.reference && cv::norm(forward - cv::Mat::eye(4, 4, CV_64F), cv::NORM_INF) > 1e-6)
            throw std::runtime_error("Rig must be anchored at the reference camera");
        if (cv::norm(forward * inverse - cv::Mat::eye(4, 4, CV_64F), cv::NORM_INF) > 1e-6)
            throw std::runtime_error("Inconsistent calibration transform inverse");
    }
}

std::string CalibrationYaml(const CalibrationResult& result) {
    ValidateResult(result);
    cv::FileStorage out("result.yaml", cv::FileStorage::WRITE | cv::FileStorage::MEMORY);
    out << "schema_version" << "tscm-physical-v3"
        << "transform_convention" << "T_A_B_maps_B_into_A" << "translation_unit" << "millimeter";
    // Camera names in index order (the historical key name is kept), and the rig frame's camera.
    out << "camera_role_order" << "[";
    for (const auto& name : result.camera_names) out << name;
    out << "]" << "reference_camera" << result.camera_names[result.reference];
    out << "camera_pairs" << "[";
    for (const auto& [a, b] : result.pairs) out << "[" << result.camera_names[a] << result.camera_names[b] << "]";
    out << "]";
    out << "target_columns" << result.target_columns << "target_rows" << result.target_rows
        << "square_size_mm" << result.square_size_mm;
    for (std::size_t i = 0; i < result.cameras.size(); ++i) {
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
    const auto& roles = r.camera_names;
    const auto quoted = [](const std::string& text) {
        // Names are validated directory names; escape the JSON specials they may still contain.
        std::string out = "\"";
        for (const char c : text) {
            if (c == '"' || c == '\\') out += '\\';
            if (static_cast<unsigned char>(c) < 0x20) continue;
            out += c;
        }
        return out + "\"";
    };
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\n  \"schema_version\": \"tscm-report-v1\",\n  \"opencv_version\": \"" << cv::getVersionString()
        << "\",\n  \"image_sets\": " << r.image_sets
        << ",\n  \"target\": {\"columns\": " << r.target_columns << ", \"rows\": " << r.target_rows
        << ", \"square_size_mm\": " << r.square_size_mm << "},\n  \"cameras\": [";
    for (std::size_t i = 0; i < roles.size(); ++i) out << (i ? ", " : "") << quoted(roles[i]);
    out << "],\n  \"reference_camera\": " << quoted(roles[r.reference]) << ",\n  \"detections\": {";
    for (std::size_t i = 0; i < roles.size(); ++i)
        out << (i ? ", " : "") << quoted(roles[i]) << ": " << r.cameras[i].detections;
    out << "},\n  \"common_observations\": {";
    for (std::size_t k = 0; k < r.pairs.size(); ++k)
        out << (k ? ", " : "") << quoted(roles[r.pairs[k].first] + "-" + roles[r.pairs[k].second])
            << ": " << r.common_observations[k];
    out << "},\n  \"mean_reprojection_error_px\": " << r.mean_reprojection_error_px
        << ",\n  \"camera_mean_reprojection_error_px\": {";
    for (std::size_t i = 0; i < roles.size(); ++i)
        out << (i ? ", " : "") << quoted(roles[i]) << ": " << r.cameras[i].mean_reprojection_error_px;
    out << "}\n}\n";
    return out.str();
}
}  // namespace tscm
