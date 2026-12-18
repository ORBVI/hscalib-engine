#include "calibration_solver.hpp"
#include "calibration_transform.hpp"
#include "monocular_calibration.hpp"
#include "multi_calib.h"

#include <algorithm>
#include <cmath>
#include <future>
#include <locale>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>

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
}  // namespace

CalibrationResult Calibrate(const CalibrationOptions& options) {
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
    std::array<std::vector<std::string>, 4> filenames;
    for (const auto& group : images) {
        for (std::size_t i = 0; i < 4; ++i) {
            const auto file = group.paths[i].string();
            const auto image = cv::imread(file, cv::IMREAD_GRAYSCALE);
            if (image.empty()) throw std::invalid_argument("Unreadable calibration image: " + file);
            if (image.total() > 16u * 1024u * 1024u || image.cols < 32 || image.rows < 32)
                throw std::invalid_argument("image dimensions outside supported limits: " + file);
            auto& camera = result.cameras[i];
            if (camera.width && (camera.width != image.cols || camera.height != image.rows))
                throw std::invalid_argument("image dimensions changed within role: " + std::string(roles[i]));
            camera.width = image.cols;
            camera.height = image.rows;
            filenames[i].push_back(file);
        }
    }

    std::vector<TripleSphereCamera> cameras(4);
    std::array<std::future<std::vector<cv::Point3d>>, 4> futures;
    for (std::size_t i = 0; i < 4; ++i) {
        futures[i] = std::async(std::launch::async, [&, i] {
            return monocular_calib(filenames[i], options.square_size_mm,
                cv::Size(options.target_columns, options.target_rows), cameras[i], roles[i]);
        });
    }
    std::vector<cv::Point3d> worlds;
    // Future destruction joins remaining workers even when one throws.
    for (auto& future : futures) worlds = future.get();
    for (std::size_t i = 0; i < 4; ++i) {
        for (std::size_t j = 0; j < images.size(); ++j) {
            if (cameras[i].has_chessboard(j)) ++result.cameras[i].detections;
            if (cameras[i].has_chessboard(j) && cameras[(i + 1) % 4].has_chessboard(j))
                ++result.common_observations[i];
        }
        if (!result.common_observations[i])
            throw std::runtime_error("No common checkerboard observations for " +
                std::string(roles[i]) + "-" + roles[(i + 1) % 4]);
    }
    MultiCalib joint(cameras, worlds);
    for (auto& camera : joint.cameras_)
        if (!camera.is_initial()) throw std::runtime_error("Joint camera initialization failed");
    joint.calibrate();
    result.mean_reprojection_error_px = joint.mean_reprojection_error_;
    for (std::size_t i = 0; i < 4; ++i) {
        auto& dst = result.cameras[i];
        auto& src = joint.cameras_[i];
        for (std::size_t k = 0; k < 9; ++k)
            dst.intrinsics[k] = src.intrinsic_matrix_.at<double>(0, k);
        const auto transforms = MakeCalibrationTransforms(src.R(), src.t());
        dst.T_rig_camera = Homogeneous(transforms.T_rig_camera);
        dst.T_camera_rig = Homogeneous(transforms.T_camera_rig);
        dst.mean_reprojection_error_px = joint.mean_reprojection_errors_[i];
    }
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
    out << "{\n  \"schema_version\": \"tscm-report-v1\",\n  \"image_sets\": " << r.image_sets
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
