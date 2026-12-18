#include "orbvi/board_pose.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/version.hpp>
#include <opencv2/imgproc.hpp>

namespace orbvi {
namespace {

using Matrix6d = Eigen::Matrix<double, 6, 6>;

void validateModel(const BoardModel& model) {
    for (const double value : {model.marker_size, model.marker_half_width,
                               model.marker_half_height, model.center_width,
                               model.center_height}) {
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::invalid_argument("Board dimensions must be finite and positive");
        }
    }
    const std::set<int> ids(model.marker_ids.begin(), model.marker_ids.end());
    if (ids.size() != model.marker_ids.size() || *ids.begin() < 0 || *ids.rbegin() >= 250) {
        throw std::invalid_argument("Board marker IDs must be unique and in DICT_6X6_250");
    }
}

// SciPy least_squares(loss="cauchy") applies the loss to each scalar pixel
// coordinate. A two-dimensional residual block changes the optimum.
struct PixelResidual {
    PixelResidual(const TSCamera& camera_, const Eigen::Vector3d& point_,
                  const Eigen::Vector2d& pixel_, int coordinate_)
        : camera(camera_), point(point_), pixel(pixel_), coordinate(coordinate_) {}

    template <typename T>
    bool operator()(const T* const pose, T* residual) const {
        const T board_point[3] = {T(point.x()), T(point.y()), T(point.z())};
        T camera_point[3];
        ceres::AngleAxisRotatePoint(pose, board_point, camera_point);
        for (int i = 0; i < 3; ++i) camera_point[i] += pose[3 + i];
        T projected[2];
        if (!camera.project(camera_point, projected)) return false;
        residual[0] = projected[coordinate] - T(pixel[coordinate]);
        return true;
    }

    TSCamera camera;
    Eigen::Vector3d point;
    Eigen::Vector2d pixel;
    int coordinate;
};

struct FitResult {
    bool success = false;
    std::string reason;
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    Matrix6d covariance = Matrix6d::Constant(std::numeric_limits<double>::quiet_NaN());
    std::vector<double> errors;
    double rms = std::numeric_limits<double>::quiet_NaN();
    double maximum = std::numeric_limits<double>::quiet_NaN();
};

FitResult fitPose(const TSCamera& camera, const std::vector<Eigen::Vector3d>& points,
                  const std::vector<Eigen::Vector2d>& pixels, double loss_scale,
                  bool compute_covariance) {
    FitResult result;
    std::vector<Eigen::Vector3d> bearings;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    bearings.reserve(pixels.size());
    for (const auto& pixel : pixels) {
        Eigen::Vector3d bearing;
        if (!camera.unproject(pixel, bearing) || !bearing.allFinite()) {
            result.reason = "Corner is outside the TS camera domain or incidence limit";
            return result;
        }
        bearings.push_back(bearing);
        mean += bearing;
    }
    if (!mean.allFinite() || mean.norm() < 1e-10) {
        result.reason = "Mean corner bearing is degenerate";
        return result;
    }
    const Eigen::Vector3d z = mean.normalized();
    Eigen::Vector3d up = Eigen::Vector3d::UnitY();
    if (std::abs(up.dot(z)) > 0.9999) up = Eigen::Vector3d::UnitX();
    const Eigen::Vector3d x = up.cross(z).normalized();
    Eigen::Matrix3d recenter;
    recenter.row(0) = x.transpose();
    recenter.row(1) = z.cross(x).transpose();
    recenter.row(2) = z.transpose();

    std::vector<cv::Point3d> object_points;
    std::vector<cv::Point2d> normalized_pixels;
    object_points.reserve(points.size());
    normalized_pixels.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& p = points[i];
        object_points.emplace_back(p.x(), p.y(), p.z());
        const Eigen::Vector3d b = recenter * bearings[i];
        if (b.z() <= 1e-8) {
            result.reason = "Corners span beyond the recentered PnP hemisphere";
            return result;
        }
        normalized_pixels.emplace_back(b.x() / b.z(), b.y() / b.z());
    }

    double pose[6] = {};
    try {
        cv::Mat rotation_vector, translation, rotation;
        if (!cv::solvePnP(object_points, normalized_pixels, cv::Mat::eye(3, 3, CV_64F),
                          cv::noArray(), rotation_vector, translation, false,
                          cv::SOLVEPNP_ITERATIVE)) {
            result.reason = "Recentered solvePnP failed";
            return result;
        }
        cv::Rodrigues(rotation_vector, rotation);
        Eigen::Matrix3d pnp_rotation;
        Eigen::Vector3d pnp_translation;
        for (int row = 0; row < 3; ++row) {
            pnp_translation[row] = translation.at<double>(row);
            for (int col = 0; col < 3; ++col) {
                pnp_rotation(row, col) = rotation.at<double>(row, col);
            }
        }
        const Eigen::Matrix3d initial_rotation = recenter.transpose() * pnp_rotation;
        const Eigen::Vector3d initial_translation = recenter.transpose() * pnp_translation;
        cv::Mat initial_cv_rotation(3, 3, CV_64F);
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                initial_cv_rotation.at<double>(row, col) = initial_rotation(row, col);
            }
        }
        cv::Rodrigues(initial_cv_rotation, rotation_vector);
        for (int i = 0; i < 3; ++i) {
            pose[i] = rotation_vector.at<double>(i);
            pose[3 + i] = initial_translation[i];
        }
    } catch (const cv::Exception& error) {
        result.reason = std::string("Recentered solvePnP failed: ") + error.what();
        return result;
    }

    ceres::Problem problem;
    auto* loss = new ceres::CauchyLoss(loss_scale);
    for (std::size_t i = 0; i < points.size(); ++i) {
        for (int coordinate = 0; coordinate < 2; ++coordinate) {
            auto* cost = new ceres::AutoDiffCostFunction<PixelResidual, 1, 6>(
                new PixelResidual(camera, points[i], pixels[i], coordinate));
            problem.AddResidualBlock(cost, loss, pose);
        }
    }
    ceres::Solver::Options solver_options;
    solver_options.linear_solver_type = ceres::DENSE_QR;
    solver_options.max_num_iterations = 300;
    solver_options.function_tolerance = 1e-13;
    solver_options.gradient_tolerance = 1e-13;
    solver_options.parameter_tolerance = 1e-13;
    solver_options.num_threads = 1;
    solver_options.minimizer_progress_to_stdout = false;
    ceres::Solver::Summary summary;
    ceres::Solve(solver_options, &problem, &summary);
    if (!summary.IsSolutionUsable() || summary.termination_type != ceres::CONVERGENCE) {
        result.reason = "TS pixel refinement failed: " + summary.BriefReport();
        return result;
    }

    const Eigen::Vector3d angle_axis(pose[0], pose[1], pose[2]);
    if (!angle_axis.allFinite() || !std::isfinite(pose[3]) ||
        !std::isfinite(pose[4]) || !std::isfinite(pose[5])) {
        result.reason = "TS pixel refinement returned a non-finite pose";
        return result;
    }
    const double angle = angle_axis.norm();
    result.transform.linear() = angle > 1e-15
        ? Eigen::AngleAxisd(angle, angle_axis / angle).toRotationMatrix()
        : Eigen::Matrix3d::Identity();
    result.transform.translation() = Eigen::Vector3d(pose[3], pose[4], pose[5]);
    double squared_error = 0.0;
    result.maximum = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        Eigen::Vector2d pixel;
        if (!camera.project(result.transform * points[i], pixel) || !pixel.allFinite()) {
            result.reason = "Refined corner is outside the TS camera domain or incidence limit";
            return result;
        }
        const double error = (pixel - pixels[i]).norm();
        result.errors.push_back(error);
        squared_error += error * error;
        result.maximum = std::max(result.maximum, error);
    }
    result.rms = std::sqrt(squared_error / points.size());

    if (compute_covariance) {
        // Match the robust Gauss-Newton Jacobian returned by scipy
        // least_squares: sqrt(max(rho' + 2*rho''*r^2, epsilon)) * J.
        // Ceres' default covariance loss correction uses a different
        // approximation for negative rho'', hence the explicit information.
        Matrix6d information = Matrix6d::Zero();
        for (std::size_t i = 0; i < points.size(); ++i) {
            for (int coordinate = 0; coordinate < 2; ++coordinate) {
                ceres::AutoDiffCostFunction<PixelResidual, 1, 6> cost(
                    new PixelResidual(camera, points[i], pixels[i], coordinate));
                const double* parameters[] = {pose};
                double residual = 0.0;
                double jacobian[6];
                double* jacobians[] = {jacobian};
                if (!cost.Evaluate(parameters, &residual, jacobians)) {
                    result.reason = "Pose covariance Jacobian is outside the TS camera domain";
                    return result;
                }
                const double s = (residual / loss_scale) * (residual / loss_scale);
                const double weight = std::max((1.0 - s) / ((1.0 + s) * (1.0 + s)),
                                               std::numeric_limits<double>::epsilon());
                const Eigen::Map<const Eigen::Matrix<double, 6, 1>> j(jacobian);
                information.noalias() += weight * j * j.transpose();
            }
        }
        const Eigen::SelfAdjointEigenSolver<Matrix6d> eigensolver(information);
        if (eigensolver.info() != Eigen::Success || !information.allFinite() ||
            eigensolver.eigenvalues().minCoeff() <=
                eigensolver.eigenvalues().maxCoeff() * 1e-14) {
            result.reason = "Board pose covariance is singular; observation is degenerate";
            return result;
        }
        result.covariance = eigensolver.eigenvectors() *
            eigensolver.eigenvalues().cwiseInverse().asDiagonal() *
            eigensolver.eigenvectors().transpose() * result.rms * result.rms;
    }
    result.success = true;
    return result;
}

}  // namespace

std::array<Eigen::Vector3d, 4> BoardModel::centers() const {
    validateModel(*this);
    const double w = center_width / 2.0;
    const double h = center_height / 2.0;
    return {{{-w, h, 0.0}, {w, h, 0.0}, {w, -h, 0.0}, {-w, -h, 0.0}}};
}

std::array<Eigen::Vector3d, 4> BoardModel::cornersForId(int id) const {
    validateModel(*this);
    const auto found = std::find(marker_ids.begin(), marker_ids.end(), id);
    if (found == marker_ids.end()) throw std::invalid_argument("Unknown board marker ID");
    const int slot = static_cast<int>(found - marker_ids.begin());
    const double cx = (slot == 0 || slot == 3 ? -1.0 : 1.0) * marker_half_width;
    const double cy = (slot < 2 ? 1.0 : -1.0) * marker_half_height;
    const double half = marker_size / 2.0;
    return {{{cx - half, cy + half, 0.0}, {cx + half, cy + half, 0.0},
             {cx + half, cy - half, 0.0}, {cx - half, cy - half, 0.0}}};
}

BoardObservation BoardPose::detect(const cv::Mat& image, int camera_index,
                                    const BoardModel& model) {
    validateModel(model);
    BoardObservation observation;
    observation.camera_index = camera_index;
    if (image.empty()) return observation;
    cv::Mat grayscale;
    if (image.channels() == 1) grayscale = image;
    else if (image.channels() == 3) cv::cvtColor(image, grayscale, cv::COLOR_BGR2GRAY);
    else if (image.channels() == 4) cv::cvtColor(image, grayscale, cv::COLOR_BGRA2GRAY);
    else throw std::invalid_argument("ArUco input must be gray, BGR or BGRA");
    if (grayscale.depth() != CV_8U) {
        throw std::invalid_argument("ArUco input must contain 8-bit pixels");
    }
    const auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    cv::aruco::DetectorParameters parameters;
    parameters.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    cv::aruco::ArucoDetector(dictionary, parameters).detectMarkers(grayscale, corners, ids);
#else
    auto parameters = cv::aruco::DetectorParameters::create();
    parameters->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    cv::aruco::detectMarkers(grayscale, dictionary, corners, ids, parameters);
#endif
    for (std::size_t i = 0; i < ids.size(); ++i) {
        if (std::find(model.marker_ids.begin(), model.marker_ids.end(), ids[i]) ==
            model.marker_ids.end()) continue;
        const auto board_corners = model.cornersForId(ids[i]);
        observation.ids.push_back(ids[i]);
        for (int corner = 0; corner < 4; ++corner) {
            observation.board_points.push_back(board_corners[corner]);
            observation.pixels.emplace_back(corners[i][corner].x, corners[i][corner].y);
        }
    }
    return observation;
}

BoardPoseResult BoardPose::estimate(const TSCamera& camera,
                                   const BoardObservation& observation,
                                   const BoardPoseOptions& options) {
    BoardPoseResult result;
    if (!std::isfinite(options.max_reprojection_rms_px) ||
        options.max_reprojection_rms_px <= 0.0 ||
        !std::isfinite(options.cauchy_scale_px) || options.cauchy_scale_px <= 0.0 ||
        options.min_markers < 1) {
        result.failure_reason = "Invalid board pose thresholds or minimum marker count";
        return result;
    }
    if (observation.ids.size() < static_cast<std::size_t>(options.min_markers)) {
        result.failure_reason = "Insufficient board markers: " +
            std::to_string(observation.ids.size()) + ", need " +
            std::to_string(options.min_markers);
        return result;
    }
    if (observation.board_points.size() != observation.pixels.size() ||
        observation.pixels.size() != 4 * observation.ids.size()) {
        result.failure_reason = "Each marker must have exactly four board points and pixels";
        return result;
    }
    if (std::set<int>(observation.ids.begin(), observation.ids.end()).size() !=
        observation.ids.size()) {
        result.failure_reason = "Duplicate board marker IDs are ambiguous";
        return result;
    }
    for (std::size_t i = 0; i < observation.pixels.size(); ++i) {
        if (!observation.pixels[i].allFinite() || !observation.board_points[i].allFinite()) {
            result.failure_reason = "Board points and pixels must be finite";
            return result;
        }
    }
    const FitResult fit = fitPose(camera, observation.board_points, observation.pixels,
                                  options.cauchy_scale_px, true);
    result.T_camera_board = fit.transform;
    result.covariance = fit.covariance;
    result.rms_px = fit.rms;
    result.max_error_px = fit.maximum;
    if (!fit.success) {
        result.failure_reason = fit.reason;
        return result;
    }
    for (std::size_t marker = 0; marker < observation.ids.size(); ++marker) {
        double sum = 0.0;
        for (int j = 0; j < 4; ++j) {
            const double error = fit.errors[4 * marker + j];
            sum += error * error;
        }
        result.joint_marker_rms_px[observation.ids[marker]] = std::sqrt(sum / 4.0);
        if (options.compute_single_marker) {
            const std::size_t offset = 4 * marker;
            std::vector<Eigen::Vector3d> local_points(observation.board_points.begin() + offset,
                                                     observation.board_points.begin() + offset + 4);
            Eigen::Vector3d center = Eigen::Vector3d::Zero();
            for (const auto& p : local_points) center += p;
            center /= 4.0;
            for (auto& p : local_points) p -= center;
            const std::vector<Eigen::Vector2d> marker_pixels(observation.pixels.begin() + offset,
                                                            observation.pixels.begin() + offset + 4);
            const FitResult single = fitPose(camera, local_points, marker_pixels,
                                             options.cauchy_scale_px, false);
            if (!single.success) {
                result.failure_reason = "Single marker " +
                    std::to_string(observation.ids[marker]) + ": " + single.reason;
                return result;
            }
            result.marker_rms_px[observation.ids[marker]] = single.rms;
        }
    }
    if (result.rms_px > options.max_reprojection_rms_px) {
        std::ostringstream reason;
        reason << "Board reprojection RMS " << result.rms_px << " px exceeds threshold "
               << options.max_reprojection_rms_px << " px";
        result.failure_reason = reason.str();
        return result;
    }
    result.success = true;
    return result;
}

}  // namespace orbvi
