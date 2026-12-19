// SPDX-License-Identifier: MPL-2.0
// Monocular and multi-camera Triple Sphere calibration (OmniVidar section 3.1, equation (15)).
// Clean-room implementation; the method and its sources are documented in docs/DESIGN.md.
#pragma once

#include "triple_sphere_camera.hpp"

#include <opencv2/core.hpp>

#include <array>
#include <cstddef>
#include <utility>
#include <functional>
#include <string>
#include <vector>

namespace tscm {

// Rigid transform T_A_B as angle-axis rotation (radians) followed by translation (mm):
// x_A = R(rotation) * x_B + translation.
struct Pose {
    std::array<double, 6> data{};  // rx ry rz tx ty tz
    const double* rotation() const { return data.data(); }
    const double* translation() const { return data.data() + 3; }
    cv::Matx33d R() const;
    cv::Vec3d t() const;
    static Pose FromRt(const cv::Matx33d& R, const cv::Vec3d& t);
    Pose Inverse() const;
    Pose operator*(const Pose& other) const;  // composition T_A_B * T_B_C = T_A_C
    cv::Point3d Apply(const cv::Point3d& point) const;
};

// Board model: corner (r, c) of a rows x columns grid is at (c * square, r * square, 0) mm,
// stored row-major like the detector output.
std::vector<cv::Point3d> BoardPoints(int columns, int rows, double square_size_mm);

struct View {
    int frame = -1;                     // index of the synchronized image set
    std::vector<cv::Point2d> corners;   // detector output, rows * columns, TSCM order
};

struct CameraData {
    int width = 0;
    int height = 0;
    std::vector<View> views;  // one entry per image set in which the board was detected
};

struct SolverOptions {
    double huber_px = 1.0;           // robust Huber norm of equation (15)
    int max_iterations = 100;
    // A view is dropped (and the problem solved again) when its mean reprojection error
    // exceeds max(outlier_ratio * median view error, outlier_floor_px).
    double outlier_ratio = 3.0;
    double outlier_floor_px = 1.0;
    int outlier_rounds = 3;
    int threads = 1;                 // Ceres threads per problem
    std::function<void(const std::string&)> log;
};

struct MonocularResult {
    Intrinsics intrinsics{};
    std::vector<int> frames;          // frames of the views that were kept
    std::vector<Pose> camera_board;   // T_camera_board for each kept view
    std::vector<double> view_errors;  // mean reprojection error of each kept view (px)
    double mean_error_px = 0;         // mean over all corners of the kept views
};

// Mei & Rives (ICRA 2007) initialisation adapted to the Triple Sphere model: principal point
// at the image centre, xi = lambda = 0, alpha = 0.5 (the unified model with unit mirror
// parameter) and a generalised focal length estimated from straight board lines.
bool InitializeIntrinsics(const CameraData& camera, int columns, int rows,
                          double square_size_mm, Intrinsics* intrinsics);

// Pose of the board for known intrinsics: DLT on bearing vectors (works for points behind
// the camera, unlike a perspective PnP) followed by a robust Gauss-Newton refinement.
bool EstimateBoardPose(const Intrinsics& intrinsics, const std::vector<cv::Point2d>& corners,
                       const std::vector<cv::Point3d>& board, Pose* camera_board,
                       double* mean_error_px = nullptr);

// Equation (15): intrinsics and every board pose, robust Huber norm, Ceres.
bool CalibrateMonocular(const CameraData& camera, int columns, int rows, double square_size_mm,
                        const SolverOptions& options, MonocularResult* result,
                        std::string* reason = nullptr);

// Which camera defines the rig frame, and which pairs of cameras share board observations.
struct RigLayout {
    std::size_t reference = 0;
    // Covisible pairs of camera indices, in preference order for the initialisation.
    std::vector<std::pair<std::size_t, std::size_t>> pairs;
};

struct RigResult {
    std::vector<Intrinsics> intrinsics;
    std::vector<Pose> camera_rig;              // T_camera_rig; the reference camera is the rig frame
    std::vector<std::vector<int>> frames;      // per camera, frames used in the joint solve
    std::vector<double> camera_mean_error_px;  // mean over that camera's corners
    double mean_error_px = 0;                  // mean over all corners
};

// Joint calibration of N cameras that observe one board: every camera's intrinsics, the
// camera-to-rig extrinsics (the reference camera fixed as the rig) and one rig-to-board pose
// per frame, equation (15) extended to the rig. Initialised from the monocular results by
// chaining cameras through frames that both observed: a camera is placed from the first listed
// pair that joins it to a placed camera with common frames, else from the placed camera with
// which it shares the most frames.
bool CalibrateRig(const std::vector<CameraData>& cameras,
                  const std::vector<MonocularResult>& monocular, int columns, int rows,
                  double square_size_mm, const SolverOptions& options, const RigLayout& layout,
                  RigResult* result, std::string* reason = nullptr);

// Mean reprojection error of a view for a given pose (px); +inf when a point is invalid.
double ViewError(const Intrinsics& intrinsics, const Pose& camera_board,
                 const std::vector<cv::Point3d>& board, const std::vector<cv::Point2d>& corners);

}  // namespace tscm
