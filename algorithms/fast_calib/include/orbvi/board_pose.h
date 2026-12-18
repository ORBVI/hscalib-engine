#pragma once

#include <array>
#include <limits>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "orbvi/ts_camera.h"

namespace orbvi {

// Board coordinates are in metres, with +y pointing upwards. Slots are
// top-left, top-right, bottom-right, bottom-left, independent of image pose.
struct BoardModel {
    double marker_size = 0.20;
    double marker_half_width = 0.55;
    double marker_half_height = 0.35;
    double center_width = 0.5;
    double center_height = 0.4;
    std::array<int, 4> marker_ids{{1, 2, 4, 3}};

    std::array<Eigen::Vector3d, 4> centers() const;
    // Corners follow the decoded marker's OpenCV order: TL, TR, BR, BL.
    // Throws std::invalid_argument for an ID outside this board.
    std::array<Eigen::Vector3d, 4> cornersForId(int id) const;
};

struct BoardObservation {
    int camera_index = 0;
    // Each ID owns four consecutive entries in board_points and pixels.
    std::vector<int> ids;
    std::vector<Eigen::Vector3d> board_points;
    std::vector<Eigen::Vector2d> pixels;
};

struct BoardPoseOptions {
    double max_reprojection_rms_px = 1.0;
    double cauchy_scale_px = 1.0;
    int min_markers = 3;
    bool compute_single_marker = true;
};

struct BoardPoseResult {
    bool success = false;
    std::string failure_reason;
    Eigen::Isometry3d T_camera_board = Eigen::Isometry3d::Identity();
    // Rodrigues-vector (radians), then translation (metres), in camera frame.
    Eigen::Matrix<double, 6, 6> covariance =
        Eigen::Matrix<double, 6, 6>::Constant(std::numeric_limits<double>::quiet_NaN());
    double rms_px = std::numeric_limits<double>::quiet_NaN();
    double max_error_px = std::numeric_limits<double>::quiet_NaN();
    // Independent single-marker fits diagnose corner precision separately
    // from board geometry; the joint-fit residuals are available below.
    std::map<int, double> marker_rms_px;
    std::map<int, double> joint_marker_rms_px;
};

class BoardPose {
public:
    static BoardObservation detect(const cv::Mat& image, int camera_index,
                                   const BoardModel& model);
    static BoardPoseResult estimate(const TSCamera& camera,
                                    const BoardObservation& observation,
                                    const BoardPoseOptions& options = BoardPoseOptions());
};

}  // namespace orbvi
