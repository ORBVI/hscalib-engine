#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "orbvi/board_pose.h"
#include "orbvi/camera_rig.h"

namespace orbvi {

// The order maps board slots (upper left, upper right, lower right, lower left)
// to indices in the original, unordered LiDAR centres. All distances use metres.
struct CenterOrderResult {
  bool success = false;
  std::string failure_reason;
  std::array<int, 4> order{{0, 1, 2, 3}};
  Eigen::Isometry3d T_target_lidar = Eigen::Isometry3d::Identity();
  double rmse_m = 0.0;
  double score = 0.0;
};

CenterOrderResult chooseBestLidarCenterOrder(
    const std::array<Eigen::Vector3d, 4>& lidar_centers,
    const std::array<Eigen::Vector3d, 4>& target_centers);

struct RigScene {
  std::string name;
  // At most one observation per rig camera. Each marker ID owns four
  // corners in exactly BoardModel::cornersForId order; SDKs must configure
  // physical board dimensions through BoardModel rather than change points.
  std::vector<BoardObservation> observations;
  std::vector<Eigen::Vector3d> lidar_centers;
  std::vector<Eigen::Vector3d> lidar_plane_points;

  // Optional initial pose, useful for recorded fixtures and acquisition SDKs.
  bool has_initial_board_pose = false;
  Eigen::Isometry3d initial_T_cam0_board = Eigen::Isometry3d::Identity();
  // If true, lidar_centers already follow board slot order; skip permutation.
  bool lidar_centers_are_ordered = false;
};

struct RigCalibrationOptions {
  double sigma_pixel_px = 1.0;
  double sigma_center_m = 0.005;
  double sigma_plane_m = 0.02;
  // Applied separately to every scalar residual, matching scipy's
  // least_squares(loss="cauchy", f_scale=2). Inputs above normalize units.
  double cauchy_scale = 2.0;
  std::size_t max_plane_points_per_scene = 300;
  int max_iterations = 200;
  int num_threads = 1;
  bool compute_covariance = true;
  bool compute_leave_one_out = true;
  BoardPoseOptions board_pose_options;
  // Optional LiDAR-to-IMU transform (IMU <- LiDAR, metres) of the caller's LiDAR. When given,
  // the result also carries the camera-to-IMU transforms; the solve itself does not use it.
  bool has_T_imu_lidar = false;
  Eigen::Isometry3d T_imu_lidar = Eigen::Isometry3d::Identity();
};

struct ResidualStatistics {
  std::size_t count = 0;
  double mean = 0.0;
  double rms = 0.0;
  double max = 0.0;
};

struct RigSceneStatistics {
  std::string name;
  Eigen::Isometry3d T_cam0_board = Eigen::Isometry3d::Identity();
  std::array<int, 4> lidar_center_order{{0, 1, 2, 3}};
  std::map<int, ResidualStatistics> reprojection_px;
  ResidualStatistics center_m;
  ResidualStatistics plane_m;
  std::size_t plane_input_count = 0;
};

struct LeaveOneOutResult {
  std::string omitted_scene;
  bool success = false;
  std::string failure_reason;
  double rotation_change_deg = 0.0;
  double translation_change_m = 0.0;
};

struct RigCalibrationResult {
  bool success = false;
  std::string failure_reason;
  std::string solver_summary;
  Eigen::Isometry3d T_cam0_lidar = Eigen::Isometry3d::Identity();
  // Covariance is for [angle-axis x,y,z (rad), translation x,y,z (m)],
  // marginalizing all scene poses. It is undefined unless covariance_valid.
  Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
  bool covariance_valid = false;
  Eigen::Vector3d rotation_sigma_deg = Eigen::Vector3d::Zero();
  Eigen::Vector3d translation_sigma_m = Eigen::Vector3d::Zero();
  std::map<int, Eigen::Isometry3d> T_camera_lidar;
  // Valid only when RigCalibrationOptions::has_T_imu_lidar: T_cam0_lidar * T_imu_lidar^-1.
  bool imu_valid = false;
  Eigen::Isometry3d T_cam0_imu = Eigen::Isometry3d::Identity();
  std::map<int, Eigen::Isometry3d> T_camera_imu;
  std::vector<RigSceneStatistics> scenes;
  std::map<int, ResidualStatistics> camera_reprojection_px;
  std::vector<LeaveOneOutResult> leave_one_out;
  bool leave_one_out_valid = false;
  double leave_one_out_max_rotation_deg = 0.0;
  double leave_one_out_max_translation_m = 0.0;
};

class RigCalibration {
 public:
  // Pure CPU backend: fixed camera intrinsics and rig, one unknown LiDAR pose,
  // one unknown board pose per scene. No ROS, image I/O or output side effects.
  static RigCalibrationResult solve(
      const CameraRig& rig, const BoardModel& board,
      const std::vector<RigScene>& scenes,
      const RigCalibrationOptions& options = RigCalibrationOptions());
};

// True when `transform` is finite and rigid (orthonormal rotation, determinant 1).
bool isRigidTransform(const Eigen::Isometry3d& transform);

}  // namespace orbvi
