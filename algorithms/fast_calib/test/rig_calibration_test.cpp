#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <opencv2/core.hpp>

#include "orbvi/rig_calibration.h"

namespace {
constexpr double kPi = 3.14159265358979323846;
using orbvi::BoardModel;
using orbvi::BoardObservation;
using orbvi::CameraRig;
using orbvi::RigCalibration;
using orbvi::RigCalibrationOptions;
using orbvi::RigScene;

Eigen::Isometry3d pose(double rx, double ry, double rz,
                       double x, double y, double z) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = (Eigen::AngleAxisd(rz, Eigen::Vector3d::UnitZ()) *
                        Eigen::AngleAxisd(ry, Eigen::Vector3d::UnitY()) *
                        Eigen::AngleAxisd(rx, Eigen::Vector3d::UnitX())).toRotationMatrix();
  transform.translation() = Eigen::Vector3d(x, y, z);
  return transform;
}

double rotationError(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
  return Eigen::AngleAxisd(a.linear().transpose() * b.linear()).angle() * 180.0 / kPi;
}

struct SyntheticData {
  CameraRig rig;
  BoardModel board;
  Eigen::Isometry3d truth = pose(0.14, -0.09, 0.04, 0.035, -0.022, 0.045);
  std::vector<RigScene> scenes;
};

SyntheticData synthetic(double pixel_noise = 0.015,
                        double center_noise = 0.00008,
                        double plane_noise = 0.001,
                        bool planes = true) {
  SyntheticData data;
  // The same data on every platform: std::mt19937's output is specified by the standard, but
  // std::normal_distribution is not (libstdc++, libc++ and MSVC differ), so Box-Muller on the
  // raw 32-bit draws; and one draw per statement, since argument order is unspecified.
  std::mt19937 generator(20261014);
  const auto uniform = [&]() { return (static_cast<double>(generator()) + 0.5) / 4294967296.0; };
  const auto noise = [&](double sigma) {
    const double u1 = uniform();
    const double u2 = uniform();
    return sigma * std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
  };
  for (int c = 0; c < 4; ++c) {
    orbvi::RigCamera camera;
    camera.index = c;
    camera.name = "cam" + std::to_string(c);
    camera.model.intrinsics = {{617.4 + 2 * c, 622.0 - c, 644.0, 552.0,
                               -0.2039, -0.06589, 0.59249, 0.0, 0.0}};
    if (c != 0)
      camera.T_cam0_cam = pose(0.01 * c, 0.045 * c, -0.03 * c,
                               0.025 * c, -0.01 * c, 0.005 * c);
    data.rig.cameras[c] = camera;
  }
  const std::array<int, 4> shuffle{{2, 0, 3, 1}};
  for (int s = 0; s < 12; ++s) {
    RigScene scene;
    scene.name = "synthetic_" + std::to_string(s);
    const double a = 0.61 * s;
    const Eigen::Isometry3d T_cam0_board = pose(
        0.12 * std::sin(a), -0.18 + 0.03 * s,
        (s % 2 == 0 ? kPi : 0.0) + 0.09 * std::cos(a),
        0.27 * std::sin(a), 0.18 * std::cos(a), 1.2 + 0.065 * s);
    for (int c : {s % 4, (s + 1) % 4}) {
      BoardObservation observation;
      observation.camera_index = c;
      const Eigen::Isometry3d T_camera_board = data.rig.at(c).T_cam0_cam.inverse() * T_cam0_board;
      for (const int id : data.board.marker_ids) {
        observation.ids.push_back(id);
        for (const auto& corner : data.board.cornersForId(id)) {
          Eigen::Vector2d pixel;
          if (!data.rig.at(c).model.project(T_camera_board * corner, pixel))
            throw std::runtime_error("Synthetic corner outside the camera model");
          const double du = noise(pixel_noise);
          const double dv = noise(pixel_noise);
          pixel += Eigen::Vector2d(du, dv);
          observation.board_points.push_back(corner);
          observation.pixels.push_back(pixel);
        }
      }
      scene.observations.push_back(std::move(observation));
    }
    const auto centers = data.board.centers();
    for (const int k : shuffle) {
      Eigen::Vector3d point = data.truth.inverse() * T_cam0_board * centers[k];
      const double dx = noise(center_noise);
      const double dy = noise(center_noise);
      const double dz = noise(center_noise);
      point += Eigen::Vector3d(dx, dy, dz);
      scene.lidar_centers.push_back(point);
    }
    if (planes) {
      for (int row = 0; row < 20; ++row) {
        for (int col = 0; col < 30; ++col) {
          const Eigen::Vector3d board_point(-0.65 + col * 1.3 / 29.0,
                                            -0.45 + row * 0.9 / 19.0,
                                            noise(plane_noise));
          scene.lidar_plane_points.push_back(data.truth.inverse() * T_cam0_board * board_point);
        }
      }
    }
    data.scenes.push_back(std::move(scene));
  }
  return data;
}

RigCalibrationOptions quickOptions() {
  RigCalibrationOptions options;
  options.compute_leave_one_out = false;
  options.compute_covariance = false;
  return options;
}

Eigen::Vector3d readPoint3(const cv::FileNode& node) {
  std::vector<double> values;
  node >> values;
  if (values.size() != 3) throw std::runtime_error("Fixture point needs three coordinates");
  return Eigen::Vector3d(values[0], values[1], values[2]);
}

Eigen::Isometry3d readTransform(const cv::FileNode& node) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  if (node.isSeq() && node.size() == 4 && (*node.begin()).isSeq()) {
    int row = 0;
    for (const auto& row_node : node) {
      std::vector<double> values;
      row_node >> values;
      if (values.size() != 4) throw std::runtime_error("Fixture transform must be 4 by 4");
      for (int col = 0; col < 4; ++col) transform.matrix()(row, col) = values[col];
      ++row;
    }
  } else {
    cv::Mat matrix;
    node >> matrix;
    if (matrix.rows != 4 || matrix.cols != 4) throw std::runtime_error("Fixture transform must be 4 by 4");
    matrix.convertTo(matrix, CV_64F);
    for (int row = 0; row < 4; ++row)
      for (int col = 0; col < 4; ++col) transform.matrix()(row, col) = matrix.at<double>(row, col);
  }
  return transform;
}
}  // namespace

TEST(CenterOrder, EnumeratesUnorderedInvertedBoardWithoutAxisAssumptions) {
  BoardModel board;
  const Eigen::Isometry3d T_camera_board = pose(0.11, -0.24, kPi, 0.14, -0.08, 1.35);
  const Eigen::Isometry3d truth = pose(0.09, -0.12, 0.04, 0.028, -0.031, 0.02);
  const auto centers = board.centers();
  std::array<Eigen::Vector3d, 4> target, lidar;
  const std::array<int, 4> shuffle{{2, 0, 3, 1}};
  for (int k = 0; k < 4; ++k) {
    target[k] = T_camera_board * centers[k];
    lidar[k] = truth.inverse() * T_camera_board * centers[shuffle[k]];
  }
  const auto order = orbvi::chooseBestLidarCenterOrder(lidar, target);
  ASSERT_TRUE(order.success) << order.failure_reason;
  EXPECT_LT(rotationError(order.T_target_lidar, truth), 1e-8);
  EXPECT_LT((order.T_target_lidar.translation() - truth.translation()).norm(), 1e-12);
  EXPECT_LT(order.rmse_m, 1e-12);
  EXPECT_NEAR(order.score, 0.02 * truth.translation().norm(), 1e-12);
  for (int k = 0; k < 4; ++k) EXPECT_LT((truth * lidar[order.order[k]] - target[k]).norm(), 1e-12);
}

TEST(RigCalibration, RecoversNoisyJointPoseAndMarginalCovariance) {
  const auto data = synthetic();
  RigCalibrationOptions options;
  const auto result = RigCalibration::solve(data.rig, data.board, data.scenes, options);
  ASSERT_TRUE(result.success) << result.failure_reason;
  const double rotation_deg = rotationError(result.T_cam0_lidar, data.truth);
  const double translation_m = (result.T_cam0_lidar.translation() - data.truth.translation()).norm();
  RecordProperty("rotation_error_deg", rotation_deg);
  RecordProperty("translation_error_mm", 1000 * translation_m);
  RecordProperty("loo_max_rotation_deg", result.leave_one_out_max_rotation_deg);
  RecordProperty("loo_max_translation_mm", 1000 * result.leave_one_out_max_translation_m);
  EXPECT_LT(rotation_deg, 0.02) << "rotation error (deg): " << rotation_deg;
  EXPECT_LT(translation_m, 0.0005) << "translation error (mm): " << 1000 * translation_m;
  ASSERT_TRUE(result.covariance_valid) << result.solver_summary;
  EXPECT_TRUE(result.covariance.allFinite());
  EXPECT_LT((result.covariance - result.covariance.transpose()).norm(), 1e-12);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eigen(result.covariance);
  EXPECT_GT(eigen.eigenvalues().minCoeff(), 0.0);
  EXPECT_TRUE((result.rotation_sigma_deg.array() > 0).all());
  EXPECT_TRUE((result.translation_sigma_m.array() > 0).all());
  ASSERT_EQ(result.scenes.size(), data.scenes.size());
  ASSERT_TRUE(result.leave_one_out_valid);
  ASSERT_EQ(result.leave_one_out.size(), data.scenes.size());
  EXPECT_LT(result.leave_one_out_max_rotation_deg, 0.03);
  EXPECT_LT(result.leave_one_out_max_translation_m, 0.0005);
  for (const auto& scene : result.scenes) {
    EXPECT_EQ(scene.center_m.count, 4u);
    EXPECT_EQ(scene.plane_m.count, 300u);
    EXPECT_EQ(scene.plane_input_count, 600u);
    EXPECT_LT(scene.center_m.rms, 0.0005);
    EXPECT_LT(scene.plane_m.rms, 0.002);
    EXPECT_EQ(scene.reprojection_px.size(), 2u);
    for (const auto& entry : scene.reprojection_px) {
      EXPECT_EQ(entry.second.count, 16u);
      EXPECT_LT(entry.second.rms, 0.05);
    }
  }
}

TEST(RigCalibration, DerivesExactlyConsistentCameraAndImuTransforms) {
  const auto data = synthetic(0.0, 0.0, 0.0, false);
  // A caller's LiDAR-to-IMU transform with rotation and offset.
  Eigen::Isometry3d T_imu_lidar = Eigen::Isometry3d::Identity();
  T_imu_lidar.linear() = Eigen::AngleAxisd(0.03, Eigen::Vector3d(1, 2, 3).normalized()).toRotationMatrix();
  T_imu_lidar.translation() = Eigen::Vector3d(-0.011, -0.02329, 0.04412);
  auto options = quickOptions();
  options.has_T_imu_lidar = true;
  options.T_imu_lidar = T_imu_lidar;
  const auto result = RigCalibration::solve(data.rig, data.board, data.scenes, options);
  ASSERT_TRUE(result.imu_valid);
  ASSERT_TRUE(result.success) << result.failure_reason;
  EXPECT_LT(rotationError(result.T_cam0_lidar, data.truth), 1e-7);
  EXPECT_LT((result.T_cam0_lidar.translation() - data.truth.translation()).norm(), 1e-9);
  ASSERT_EQ(result.T_camera_lidar.size(), 4u);
  ASSERT_EQ(result.camera_reprojection_px.size(), 4u);
  for (const auto& a : data.rig.cameras) {
    const Eigen::Isometry3d expected = a.second.T_cam0_cam.inverse() * data.truth;
    EXPECT_LT((result.T_camera_lidar.at(a.first).matrix() - expected.matrix()).norm(), 1e-8);
    EXPECT_LT(((result.T_camera_imu.at(a.first) * T_imu_lidar).matrix() -
               result.T_camera_lidar.at(a.first).matrix()).norm(), 1e-12);
    EXPECT_EQ(result.camera_reprojection_px.at(a.first).count, 96u);
    for (const auto& b : data.rig.cameras) {
      const Eigen::Isometry3d via_lidar = result.T_camera_lidar.at(a.first) * result.T_camera_lidar.at(b.first).inverse();
      const Eigen::Isometry3d fixed_rig = a.second.T_cam0_cam.inverse() * b.second.T_cam0_cam;
      EXPECT_LT((via_lidar.matrix() - fixed_rig.matrix()).norm(), 1e-12);
    }
  }
  EXPECT_LT(((result.T_cam0_imu * T_imu_lidar).matrix() -
             result.T_cam0_lidar.matrix()).norm(), 1e-12);
  EXPECT_FALSE(result.covariance_valid);
  EXPECT_FALSE(result.leave_one_out_valid);
  EXPECT_TRUE(result.leave_one_out.empty());
}

TEST(RigCalibration, ImuTransformsOnlyFromTheCallersLidarImuTransform) {
  const auto data = synthetic(0.0, 0.0, 0.0, false);
  const auto without = RigCalibration::solve(data.rig, data.board, data.scenes, quickOptions());
  ASSERT_TRUE(without.success) << without.failure_reason;
  EXPECT_FALSE(without.imu_valid);
  EXPECT_TRUE(without.T_camera_imu.empty());
  auto options = quickOptions();
  options.has_T_imu_lidar = true;
  options.T_imu_lidar.linear() = 2.0 * Eigen::Matrix3d::Identity();
  const auto rejected = RigCalibration::solve(data.rig, data.board, data.scenes, options);
  EXPECT_FALSE(rejected.success);
  EXPECT_NE(rejected.failure_reason.find("T_imu_lidar"), std::string::npos);
}

TEST(RigCalibration, SupportsOneSceneAndOrderedSdkInput) {
  auto data = synthetic(0.0, 0.0, 0.0, false);
  data.scenes.resize(1);
  const std::vector<Eigen::Vector3d> original = data.scenes[0].lidar_centers;
  const std::array<int, 4> inverse_shuffle{{1, 3, 0, 2}};
  for (int k = 0; k < 4; ++k) data.scenes[0].lidar_centers[k] = original[inverse_shuffle[k]];
  data.scenes[0].lidar_centers_are_ordered = true;
  RigCalibrationOptions options;
  const auto result = RigCalibration::solve(data.rig, data.board, data.scenes, options);
  ASSERT_TRUE(result.success) << result.failure_reason;
  EXPECT_LT(rotationError(result.T_cam0_lidar, data.truth), 1e-7);
  EXPECT_LT((result.T_cam0_lidar.translation() - data.truth.translation()).norm(), 1e-9);
  EXPECT_FALSE(result.leave_one_out_valid);
  EXPECT_TRUE(result.leave_one_out.empty());
}

TEST(RigCalibration, RejectsInvalidGeometryOptionsAndObservations) {
  const auto data = synthetic(0.0, 0.0, 0.0, false);
  const auto options = quickOptions();
  const auto invalid = [&](std::vector<RigScene> scenes) {
    const auto result = RigCalibration::solve(data.rig, data.board, scenes, options);
    EXPECT_FALSE(result.success);
    EXPECT_FALSE(result.failure_reason.empty());
  };
  invalid({});
  auto scenes = data.scenes;
  scenes[0].lidar_centers.pop_back();
  invalid(scenes);
  scenes = data.scenes;
  scenes[0].lidar_centers[0].x() = std::numeric_limits<double>::quiet_NaN();
  invalid(scenes);
  scenes = data.scenes;
  scenes[0].observations[0].camera_index = 99;
  invalid(scenes);
  scenes = data.scenes;
  scenes[0].observations[0].pixels.pop_back();
  invalid(scenes);
  scenes = data.scenes;
  scenes[0].observations[0].pixels[0] = Eigen::Vector2d(1e12, 1e12);
  invalid(scenes);
  scenes = data.scenes;
  scenes[1].name = scenes[0].name;
  invalid(scenes);
  scenes = data.scenes;
  scenes[0].lidar_plane_points.push_back(Eigen::Vector3d(std::numeric_limits<double>::infinity(), 0, 0));
  invalid(scenes);
  scenes = data.scenes;
  scenes[0].has_initial_board_pose = true;
  scenes[0].initial_T_cam0_board.linear()(0, 0) = 2;
  invalid(scenes);
  RigCalibrationOptions bad_options = options;
  bad_options.sigma_center_m = 0;
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, data.scenes, bad_options).success);
  bad_options = options;
  bad_options.cauchy_scale = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, data.scenes, bad_options).success);
  auto bad_rig = data.rig;
  bad_rig.cameras[1].T_cam0_cam.linear()(1, 1) = -2;
  EXPECT_FALSE(RigCalibration::solve(bad_rig, data.board, data.scenes, options).success);
  std::array<Eigen::Vector3d, 4> collapsed;
  for (auto& point : collapsed) point = Eigen::Vector3d::Ones();
  EXPECT_FALSE(orbvi::chooseBestLidarCenterOrder(collapsed, data.board.centers()).success);
}

TEST(RigCalibration, InitialPoseCannotBypassPerCameraQualityGate) {
  auto data = synthetic(0.0, 0.0, 0.0, false);
  data.scenes.resize(1);
  data.scenes[0].has_initial_board_pose = true;
  data.scenes[0].initial_T_cam0_board = pose(0, -0.18, kPi + 0.09, 0, 0.18, 1.2);
  // One camera remains perfect; one marker corner in the other is wrong.
  data.scenes[0].observations[1].pixels[0] += Eigen::Vector2d(20, -20);
  const auto result = RigCalibration::solve(data.rig, data.board, data.scenes, quickOptions());
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.failure_reason.find("quality check failed"), std::string::npos);
}

TEST(RigCalibration, ExhaustedIterationBudgetFailsInsteadOfPublishingAnUnconvergedFit) {
  const auto data = synthetic(0.05, 0.001, 0.005);
  RigCalibrationOptions options = quickOptions();
  options.max_iterations = 1;
  const auto result = RigCalibration::solve(data.rig, data.board, data.scenes, options);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.failure_reason.find("Joint optimization failed"), std::string::npos);
  EXPECT_NE(result.solver_summary.find("NO_CONVERGENCE"), std::string::npos);
}

TEST(RigCalibration, SdkInputCannotDuplicateCamerasOrChangeConfiguredMarkerGeometry) {
  const auto data = synthetic(0.0, 0.0, 0.0, false);
  const auto options = quickOptions();
  auto scenes = data.scenes;
  scenes[0].observations.push_back(scenes[0].observations[0]);
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, scenes, options).success);
  scenes = data.scenes;
  while (scenes[0].observations.size() < 5)
    scenes[0].observations.push_back(scenes[0].observations.front());
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, scenes, options).success);
  scenes = data.scenes;
  scenes[0].observations[0].ids[0] = 99;
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, scenes, options).success);
  scenes = data.scenes;
  std::swap(scenes[0].observations[0].ids[0], scenes[0].observations[0].ids[1]);
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, scenes, options).success);
  scenes = data.scenes;
  for (auto& point : scenes[0].observations[0].board_points) point.x() += 0.001;
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, scenes, options).success);
}

TEST(RigCalibration, InvalidSdkBoardAndPlaneOptionsReturnStructuredFailure) {
  const auto data = synthetic(0.0, 0.0, 0.0);
  auto options = quickOptions();
  options.max_plane_points_per_scene = 0;
  EXPECT_FALSE(RigCalibration::solve(data.rig, data.board, data.scenes, options).success);
  options = quickOptions();
  for (const std::array<int, 4>& invalid_ids : {
       std::array<int, 4>{{1, 1, 4, 3}}, std::array<int, 4>{{-1, 2, 4, 3}},
       std::array<int, 4>{{250, 2, 4, 3}}}) {
    BoardModel board = data.board;
    board.marker_ids = invalid_ids;
    EXPECT_NO_THROW({
      const auto result = RigCalibration::solve(data.rig, board, data.scenes, options);
      EXPECT_FALSE(result.success);
      EXPECT_FALSE(result.failure_reason.empty());
    });
  }
}

// Set ORBVI_JOINT_FIXTURE to a JSON/YAML document with camera_config_path,
// scenes [{name, observations [{camera_index, ids, board_points, pixels}],
// lidar_centers, lidar_centers_are_ordered?, initial_T_cam0_board?}], board
// dimensions and solver scales, and expected_T_cam0_lidar (4x4).
// The fixture contains raw image corners and centres, so this checks the full
// initializer and the scalar Cauchy objective against a separately solved fit.
TEST(RigCalibration, OptionalReferenceFixtureMatchesScipy) {
  const char* path = std::getenv("ORBVI_JOINT_FIXTURE");
  if (!path || !*path) GTEST_SKIP() << "Set ORBVI_JOINT_FIXTURE to enable the recorded reference comparison";
  cv::FileStorage fixture(path, cv::FileStorage::READ);
  ASSERT_TRUE(fixture.isOpened());
  std::string config_path;
  fixture["camera_config_path"] >> config_path;
  const CameraRig rig = CameraRig::load(config_path);
  BoardModel board;
  const cv::FileNode board_node = fixture["board"].empty() ? fixture.root() : fixture["board"];
  if (!board_node["marker_size"].empty()) board_node["marker_size"] >> board.marker_size;
  if (!board_node["marker_half_width"].empty()) board_node["marker_half_width"] >> board.marker_half_width;
  if (!board_node["marker_half_height"].empty()) board_node["marker_half_height"] >> board.marker_half_height;
  std::vector<RigScene> scenes;
  for (const auto& node : fixture["scenes"]) {
    RigScene scene;
    node["name"] >> scene.name;
    for (const auto& point : node["lidar_centers"]) scene.lidar_centers.push_back(readPoint3(point));
    if (!node["lidar_centers_are_ordered"].empty()) {
      int ordered = 0;
      node["lidar_centers_are_ordered"] >> ordered;
      scene.lidar_centers_are_ordered = ordered != 0;
    }
    if (!node["initial_T_cam0_board"].empty()) {
      scene.has_initial_board_pose = true;
      scene.initial_T_cam0_board = readTransform(node["initial_T_cam0_board"]);
    }
    for (const auto& observed : node["observations"]) {
      BoardObservation observation;
      observed["camera_index"] >> observation.camera_index;
      observed["ids"] >> observation.ids;
      for (const auto& point : observed["board_points"]) observation.board_points.push_back(readPoint3(point));
      for (const auto& point : observed["pixels"]) {
        std::vector<double> values;
        point >> values;
        ASSERT_EQ(values.size(), 2u);
        observation.pixels.emplace_back(values[0], values[1]);
      }
      scene.observations.push_back(std::move(observation));
    }
    scenes.push_back(std::move(scene));
  }
  RigCalibrationOptions options;
  // Explicitly allow the known board-geometry mismatch in the legacy dataset.
  options.board_pose_options.max_reprojection_rms_px = 2.0;
  const cv::FileNode solver_node = fixture["solver"];
  if (!solver_node["sigma_pixel_px"].empty()) solver_node["sigma_pixel_px"] >> options.sigma_pixel_px;
  if (!solver_node["sigma_center_m"].empty()) solver_node["sigma_center_m"] >> options.sigma_center_m;
  const auto result = RigCalibration::solve(rig, board, scenes, options);
  ASSERT_TRUE(result.success) << result.failure_reason;
  const Eigen::Isometry3d expected = readTransform(fixture["expected_T_cam0_lidar"]);
  RecordProperty("reference_rotation_error_deg", rotationError(result.T_cam0_lidar, expected));
  RecordProperty("reference_translation_error_mm", 1000 * (result.T_cam0_lidar.translation() - expected.translation()).norm());
  RecordProperty("reference_loo_max_rotation_deg", result.leave_one_out_max_rotation_deg);
  RecordProperty("reference_loo_max_translation_mm", 1000 * result.leave_one_out_max_translation_m);
  EXPECT_LT(rotationError(result.T_cam0_lidar, expected), 0.01);
  EXPECT_LT((result.T_cam0_lidar.translation() - expected.translation()).norm(), 0.0005);
  ASSERT_TRUE(result.leave_one_out_valid);
  EXPECT_LE(result.leave_one_out_max_rotation_deg, 0.11);
  EXPECT_LE(result.leave_one_out_max_translation_m, 0.002);
  const cv::FileNode expected_validation = fixture["expected_leave_one_out"];
  if (!expected_validation.empty()) {
    ASSERT_EQ(expected_validation.size(), result.leave_one_out.size());
    for (const auto& expected_entry : expected_validation) {
      std::string name;
      double rotation_deg = 0, translation_m = 0;
      expected_entry["omitted_scene"] >> name;
      expected_entry["rotation_change_deg"] >> rotation_deg;
      expected_entry["translation_change_m"] >> translation_m;
      const auto actual = std::find_if(result.leave_one_out.begin(), result.leave_one_out.end(),
          [&](const orbvi::LeaveOneOutResult& entry) { return entry.omitted_scene == name; });
      ASSERT_NE(actual, result.leave_one_out.end());
      ASSERT_TRUE(actual->success);
      EXPECT_NEAR(actual->rotation_change_deg, rotation_deg, 0.001) << name;
      EXPECT_NEAR(actual->translation_change_m, translation_m, 0.00005) << name;
    }
  }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
