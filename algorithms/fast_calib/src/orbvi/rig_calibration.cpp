#include "orbvi/rig_calibration.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <utility>

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <Eigen/SVD>

namespace orbvi {
namespace {
constexpr double kRadToDeg = 57.2957795130823208768;
using Pose = std::array<double, 6>;

bool finiteRigid(const Eigen::Isometry3d& transform) {
  return transform.matrix().allFinite() &&
      (transform.linear().transpose() * transform.linear() -
       Eigen::Matrix3d::Identity()).norm() < 1e-6 &&
      std::abs(transform.linear().determinant() - 1.0) < 1e-6 &&
      (transform.matrix().row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() < 1e-9;
}

Pose poseVector(const Eigen::Isometry3d& transform) {
  const Eigen::AngleAxisd aa(transform.linear());
  const Eigen::Vector3d rotation = aa.angle() * aa.axis();
  return {{rotation.x(), rotation.y(), rotation.z(),
           transform.translation().x(), transform.translation().y(),
           transform.translation().z()}};
}

Eigen::Isometry3d poseTransform(const Pose& pose) {
  const Eigen::Vector3d aa(pose[0], pose[1], pose[2]);
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  if (aa.norm() > 1e-15)
    transform.linear() = Eigen::AngleAxisd(aa.norm(), aa.normalized()).toRotationMatrix();
  transform.translation() = Eigen::Vector3d(pose[3], pose[4], pose[5]);
  return transform;
}

bool kabsch(const std::vector<Eigen::Vector3d>& source,
            const std::vector<Eigen::Vector3d>& target,
            Eigen::Isometry3d& transform) {
  if (source.size() != target.size() || source.size() < 3) return false;
  Eigen::Vector3d source_mean = Eigen::Vector3d::Zero();
  Eigen::Vector3d target_mean = Eigen::Vector3d::Zero();
  for (std::size_t i = 0; i < source.size(); ++i) {
    if (!source[i].allFinite() || !target[i].allFinite()) return false;
    source_mean += source[i];
    target_mean += target[i];
  }
  source_mean /= static_cast<double>(source.size());
  target_mean /= static_cast<double>(target.size());
  Eigen::Matrix3d cross = Eigen::Matrix3d::Zero();
  for (std::size_t i = 0; i < source.size(); ++i)
    cross += (source[i] - source_mean) * (target[i] - target_mean).transpose();
  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(cross, Eigen::ComputeFullU | Eigen::ComputeFullV);
  if (svd.singularValues()[0] <= 1e-15 ||
      svd.singularValues()[1] <= 1e-10 * svd.singularValues()[0]) return false;
  Eigen::Matrix3d correction = Eigen::Matrix3d::Identity();
  correction(2, 2) = (svd.matrixV() * svd.matrixU().transpose()).determinant() < 0 ? -1 : 1;
  transform = Eigen::Isometry3d::Identity();
  transform.linear() = svd.matrixV() * correction * svd.matrixU().transpose();
  transform.translation() = target_mean - transform.linear() * source_mean;
  return finiteRigid(transform);
}

template <typename T>
void transformPoint(const T* pose, const Eigen::Vector3d& point, T* transformed) {
  const T input[3] = {T(point.x()), T(point.y()), T(point.z())};
  ceres::AngleAxisRotatePoint(pose, input, transformed);
  for (int i = 0; i < 3; ++i) transformed[i] += pose[3 + i];
}

struct PixelResidual {
  TSCamera camera;
  Eigen::Isometry3d T_camera_cam0;
  Eigen::Vector3d point;
  Eigen::Vector2d measured;
  int component;
  double sigma;

  template <typename T>
  bool operator()(const T* board_pose, T* residual) const {
    T point_cam0[3];
    transformPoint(board_pose, point, point_cam0);
    T point_camera[3];
    for (int row = 0; row < 3; ++row) {
      point_camera[row] = T(T_camera_cam0.translation()[row]);
      for (int col = 0; col < 3; ++col)
        point_camera[row] += T(T_camera_cam0.linear()(row, col)) * point_cam0[col];
    }
    T pixel[2];
    if (!camera.project(point_camera, pixel)) return false;
    residual[0] = (pixel[component] - T(measured[component])) / T(sigma);
    return true;
  }
};

struct CenterResidual {
  Eigen::Vector3d lidar;
  Eigen::Vector3d board;
  int component;
  double sigma;
  template <typename T>
  bool operator()(const T* lidar_pose, const T* board_pose, T* residual) const {
    T a[3], b[3];
    transformPoint(lidar_pose, lidar, a);
    transformPoint(board_pose, board, b);
    residual[0] = (a[component] - b[component]) / T(sigma);
    return true;
  }
};

struct PlaneResidual {
  Eigen::Vector3d lidar;
  double sigma;
  template <typename T>
  bool operator()(const T* lidar_pose, const T* board_pose, T* residual) const {
    T point[3];
    transformPoint(lidar_pose, lidar, point);
    const T z_axis[3] = {T(0), T(0), T(1)};
    T normal[3];
    ceres::AngleAxisRotatePoint(board_pose, z_axis, normal);
    residual[0] = T(0);
    for (int i = 0; i < 3; ++i)
      residual[0] += normal[i] * (point[i] - board_pose[3 + i]);
    residual[0] /= T(sigma);
    return true;
  }
};

struct PreparedScene {
  const RigScene* input = nullptr;
  Eigen::Isometry3d initial_board = Eigen::Isometry3d::Identity();
  std::array<int, 4> order{{0, 1, 2, 3}};
  std::array<Eigen::Vector3d, 4> centers;
  std::vector<Eigen::Vector3d> plane_points;
};

ResidualStatistics statistics(const std::vector<double>& errors) {
  ResidualStatistics result;
  result.count = errors.size();
  if (errors.empty()) return result;
  double squared_sum = 0;
  for (const double error : errors) {
    result.mean += error;
    squared_sum += error * error;
    result.max = std::max(result.max, error);
  }
  result.mean /= static_cast<double>(errors.size());
  result.rms = std::sqrt(squared_sum / static_cast<double>(errors.size()));
  return result;
}

bool validOptions(const RigCalibrationOptions& options) {
  const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
  return positive(options.sigma_pixel_px) && positive(options.sigma_center_m) &&
      positive(options.sigma_plane_m) && positive(options.cauchy_scale) &&
      options.max_iterations > 0 && options.num_threads > 0 &&
      options.max_plane_points_per_scene > 0 &&
      positive(options.board_pose_options.max_reprojection_rms_px) &&
      positive(options.board_pose_options.cauchy_scale_px) &&
      options.board_pose_options.min_markers >= 1 &&
      options.board_pose_options.min_markers <= 4 &&
      (!options.has_T_imu_lidar || isRigidTransform(options.T_imu_lidar));
}

bool prepare(const CameraRig& rig, const BoardModel& board,
             const std::vector<RigScene>& input,
             const RigCalibrationOptions& options,
             std::vector<PreparedScene>& scenes, std::string& error) {
  if (input.empty()) { error = "No scenes were supplied"; return false; }
  if (rig.cameras.empty()) { error = "The camera rig is empty"; return false; }
  if (!validOptions(options)) { error = "Noise scales, Cauchy scales, quality gate, plane sample count, iterations and thread counts must be positive and finite, marker count must be in [1,4], and T_imu_lidar must be rigid"; return false; }
  if (!(board.marker_size > 0) || !(board.center_width > 0) ||
      !(board.center_height > 0) || !(board.marker_half_width > 0) ||
      !(board.marker_half_height > 0) ||
      !std::isfinite(board.marker_size + board.center_width + board.center_height +
                     board.marker_half_width + board.marker_half_height)) {
    error = "The board dimensions must be positive and finite"; return false;
  }
  const std::set<int> board_ids(board.marker_ids.begin(), board.marker_ids.end());
  if (board_ids.size() != 4 || *board_ids.begin() < 0 || *board_ids.rbegin() >= 250) {
    error = "Board marker IDs must be unique and in DICT_6X6_250"; return false;
  }
  for (const auto& entry : rig.cameras) {
    if (!finiteRigid(entry.second.T_cam0_cam)) {
      error = "Camera " + std::to_string(entry.first) + " has an invalid rig transform"; return false;
    }
  }
  const auto board_centers = board.centers();
  std::set<std::string> names;
  for (const RigScene& source : input) {
    const std::string prefix = "Scene '" + source.name + "': ";
    if (source.name.empty() || !names.insert(source.name).second) {
      error = "Every scene must have a unique nonempty name"; return false;
    }
    if (source.lidar_centers.size() != 4 || source.observations.empty() ||
        source.observations.size() > rig.cameras.size()) {
      error = prefix + "exactly four LiDAR centres and one observation for each of one or more rig cameras are required"; return false;
    }
    PreparedScene scene;
    scene.input = &source;
    std::array<Eigen::Vector3d, 4> unordered;
    for (int k = 0; k < 4; ++k) {
      if (!source.lidar_centers[k].allFinite()) { error = prefix + "nonfinite LiDAR centre"; return false; }
      unordered[k] = source.lidar_centers[k];
    }
    bool initialized = source.has_initial_board_pose;
    if (initialized) {
      if (!finiteRigid(source.initial_T_cam0_board)) { error = prefix + "invalid initial board pose"; return false; }
      scene.initial_board = source.initial_T_cam0_board;
    }
    double best_board_rms = std::numeric_limits<double>::infinity();
    std::set<int> observed_cameras;
    for (const BoardObservation& observation : source.observations) {
      if (!observed_cameras.insert(observation.camera_index).second) {
        error = prefix + "duplicate camera observation"; return false;
      }
      const auto found = rig.cameras.find(observation.camera_index);
      if (found == rig.cameras.end()) { error = prefix + "unknown camera index " + std::to_string(observation.camera_index); return false; }
      if (observation.ids.empty() || observation.ids.size() > 4 ||
          observation.board_points.size() != observation.pixels.size() ||
          observation.pixels.size() != 4 * observation.ids.size()) {
        error = prefix + "each configured marker needs exactly four matching board points and pixels"; return false;
      }
      std::set<int> observed_ids;
      for (std::size_t marker = 0; marker < observation.ids.size(); ++marker) {
        const int id = observation.ids[marker];
        if (board_ids.count(id) == 0 || !observed_ids.insert(id).second) {
          error = prefix + "marker IDs must be unique and belong to the configured board"; return false;
        }
        const auto expected = board.cornersForId(id);
        for (int corner = 0; corner < 4; ++corner) {
          const auto& point = observation.board_points[4 * marker + corner];
          if (!point.allFinite() || (point - expected[corner]).norm() > 1e-9) {
            error = prefix + "observation board points do not match the configured marker ID, dimensions or corner order";
            return false;
          }
        }
      }
      for (std::size_t k = 0; k < observation.pixels.size(); ++k) {
        Eigen::Vector3d bearing;
        if (!observation.board_points[k].allFinite() ||
            std::abs(observation.board_points[k].z()) > 1e-8 ||
            !observation.pixels[k].allFinite() ||
            !found->second.model.unproject(observation.pixels[k], bearing)) {
          error = prefix + "invalid board point or pixel outside the camera domain"; return false;
        }
      }
      BoardPoseOptions initialization_options = options.board_pose_options;
      initialization_options.compute_single_marker = false;
      const BoardPoseResult pose = BoardPose::estimate(found->second.model, observation, initialization_options);
      if (!pose.success) {
        error = prefix + "camera " + std::to_string(observation.camera_index) +
                " board quality check failed: " + pose.failure_reason;
        return false;
      }
      if (!source.has_initial_board_pose) {
        if (pose.rms_px < best_board_rms) {
          scene.initial_board = found->second.T_cam0_cam * pose.T_camera_board;
          best_board_rms = pose.rms_px;
          initialized = true;
        }
      }
    }
    if (!initialized) { error = prefix + "board initialization failed"; return false; }
    if (source.lidar_centers_are_ordered) {
      scene.centers = unordered;
      // Still reject collapsed/collinear observations rather than attempting
      // to solve a rank-deficient calibration problem.
      Eigen::Isometry3d check;
      if (!kabsch(std::vector<Eigen::Vector3d>(unordered.begin(), unordered.end()),
                  std::vector<Eigen::Vector3d>(board_centers.begin(), board_centers.end()), check)) {
        error = prefix + "degenerate LiDAR centre geometry"; return false;
      }
    } else {
      // Score translations in the observing camera, as the reference does;
      // this also works when the board or the whole camera rig is inverted.
      const int reference_camera = source.observations.front().camera_index;
      const Eigen::Isometry3d T_camera_board = rig.at(reference_camera).T_cam0_cam.inverse() * scene.initial_board;
      std::array<Eigen::Vector3d, 4> target;
      for (int k = 0; k < 4; ++k) target[k] = T_camera_board * board_centers[k];
      const CenterOrderResult ordered = chooseBestLidarCenterOrder(unordered, target);
      if (!ordered.success) { error = prefix + ordered.failure_reason; return false; }
      scene.order = ordered.order;
      for (int k = 0; k < 4; ++k) scene.centers[k] = unordered[scene.order[k]];
    }
    for (const auto& point : source.lidar_plane_points) {
      if (!point.allFinite()) { error = prefix + "nonfinite board-plane point"; return false; }
    }
    const std::size_t retained = std::min(source.lidar_plane_points.size(), options.max_plane_points_per_scene);
    scene.plane_points.reserve(retained);
    // Deterministic, uniformly spaced sample; SDK/front-end input need not
    // change order or own a random-number generator to reproduce a run.
    for (std::size_t k = 0; k < retained; ++k)
      scene.plane_points.push_back(source.lidar_plane_points[k * source.lidar_plane_points.size() / retained]);
    scenes.push_back(std::move(scene));
  }
  return true;
}

struct CoreResult {
  bool success = false;
  std::string summary;
  Eigen::Isometry3d lidar = Eigen::Isometry3d::Identity();
  std::vector<Eigen::Isometry3d> boards;
  bool covariance_valid = false;
  Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
};

CoreResult solveCore(const CameraRig& rig, const BoardModel& board,
                     const std::vector<PreparedScene>& scenes,
                     const Eigen::Isometry3d& initial_lidar,
                     const RigCalibrationOptions& options, bool covariance) {
  CoreResult result;
  Pose lidar_pose = poseVector(initial_lidar);
  std::vector<Pose> board_poses;
  board_poses.reserve(scenes.size());
  for (const auto& scene : scenes) board_poses.push_back(poseVector(scene.initial_board));
  ceres::Problem problem;
  auto* loss = new ceres::CauchyLoss(options.cauchy_scale);
  const auto board_centers = board.centers();
  for (std::size_t s = 0; s < scenes.size(); ++s) {
    const auto& scene = scenes[s];
    for (const auto& observation : scene.input->observations) {
      const auto& camera = rig.at(observation.camera_index);
      for (std::size_t k = 0; k < observation.pixels.size(); ++k) {
        for (int component = 0; component < 2; ++component) {
          auto* residual = new PixelResidual{camera.model, camera.T_cam0_cam.inverse(),
              observation.board_points[k], observation.pixels[k], component, options.sigma_pixel_px};
          problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PixelResidual, 1, 6>(residual),
                                   loss, board_poses[s].data());
        }
      }
    }
    for (int k = 0; k < 4; ++k) {
      for (int component = 0; component < 3; ++component) {
        auto* residual = new CenterResidual{scene.centers[k], board_centers[k], component, options.sigma_center_m};
        problem.AddResidualBlock(new ceres::AutoDiffCostFunction<CenterResidual, 1, 6, 6>(residual),
                                 loss, lidar_pose.data(), board_poses[s].data());
      }
    }
    for (const auto& point : scene.plane_points) {
      auto* residual = new PlaneResidual{point, options.sigma_plane_m};
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PlaneResidual, 1, 6, 6>(residual),
                               loss, lidar_pose.data(), board_poses[s].data());
    }
  }
  ceres::Solver::Options solver;
  solver.max_num_iterations = options.max_iterations;
  solver.num_threads = options.num_threads;
  solver.linear_solver_type = ceres::DENSE_QR;
  solver.function_tolerance = 1e-12;
  solver.gradient_tolerance = 1e-12;
  solver.parameter_tolerance = 1e-12;
  ceres::Solver::Summary summary;
  ceres::Solve(solver, &problem, &summary);
  result.summary = summary.BriefReport();
  result.success = summary.IsSolutionUsable() &&
      summary.termination_type == ceres::CONVERGENCE && std::isfinite(summary.final_cost);
  if (!result.success) return result;
  result.lidar = poseTransform(lidar_pose);
  for (const auto& pose : board_poses) result.boards.push_back(poseTransform(pose));
  if (!finiteRigid(result.lidar)) { result.success = false; return result; }
  if (covariance) {
    ceres::Covariance::Options covariance_options;
    covariance_options.algorithm_type = ceres::DENSE_SVD;
    covariance_options.num_threads = options.num_threads;
    covariance_options.min_reciprocal_condition_number = 1e-14;
    covariance_options.null_space_rank = 0;
    ceres::Covariance estimate(covariance_options);
    const std::vector<std::pair<const double*, const double*>> blocks{{lidar_pose.data(), lidar_pose.data()}};
    double values[36];
    if (estimate.Compute(blocks, &problem) &&
        estimate.GetCovarianceBlock(lidar_pose.data(), lidar_pose.data(), values)) {
      const Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> mapped(values);
      if (mapped.allFinite() && (mapped.diagonal().array() >= 0).all()) {
        result.covariance = mapped;
        result.covariance_valid = true;
      }
    }
  }
  return result;
}
}  // namespace

CenterOrderResult chooseBestLidarCenterOrder(
    const std::array<Eigen::Vector3d, 4>& lidar_centers,
    const std::array<Eigen::Vector3d, 4>& target_centers) {
  CenterOrderResult result;
  double best_score = std::numeric_limits<double>::infinity();
  std::array<int, 4> order{{0, 1, 2, 3}};
  const std::vector<Eigen::Vector3d> target(target_centers.begin(), target_centers.end());
  do {
    std::vector<Eigen::Vector3d> source;
    for (const int index : order) source.push_back(lidar_centers[index]);
    Eigen::Isometry3d transform;
    if (!kabsch(source, target, transform)) continue;
    double squared_error = 0;
    for (int k = 0; k < 4; ++k) squared_error += (transform * source[k] - target[k]).squaredNorm();
    const double rmse = std::sqrt(squared_error / 4.0);
    const double score = rmse + 0.02 * transform.translation().norm();
    if (score < best_score) {
      result.success = true;
      result.order = order;
      result.T_target_lidar = transform;
      result.rmse_m = rmse;
      result.score = score;
      best_score = score;
    }
  } while (std::next_permutation(order.begin(), order.end()));
  if (!result.success) result.failure_reason = "Nonfinite or degenerate centre geometry";
  return result;
}

bool isRigidTransform(const Eigen::Isometry3d& transform) {
  const Eigen::Matrix4d m = transform.matrix();
  if (!m.allFinite()) return false;
  if ((m.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).cwiseAbs().maxCoeff() > 1e-12) return false;
  const Eigen::Matrix3d r = transform.linear();
  return (r.transpose() * r - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() < 1e-6 &&
         std::abs(r.determinant() - 1.0) < 1e-6;
}

RigCalibrationResult RigCalibration::solve(
    const CameraRig& rig, const BoardModel& board,
    const std::vector<RigScene>& input, const RigCalibrationOptions& options) {
  RigCalibrationResult result;
  std::vector<PreparedScene> scenes;
  if (!prepare(rig, board, input, options, scenes, result.failure_reason)) return result;
  std::vector<Eigen::Vector3d> stacked_lidar, stacked_camera;
  const auto board_centers = board.centers();
  for (const auto& scene : scenes) {
    for (int k = 0; k < 4; ++k) {
      stacked_lidar.push_back(scene.centers[k]);
      stacked_camera.push_back(scene.initial_board * board_centers[k]);
    }
  }
  Eigen::Isometry3d initial_lidar;
  if (!kabsch(stacked_lidar, stacked_camera, initial_lidar)) {
    result.failure_reason = "The stacked LiDAR centres have degenerate geometry"; return result;
  }
  const CoreResult solution = solveCore(rig, board, scenes, initial_lidar, options, options.compute_covariance);
  result.solver_summary = solution.summary;
  if (!solution.success) { result.failure_reason = "Joint optimization failed: " + solution.summary; return result; }
  result.T_cam0_lidar = solution.lidar;
  result.covariance = solution.covariance;
  result.covariance_valid = solution.covariance_valid;
  if (result.covariance_valid) {
    result.rotation_sigma_deg = solution.covariance.diagonal().head<3>().cwiseSqrt() * kRadToDeg;
    result.translation_sigma_m = solution.covariance.diagonal().tail<3>().cwiseSqrt();
  }
  result.imu_valid = options.has_T_imu_lidar;
  if (result.imu_valid) result.T_cam0_imu = solution.lidar * options.T_imu_lidar.inverse();
  for (const auto& camera : rig.cameras) {
    const Eigen::Isometry3d T_camera_cam0 = camera.second.T_cam0_cam.inverse();
    result.T_camera_lidar[camera.first] = T_camera_cam0 * solution.lidar;
    if (result.imu_valid) result.T_camera_imu[camera.first] = T_camera_cam0 * result.T_cam0_imu;
  }
  std::map<int, std::vector<double>> camera_errors;
  for (std::size_t s = 0; s < scenes.size(); ++s) {
    const auto& source = scenes[s];
    RigSceneStatistics stats;
    stats.name = source.input->name;
    stats.T_cam0_board = solution.boards[s];
    stats.lidar_center_order = source.order;
    stats.plane_input_count = source.input->lidar_plane_points.size();
    std::map<int, std::vector<double>> scene_pixel_errors;
    for (const auto& observation : source.input->observations) {
      const auto& camera = rig.at(observation.camera_index);
      const Eigen::Isometry3d T_camera_board = camera.T_cam0_cam.inverse() * solution.boards[s];
      for (std::size_t k = 0; k < observation.pixels.size(); ++k) {
        Eigen::Vector2d pixel;
        if (!camera.model.project(T_camera_board * observation.board_points[k], pixel)) {
          result.failure_reason = "An optimized board point is outside its camera domain";
          return result;
        }
        const double error = (pixel - observation.pixels[k]).norm();
        scene_pixel_errors[observation.camera_index].push_back(error);
        camera_errors[observation.camera_index].push_back(error);
      }
    }
    for (const auto& errors : scene_pixel_errors) stats.reprojection_px[errors.first] = statistics(errors.second);
    std::vector<double> center_errors, plane_errors;
    for (int k = 0; k < 4; ++k)
      center_errors.push_back((solution.lidar * source.centers[k] - solution.boards[s] * board_centers[k]).norm());
    const Eigen::Vector3d normal = solution.boards[s].linear().col(2);
    for (const auto& point : source.plane_points)
      plane_errors.push_back(std::abs(normal.dot(solution.lidar * point - solution.boards[s].translation())));
    stats.center_m = statistics(center_errors);
    stats.plane_m = statistics(plane_errors);
    result.scenes.push_back(std::move(stats));
  }
  for (const auto& errors : camera_errors)
    result.camera_reprojection_px[errors.first] = statistics(errors.second);
  if (options.compute_leave_one_out && scenes.size() > 1) {
    result.leave_one_out_valid = true;
    for (std::size_t omitted = 0; omitted < scenes.size(); ++omitted) {
      std::vector<PreparedScene> subset;
      for (std::size_t k = 0; k < scenes.size(); ++k) if (k != omitted) subset.push_back(scenes[k]);
      const CoreResult validation = solveCore(rig, board, subset, initial_lidar, options, false);
      LeaveOneOutResult entry;
      entry.omitted_scene = scenes[omitted].input->name;
      entry.success = validation.success;
      if (entry.success) {
        entry.rotation_change_deg = Eigen::AngleAxisd(validation.lidar.linear().transpose() * solution.lidar.linear()).angle() * kRadToDeg;
        entry.translation_change_m = (validation.lidar.translation() - solution.lidar.translation()).norm();
        result.leave_one_out_max_rotation_deg = std::max(result.leave_one_out_max_rotation_deg, entry.rotation_change_deg);
        result.leave_one_out_max_translation_m = std::max(result.leave_one_out_max_translation_m, entry.translation_change_m);
      } else {
        entry.failure_reason = validation.summary;
        result.leave_one_out_valid = false;
      }
      result.leave_one_out.push_back(std::move(entry));
    }
  }
  result.success = true;
  return result;
}

}  // namespace orbvi
