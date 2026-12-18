/*
Developer: Chunran Zheng <zhengcr@connect.hku.hk>
This file is subject to the terms and conditions outlined in LICENSE.
*/
#include "qr_detect.hpp"
#include "lidar_detect.hpp"
#include "data_preprocess.hpp"
#include "orbvi/calibration_io.h"
#include "fast_calib_platform.h"

#ifdef FAST_CALIB_WITH_ROS
using ParamSource = ros::NodeHandle;
#else
using ParamSource = JsonParamSource;
#endif

namespace {
orbvi::ResidualStatistics summarize(const std::vector<double>& values) {
  orbvi::ResidualStatistics result;
  result.count = values.size();
  for (double value : values) {
    result.mean += value;
    result.rms += value * value;
    result.max = std::max(result.max, value);
  }
  if (!values.empty()) {
    result.mean /= values.size();
    result.rms = std::sqrt(result.rms / values.size());
  }
  return result;
}
}

int runFastCalib(ParamSource& nh) {
  std::string output_root, serial_number, run_directory;
  nh.param("output_path", output_root, std::string("/tmp/fast_calib_output"));
  nh.param("serial_number", serial_number, std::string(""));
  orbvi::CalibrationInput input;
  orbvi::RigCalibrationResult result;
  std::vector<orbvi::QualityMetric> metrics;
  orbvi::ExitCode active_code = orbvi::ExitCode::Output;
  std::string active_step = "output_directory";
  auto report = [&](orbvi::ExitCode code, const std::string& reason) {
    if (!reason.empty()) ROS_ERROR_STREAM("[Main] " << reason);
    if (!run_directory.empty()) {
      try {
        orbvi::writeCalibrationReport(run_directory, input, result, metrics, code, reason, false);
      } catch (const std::exception& error) {
        ROS_ERROR_STREAM("[Output] Cannot write report: " << error.what());
        return static_cast<int>(orbvi::ExitCode::Output);
      }
    }
    return static_cast<int>(code);
  };
  auto fail = [&](orbvi::ExitCode code, const std::string& step, double value,
                  double threshold, const std::string& reason) {
    metrics.push_back({step, std::isfinite(value) ? value : 0.0, threshold, false, reason});
    return report(code, reason);
  };

  try {
    std::string directory_error;
    if (!ensureDirectoryTree(output_root, directory_error)) {
      ROS_ERROR_STREAM("[Output] " << directory_error);
      return static_cast<int>(orbvi::ExitCode::Output);
    }
    run_directory = orbvi::createRunDirectory(output_root, serial_number);
    ROS_INFO_STREAM("[Output] This run: " << run_directory);
    active_code = orbvi::ExitCode::Input;
    active_step = "configuration";
    Params params = loadParameters(nh);
    params.output_path = run_directory;
    input.camera_config_path = std::filesystem::absolute(params.camera_config_path).lexically_normal().string();
    const orbvi::CameraRig rig = loadCameraCalibration(nh, params);
    input.camera_config_path = params.camera_config_path;
    input.max_incidence_deg = params.max_incidence_deg;
    input.board = params.boardModel();
    input.options.board_pose_options.min_markers = params.min_detected_markers;
    input.options.board_pose_options.cauchy_scale_px = params.board_cauchy_scale_px;
    input.options.board_pose_options.max_reprojection_rms_px = params.max_board_reproj_rms_px;
    input.options.max_plane_points_per_scene = params.max_plane_points_per_scene;
    input.thresholds.max_center_rms_m = params.max_single_center_rmse_m;
    metrics.push_back({"configuration", 1, 1, true, ""});

    active_step = "input";
    DataPreprocessPtr data(new DataPreprocess(params));
    cv::Mat image = data->img_input_;
    const auto cloud = data->cloud_input_;
    if (image.empty()) return fail(orbvi::ExitCode::Input, "image", 0, 1,
                                  "Cannot read input image: " + params.image_path);
    if (image.type() != CV_8UC1 && image.type() != CV_8UC3 && image.type() != CV_8UC4) {
      return fail(orbvi::ExitCode::Input, "image_type", image.type(), CV_8UC3,
                  "Input image must be 8-bit grayscale, BGR or BGRA");
    }
    std::string camera_error;
    if (!validateCameraCalibrationForImage(params, image.cols, image.rows, camera_error)) {
      return fail(orbvi::ExitCode::Input, "image_resolution", 0, 1, camera_error);
    }
    metrics.push_back({"image_resolution", 1, 1, true, ""});
    if (!cloud || cloud->empty()) return fail(orbvi::ExitCode::Input, "lidar_input_points", 0, 1,
        "Input point cloud is empty; check bag_path and lidar_topic");
    if (data->lidar_type_ == LiDARType::Unknown) return fail(orbvi::ExitCode::Input, "lidar_message_type", 0, 1,
        "Unsupported or missing LiDAR message type on " + params.lidar_topic);
    metrics.push_back({"lidar_input_points", static_cast<double>(cloud->size()), 1, true, ""});

    active_code = orbvi::ExitCode::CameraQuality;
    active_step = "board_pose";
#ifdef FAST_CALIB_WITH_ROS
    QRDetectPtr qr(new QRDetect(nh, params));
#else
    QRDetectPtr qr(new QRDetect(params));
#endif
    pcl::PointCloud<pcl::PointXYZ>::Ptr camera_centers(new pcl::PointCloud<pcl::PointXYZ>);
    qr->detect_qr(image, camera_centers);
    metrics.push_back({"board_marker_count", static_cast<double>(qr->observation_.ids.size()),
                        static_cast<double>(params.min_detected_markers),
                        qr->observation_.ids.size() >= static_cast<std::size_t>(params.min_detected_markers), ""});
    if (!qr->pose_result_.success || camera_centers->size() != TARGET_NUM_CIRCLES) {
      return fail(orbvi::ExitCode::CameraQuality, "board_reprojection_rms_px", qr->pose_result_.rms_px,
                  params.max_board_reproj_rms_px,
                  qr->failure_reason_.empty() ? "Camera did not produce four board-slot centers" : qr->failure_reason_);
    }
    metrics.push_back({"board_reprojection_rms_px", qr->pose_result_.rms_px,
                        params.max_board_reproj_rms_px, true, ""});

    active_code = orbvi::ExitCode::LidarQuality;
    active_step = "annulus_detection";
#ifdef FAST_CALIB_WITH_ROS
    LidarDetectPtr lidar(new LidarDetect(nh, params));
#else
    LidarDetectPtr lidar(new LidarDetect(params));
#endif
    pcl::PointCloud<pcl::PointXYZ>::Ptr unordered_lidar(new pcl::PointCloud<pcl::PointXYZ>);
    if (data->lidar_type_ == LiDARType::Solid) lidar->detect_solid_lidar(cloud, unordered_lidar);
    else lidar->detect_mech_lidar(cloud, unordered_lidar);
    if (unordered_lidar->size() != TARGET_NUM_CIRCLES) {
      return fail(orbvi::ExitCode::LidarQuality, "lidar_center_count", unordered_lidar->size(), 4,
                  "Annulus frontend did not find four geometry-consistent centers");
    }
    metrics.push_back({"lidar_center_count", 4, 4, true, ""});

    active_code = orbvi::ExitCode::Solver;
    active_step = "center_order";
    std::array<Eigen::Vector3d, 4> lidar_points, target_points;
    for (int slot = 0; slot < 4; ++slot) {
      const auto& p = unordered_lidar->points[slot];
      const auto& q = camera_centers->points[slot];
      lidar_points[slot] = Eigen::Vector3d(p.x, p.y, p.z);
      target_points[slot] = Eigen::Vector3d(q.x, q.y, q.z);
    }
    const auto order = orbvi::chooseBestLidarCenterOrder(lidar_points, target_points);
    if (!order.success) return fail(orbvi::ExitCode::Solver, "center_order", 0, 1, order.failure_reason);
    if (order.rmse_m > params.max_single_center_rmse_m) {
      return fail(orbvi::ExitCode::Quality, "center_rmse_m", order.rmse_m,
                  params.max_single_center_rmse_m, "Single-scene center alignment exceeds RMSE threshold");
    }
    metrics.push_back({"center_rmse_m", order.rmse_m, params.max_single_center_rmse_m, true, ""});
    const Eigen::Matrix4f transformation = order.T_target_lidar.matrix().cast<float>();
    pcl::PointCloud<pcl::PointXYZ>::Ptr ordered_lidar(new pcl::PointCloud<pcl::PointXYZ>);
    for (int slot = 0; slot < 4; ++slot) ordered_lidar->push_back(unordered_lidar->points[order.order[slot]]);
    validateTargetGeometry(camera_centers, params.delta_width_circles, params.delta_height_circles, "Camera");
    validateTargetGeometry(ordered_lidar, params.delta_width_circles, params.delta_height_circles, "LiDAR");

    orbvi::RigScene scene;
    scene.name = std::filesystem::path(params.image_path).stem().string();
    scene.observations.push_back(qr->observation_);
    scene.lidar_centers_are_ordered = true;
    for (int slot = 0; slot < 4; ++slot) scene.lidar_centers.push_back(lidar_points[order.order[slot]]);
    scene.has_initial_board_pose = true;
    scene.initial_T_cam0_board = rig.at(params.camera_index).T_cam0_cam * qr->pose_result_.T_camera_board;
    // getPlaneCloud contains original LiDAR-frame inliers. The frontend writes
    // its flattened Z=0 coordinates into getAlignedCloud, which is not exported.
    std::vector<Eigen::Vector3d> finite_plane;
    for (const auto& p : *lidar->getPlaneCloud()) {
      Eigen::Vector3d point(p.x, p.y, p.z);
      if (point.allFinite()) finite_plane.push_back(point);
    }
    if (finite_plane.empty()) return fail(orbvi::ExitCode::LidarQuality, "plane_inliers", 0, 1,
                                          "No finite original-frame plane inliers available for scene export");
    const std::size_t sampled = std::min(finite_plane.size(), static_cast<std::size_t>(params.max_plane_points_per_scene));
    for (std::size_t i = 0; i < sampled; ++i) scene.lidar_plane_points.push_back(finite_plane[i * finite_plane.size() / sampled]);
    metrics.push_back({"plane_inliers", static_cast<double>(finite_plane.size()), 1, true, ""});
    input.scenes.push_back(scene);

    active_code = orbvi::ExitCode::Output;
    active_step = "output";
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored(new pcl::PointCloud<pcl::PointXYZRGB>);
    projectPointCloudToImage(cloud, transformation, params.camera_model, image, colored);
    if (!saveTargetHoleCenters(ordered_lidar, camera_centers, params) ||
        !saveCalibrationResults(params, transformation, colored, qr->imageCopy_)) {
      return fail(orbvi::ExitCode::Output, "output_files", 0, 1, "Failed to save single-scene calibration files");
    }
    orbvi::writeSceneInput(run_directory + "/scene.json", input);
    metrics.push_back({"scene_export", 1, 1, true, ""});

    result.success = true;
    result.solver_summary = "Single-scene center initializer; scene.json is input to the joint rig_calib solver";
    result.T_cam0_lidar = rig.at(params.camera_index).T_cam0_cam * order.T_target_lidar;
    result.T_cam0_imu = result.T_cam0_lidar * orbvi::RigCalibration::nominalTImuLidar().inverse();
    for (const auto& camera : rig.cameras) {
      result.T_camera_lidar[camera.first] = camera.second.T_cam0_cam.inverse() * result.T_cam0_lidar;
      result.T_camera_imu[camera.first] = camera.second.T_cam0_cam.inverse() * result.T_cam0_imu;
    }
    orbvi::RigSceneStatistics scene_stats;
    scene_stats.name = scene.name;
    scene_stats.T_cam0_board = scene.initial_T_cam0_board;
    scene_stats.lidar_center_order = order.order;
    scene_stats.plane_input_count = finite_plane.size();
    std::vector<double> center_errors, plane_errors, pixel_errors;
    for (int slot = 0; slot < 4; ++slot) center_errors.push_back(
        (order.T_target_lidar * scene.lidar_centers[slot] - target_points[slot]).norm());
    const Eigen::Vector3d normal = scene.initial_T_cam0_board.linear().col(2);
    for (const auto& point : scene.lidar_plane_points) plane_errors.push_back(std::abs(
        normal.dot(result.T_cam0_lidar * point - scene.initial_T_cam0_board.translation())));
    for (std::size_t i = 0; i < qr->observation_.pixels.size(); ++i) {
      Eigen::Vector2d pixel;
      if (params.camera_model.project(qr->pose_result_.T_camera_board * qr->observation_.board_points[i], pixel)) {
        pixel_errors.push_back((pixel - qr->observation_.pixels[i]).norm());
      }
    }
    scene_stats.center_m = summarize(center_errors);
    scene_stats.plane_m = summarize(plane_errors);
    scene_stats.reprojection_px[params.camera_index] = summarize(pixel_errors);
    result.camera_reprojection_px = scene_stats.reprojection_px;
    result.scenes.push_back(scene_stats);
    const int status = report(orbvi::ExitCode::Success, "");
    if (status != 0 || !params.publish_debug) return status;

    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned(new pcl::PointCloud<pcl::PointXYZ>);
    alignPointCloud(ordered_lidar, aligned, transformation);
#ifndef FAST_CALIB_WITH_ROS
    // Without ROS the debug topics become PCD files beside report.json.
    const std::filesystem::path debug_dir = std::filesystem::path(run_directory) / "debug";
    std::filesystem::create_directories(debug_dir);
    auto save = [&](const auto& points, const std::string& name) {
      if (points && !points->empty()) pcl::io::savePCDFileBinary((debug_dir / (name + ".pcd")).string(), *points);
    };
    save(camera_centers, "qr_cloud");
    save(ordered_lidar, "center_cloud");
    save(lidar->getFilteredCloud(), "filtered_cloud");
    save(lidar->getPlaneCloud(), "plane_cloud");
    save(lidar->getAnnulusOriginalCloud(), "annulus_cloud");
    save(lidar->getBoundaryOriginalCloud(), "boundary_cloud");
    save(lidar->getAlignedCloud(), "aligned_cloud");
    save(lidar->getEdgeCloud(), "edge_cloud");
    save(lidar->getCenterZ0Cloud(), "center_z0_cloud");
    save(aligned, "aligned_lidar_centers");
    save(colored, "colored_cloud");
    ROS_INFO_STREAM("[Output] Debug clouds: " << debug_dir.string());
    return status;
#else
    ros::Publisher color_pub = nh.advertise<sensor_msgs::PointCloud2>("colored_cloud", 1);
    ros::Publisher aligned_pub = nh.advertise<sensor_msgs::PointCloud2>("aligned_lidar_centers", 1);
    ros::Rate rate(1);
    while (ros::ok()) {
      auto publish = [](const auto& points, ros::Publisher& publisher, const std::string& frame) {
        sensor_msgs::PointCloud2 message;
        pcl::toROSMsg(*points, message);
        message.header.stamp = ros::Time::now();
        message.header.frame_id = frame;
        publisher.publish(message);
      };
      publish(camera_centers, qr->qr_pub_, params.camera_name);
      publish(ordered_lidar, lidar->center_pub_, "lidar");
      publish(lidar->getFilteredCloud(), lidar->filtered_pub_, "lidar");
      publish(lidar->getPlaneCloud(), lidar->plane_pub_, "lidar");
      publish(lidar->getAnnulusOriginalCloud(), lidar->annulus_pub_, "lidar");
      publish(lidar->getBoundaryOriginalCloud(), lidar->boundary_pub_, "lidar");
      publish(lidar->getAlignedCloud(), lidar->aligned_pub_, "board_aligned");
      publish(lidar->getEdgeCloud(), lidar->edge_pub_, "board_aligned");
      publish(lidar->getCenterZ0Cloud(), lidar->center_z0_pub_, "board_aligned");
      publish(aligned, aligned_pub, params.camera_name);
      publish(colored, color_pub, params.camera_name);
      ros::spinOnce();
      rate.sleep();
    }
    return status;
#endif
  } catch (const std::exception& error) {
    return fail(active_code, active_step, 0, 1, error.what());
  }
}

int main(int argc, char** argv) {
#ifdef FAST_CALIB_WITH_ROS
  ros::init(argc, argv, "fast_calib");
  ros::NodeHandle nh;
  return runFastCalib(nh);
#else
  // ROS-free entry: the same parameter names as the ROS node, read from one
  // JSON/YAML object. Exit codes and output files are unchanged.
  if (argc != 3 || std::string(argv[1]) != "--params") {
    std::cerr << "usage: " << argv[0] << " --params <params.json>" << std::endl;
    return static_cast<int>(orbvi::ExitCode::Input);
  }
  try {
    JsonParamSource params(argv[2]);
    return runFastCalib(params);
  } catch (const std::exception& error) {
    ROS_ERROR_STREAM("[Config] " << error.what());
    return static_cast<int>(orbvi::ExitCode::Input);
  }
#endif
}
