/* 
Developer: Chunran Zheng <zhengcr@connect.hku.hk>

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef COMMON_LIB_H
#define COMMON_LIB_H
#define PCL_NO_PRECOMPILE

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/passthrough.h>
#ifdef FAST_CALIB_WITH_ROS
#include <pcl_ros/point_cloud.h>
#include <pcl_ros/filters/passthrough.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf/tf.h>
#endif
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/features/boundary.h>
#include <pcl/features/normal_3d.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/registration/transformation_estimation_svd.h>
#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdint>
#include <cmath>
#include <cstring>
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <regex>
#include <set>
#include <stdexcept>
#include "fast_calib_platform.h"
#include <opencv2/opencv.hpp>
#include <sstream>
#include <system_error>
#include "color.h"
#include "orbvi/board_pose.h"
#include "orbvi/camera_rig.h"

using namespace std;
using namespace cv;
using namespace pcl;

#define TARGET_NUM_CIRCLES 4
#define DEBUG 1
#define GEOMETRY_TOLERANCE 0.08

// ===== 自定义点类型：XYZ + intensity + ring + scan id =====
namespace Common 
{
  struct EIGEN_ALIGN16 Point
  {
    PCL_ADD_POINT4D;
    float intensity = 0.0f;      // LiDAR intensity / reflectivity
    std::uint16_t ring = 0;      // 线号（机械雷达/多线雷达）
    std::uint32_t scan_id = 0;   // 原始 ROS 消息编号，防止不同扫描帧的 ring 点混排
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}
POINT_CLOUD_REGISTER_POINT_STRUCT(Common::Point,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (std::uint16_t, ring, ring)
  (std::uint32_t, scan_id, scan_id)
);

// 参数结构体
struct Params {
  double x_min, x_max, y_min, y_max, z_min, z_max;
  bool use_auto_lidar_roi;
  int camera_width, camera_height;
  orbvi::TSCamera camera_model;
  int camera_index = 0;
  string camera_config_path = "/var/lib/board-calib/camera_config.yaml";
  string camera_name = "auto";
  string camera_topic;
  std::array<int, 4> marker_ids{{1, 2, 4, 3}};
  double max_board_reproj_rms_px = 1.0;
  double max_incidence_deg = 100.0;
  double board_cauchy_scale_px = 1.0;
  double max_single_center_rmse_m = 0.02;
  int max_plane_points_per_scene = 300;
  bool publish_debug = false;
  string serial_number;
  double marker_size, delta_width_qr_center, delta_height_qr_center;
  double delta_width_circles, delta_height_circles, circle_radius, annulus_half_width;
  double board_width, board_height, board_roi_margin, board_roi_depth;
  double auto_roi_voxel_leaf, annulus_voxel_leaf, auto_roi_geometry_max_error;
  int min_detected_markers;
  string image_path;
  string bag_path;
  string lidar_topic;
  string lidar_export_dir;  // ROS-free input: hscalib-b-export-v1 dataset directory
  string lidar_forward_axis;
  string lidar_up_axis;
  string output_path;

  orbvi::BoardModel boardModel() const {
    orbvi::BoardModel model;
    model.marker_size = marker_size;
    model.marker_half_width = delta_width_qr_center;
    model.marker_half_height = delta_height_qr_center;
    model.center_width = delta_width_circles;
    model.center_height = delta_height_circles;
    model.marker_ids = marker_ids;
    return model;
  }
};

// 读取参数。ParamSource 为 ros::NodeHandle 或 JsonParamSource。
template <class ParamSource>
Params loadParameters(ParamSource &nh) {
  Params params;
  nh.param("camera_width", params.camera_width, 1280);
  nh.param("camera_height", params.camera_height, 1080);
  nh.param("camera_config_path", params.camera_config_path,
           string("/var/lib/board-calib/camera_config.yaml"));
  nh.param("camera_name", params.camera_name, string("auto"));
  nh.param("max_board_reproj_rms_px", params.max_board_reproj_rms_px, 1.0);
  nh.param("max_incidence_deg", params.max_incidence_deg, 100.0);
  nh.param("board_cauchy_scale_px", params.board_cauchy_scale_px, 1.0);
  nh.param("max_single_center_rmse_m", params.max_single_center_rmse_m, 0.02);
  nh.param("max_plane_points_per_scene", params.max_plane_points_per_scene, 300);
  nh.param("publish_debug", params.publish_debug, false);
  nh.param("serial_number", params.serial_number, string(""));
  std::vector<int> marker_ids;
  if (nh.getParam("marker_ids", marker_ids)) {
    if (marker_ids.size() != 4) throw std::invalid_argument("marker_ids must contain four IDs in board slot order");
    std::copy(marker_ids.begin(), marker_ids.end(), params.marker_ids.begin());
  }
  nh.param("marker_size", params.marker_size, 0.2);
  nh.param("delta_width_qr_center", params.delta_width_qr_center, 0.55);
  nh.param("delta_height_qr_center", params.delta_height_qr_center, 0.35);
  nh.param("delta_width_circles", params.delta_width_circles, 0.5);
  nh.param("delta_height_circles", params.delta_height_circles, 0.4);
  nh.param("min_detected_markers", params.min_detected_markers, 3);
  nh.param("circle_radius", params.circle_radius, 0.12);
  nh.param("annulus_half_width", params.annulus_half_width, 0.025);
  nh.param("board_width", params.board_width, 1.4);
  nh.param("board_height", params.board_height, 1.0);
  nh.param("board_roi_margin", params.board_roi_margin, 0.08);
  nh.param("board_roi_depth", params.board_roi_depth, 0.12);
  nh.param("auto_roi_voxel_leaf", params.auto_roi_voxel_leaf, 0.01);
  nh.param("annulus_voxel_leaf", params.annulus_voxel_leaf, 0.005);
  nh.param("auto_roi_geometry_max_error", params.auto_roi_geometry_max_error, 0.10);
  nh.param("image_path", params.image_path, string(""));
  nh.param("bag_path", params.bag_path, string(""));
  nh.param("lidar_topic", params.lidar_topic, string("/livox/lidar"));
  nh.param("lidar_export_dir", params.lidar_export_dir, string(""));

  // Prefer an explicit mounting-axis description.  The values answer
  // "which signed LiDAR axis points forward/up?"; left is derived from the
  // right-handed relation forward x left = up.
  bool has_forward_axis = nh.getParam("lidar_forward_axis", params.lidar_forward_axis);
  bool has_up_axis = nh.getParam("lidar_up_axis", params.lidar_up_axis);

  // Backward compatibility for configurations created before the mounting
  // axes were user-configurable.  New configurations should not use this.
  string legacy_sort_mode;
  bool has_legacy_sort_mode = nh.getParam("lidar_sort_mode", legacy_sort_mode);
  if (!has_forward_axis && !has_up_axis) {
    if (has_legacy_sort_mode && legacy_sort_mode == "avia_roll_x_90") {
      params.lidar_forward_axis = "+x";
      params.lidar_up_axis = "-y";
      ROS_WARN("[Config] 'lidar_sort_mode=avia_roll_x_90' is deprecated; use "
               "'lidar_forward_axis=+x' and 'lidar_up_axis=-y'.");
    } else {
      params.lidar_forward_axis = "+x";
      params.lidar_up_axis = "+z";
      if (has_legacy_sort_mode && legacy_sort_mode != "standard") {
        ROS_WARN_STREAM("[Config] Unknown deprecated lidar_sort_mode '"
                        << legacy_sort_mode << "'; using the standard +X-forward/+Z-up mapping.");
      } else if (has_legacy_sort_mode) {
        ROS_WARN("[Config] 'lidar_sort_mode=standard' is deprecated; use "
                 "'lidar_forward_axis=+x' and 'lidar_up_axis=+z'.");
      }
    }
  } else if (has_forward_axis != has_up_axis) {
    // Leave the missing value empty.  sortPatternCenters() will reject the
    // incomplete pair instead of silently choosing an unintended mounting.
    if (!has_forward_axis) params.lidar_forward_axis.clear();
    if (!has_up_axis) params.lidar_up_axis.clear();
    ROS_ERROR("[Config] lidar_forward_axis and lidar_up_axis must be set together.");
  } else if (has_legacy_sort_mode) {
    ROS_WARN("[Config] Ignoring deprecated lidar_sort_mode because explicit "
             "lidar_forward_axis/lidar_up_axis are configured.");
  }

  nh.param("output_path", params.output_path, string("/tmp/fast_calib_output"));
  nh.param("use_auto_lidar_roi", params.use_auto_lidar_roi, false);
  nh.param("x_min", params.x_min, 1.5);
  nh.param("x_max", params.x_max, 3.0);
  nh.param("y_min", params.y_min, -1.5);
  nh.param("y_max", params.y_max, 2.0);
  nh.param("z_min", params.z_min, -0.5);
  nh.param("z_max", params.z_max, 2.0);
  return params;
}

// Resolve the selected camera without assuming which way the board is mounted.
int cameraIndexFromName(const std::string& name, const std::string& image_path)
{
  std::smatch match;
  if (name == "auto") {
    const std::string filename = std::filesystem::path(image_path).filename().string();
    if (!std::regex_search(filename, match, std::regex("(^|[^A-Za-z0-9])cam([0-9]+)([^0-9]|$)"))) {
      throw std::invalid_argument("camera_name=auto requires a camN token in image filename: " + filename);
    }
    return std::stoi(match[2].str());
  }
  if (!std::regex_match(name, match, std::regex("cam([0-9]+)"))) {
    throw std::invalid_argument("camera_name must be auto or camN: " + name);
  }
  return std::stoi(match[1].str());
}

// Called only by the camera acquisition entry point; lidar_center_test remains
// usable without an image or a camera configuration installed on the host.
template <class ParamSource>
orbvi::CameraRig loadCameraCalibration(ParamSource& nh, Params& params)
{
  params.camera_index = cameraIndexFromName(params.camera_name, params.image_path);
  params.camera_name = "cam" + std::to_string(params.camera_index);
  const std::string prefix = "cameras/" + params.camera_name + "/";
  nh.getParam(prefix + "camera_width", params.camera_width);
  nh.getParam(prefix + "camera_height", params.camera_height);
  nh.getParam(prefix + "max_incidence_deg", params.max_incidence_deg);
  nh.getParam(prefix + "max_board_reproj_rms_px", params.max_board_reproj_rms_px);
  nh.getParam(prefix + "topic", params.camera_topic);
  params.camera_config_path = std::filesystem::absolute(params.camera_config_path).lexically_normal().string();
  const orbvi::CameraRig rig = orbvi::CameraRig::load(params.camera_config_path, params.max_incidence_deg);
  params.camera_model = rig.at(params.camera_index).model;
  if (params.min_detected_markers < 1 || params.min_detected_markers > 4 ||
      !std::isfinite(params.max_board_reproj_rms_px) || params.max_board_reproj_rms_px <= 0.0 ||
      !std::isfinite(params.board_cauchy_scale_px) || params.board_cauchy_scale_px <= 0.0 ||
      !std::isfinite(params.max_single_center_rmse_m) || params.max_single_center_rmse_m <= 0.0 ||
      params.max_plane_points_per_scene <= 0) {
    throw std::invalid_argument("Invalid marker count, camera quality threshold or plane sampling limit");
  }
  for (double size : {params.marker_size, params.delta_width_qr_center,
                      params.delta_height_qr_center, params.delta_width_circles,
                      params.delta_height_circles}) {
    if (!std::isfinite(size) || size <= 0.0) throw std::invalid_argument("Board dimensions must be finite and positive");
  }
  std::set<int> unique_ids(params.marker_ids.begin(), params.marker_ids.end());
  if (unique_ids.size() != 4 || *unique_ids.begin() < 0 || *unique_ids.rbegin() >= 250) {
    throw std::invalid_argument("marker_ids must be four unique DICT_6X6_250 IDs");
  }
  return rig;
}

// Verify that the active intrinsics were calibrated for the image resolution
// being processed.  A wrong scale can still yield a deceptively small four-point
// registration RMSE while shifting the estimated translation by metres.
bool validateCameraCalibrationForImage(const Params& params,
                                       int image_width,
                                       int image_height,
                                       std::string& error)
{
  if (image_width <= 0 || image_height <= 0) {
    error = "input image has an invalid resolution";
    return false;
  }
  if (params.camera_width <= 0 || params.camera_height <= 0) {
    error = "camera_width and camera_height must describe the resolution used to calibrate fx/fy/cx/cy";
    return false;
  }
  if (params.camera_width != image_width || params.camera_height != image_height) {
    std::ostringstream oss;
    oss << "camera intrinsics are calibrated for "
        << params.camera_width << "x" << params.camera_height
        << ", but the input image is " << image_width << "x" << image_height
        << "; select a matching config or recalibrate the camera";
    error = oss.str();
    return false;
  }
  if (!params.camera_model.validParameters()) {
    error = "invalid triple-sphere camera parameters or incidence limit";
    return false;
  }
  const auto& k = params.camera_model.intrinsics;
  if (k[2] < 0.0 || k[2] >= static_cast<double>(image_width) ||
      k[3] < 0.0 || k[3] >= static_cast<double>(image_height)) {
    error = "camera principal point lies outside the configured image resolution";
    return false;
  }
  return true;
}

// Create an output directory and any missing parents without invoking a shell.
bool ensureDirectoryTree(const std::string& path, std::string& error)
{
  if (path.empty()) {
    error = "output_path must not be empty";
    return false;
  }
  if (path.find("$(") != std::string::npos) {
    error = "output_path contains an unexpanded ROS substitution: " + path;
    return false;
  }

  // std::filesystem keeps this portable to Windows; existing directories are
  // accepted and a non-directory component is rejected as before.
  std::error_code code;
  const std::filesystem::path target(path);
  std::filesystem::create_directories(target, code);
  if (code) {
    error = "cannot create output directory '" + path + "': " + code.message();
    return false;
  }
  if (!std::filesystem::is_directory(target, code)) {
    error = "output path component is not a directory: " + path;
    return false;
  }
  return true;
}

// 计算两组等长点云之间的三维 RMSE
double computeRMSE(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud1, 
                   const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud2) 
{
    if (cloud1->size() != cloud2->size()) 
    {
      std::cerr << BOLDRED << "[computeRMSE] Point cloud sizes do not match, cannot compute RMSE." << RESET << std::endl;
      return -1.0;
    }

    double sum = 0.0;
    for (size_t i = 0; i < cloud1->size(); ++i) 
    {
      double dx = cloud1->points[i].x - cloud2->points[i].x;
      double dy = cloud1->points[i].y - cloud2->points[i].y;
      double dz = cloud1->points[i].z - cloud2->points[i].z;

      sum += dx * dx + dy * dy + dz * dz;
    }

    double mse = sum / cloud1->size();
    return std::sqrt(mse);
}

// 将 LiDAR 点云转换到 QR 码坐标系
void alignPointCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_cloud,
  pcl::PointCloud<pcl::PointXYZ>::Ptr &output_cloud, const Eigen::Matrix4f &transformation) 
{
  output_cloud->clear();
  for (const auto &pt : input_cloud->points) 
  {
    Eigen::Vector4f pt_homogeneous(pt.x, pt.y, pt.z, 1.0);
    Eigen::Vector4f transformed_pt = transformation * pt_homogeneous;
    output_cloud->push_back(pcl::PointXYZ(transformed_pt(0), transformed_pt(1), transformed_pt(2)));
  }
}

// 枚举从 N 个候选中选择 K 个的所有组合
void comb(int N, int K, std::vector<std::vector<int>> &groups) {
  int upper_factorial = 1;
  int lower_factorial = 1;

  for (int i = 0; i < K; i++) {
    upper_factorial *= (N - i);
    lower_factorial *= (K - i);
  }
  int n_permutations = upper_factorial / lower_factorial;

  if (DEBUG)
    cout << N << " centers found. Iterating over " << n_permutations
         << " possible sets of candidates" << endl;

  std::string bitmask(K, 1);  // K leading 1's
  bitmask.resize(N, 0);       // N-K trailing 0's

  // print integers and permute bitmask
  do {
    std::vector<int> group;
    for (int i = 0; i < N; ++i)  // [0..N-1] integers
    {
      if (bitmask[i]) {
        group.push_back(i);
      }
    }
    groups.push_back(group);
  } while (std::prev_permutation(bitmask.begin(), bitmask.end()));

  assert(groups.size() == n_permutations);
}

// 将 LiDAR 点投影到图像平面并用图像像素颜色生成彩色点云
void projectPointCloudToImage(const pcl::PointCloud<Common::Point>::Ptr& cloud,
  const Eigen::Matrix4f& transformation,
  const orbvi::TSCamera& camera,
  const cv::Mat& image,
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr& colored_cloud)
{
  colored_cloud->clear();
  if (!cloud || image.empty()) return;
  cv::Mat color_image;
  if (image.type() == CV_8UC3) color_image = image;
  else if (image.type() == CV_8UC1) cv::cvtColor(image, color_image, cv::COLOR_GRAY2BGR);
  else if (image.type() == CV_8UC4) cv::cvtColor(image, color_image, cv::COLOR_BGRA2BGR);
  else throw std::invalid_argument("Point cloud coloring requires an 8-bit image");
  colored_cloud->reserve(cloud->size());
  for (const auto& point : *cloud) {
    const Eigen::Vector4f transformed = transformation * Eigen::Vector4f(point.x, point.y, point.z, 1.0f);
    const Eigen::Vector3d camera_point = transformed.head<3>().cast<double>();
    Eigen::Vector2d pixel;
    if (!camera.project(camera_point, pixel) || pixel.x() < 0.0 || pixel.y() < 0.0 ||
        pixel.x() >= color_image.cols || pixel.y() >= color_image.rows) continue;
    const cv::Vec3b color = color_image.at<cv::Vec3b>(static_cast<int>(pixel.y()), static_cast<int>(pixel.x()));
    pcl::PointXYZRGB colored;
    colored.x = transformed.x(); colored.y = transformed.y(); colored.z = transformed.z();
    colored.r = color[2]; colored.g = color[1]; colored.b = color[0];
    colored_cloud->push_back(colored);
  }
}

// 记录一帧 LiDAR 圆心与 QR 圆心配对结果，便于离线检查
bool saveTargetHoleCenters(const pcl::PointCloud<pcl::PointXYZ>::Ptr& lidar_centers,
                      const pcl::PointCloud<pcl::PointXYZ>::Ptr& qr_centers,
                      const Params& params)
{
    if (lidar_centers->size() != 4 || qr_centers->size() != 4) {
      std::cerr << "[saveTargetHoleCenters] The number of points in lidar_centers or qr_centers is not 4, skip saving." << std::endl;
      return false;
    }
    
    std::string directory_error;
    if (!ensureDirectoryTree(params.output_path, directory_error)) {
        std::cerr << "[saveTargetHoleCenters] " << directory_error << std::endl;
        return false;
    }
    std::string saveDir = params.output_path;
    if (saveDir.back() != '/') saveDir += '/';
    std::ofstream saveFile(saveDir + "circle_center_record.txt", std::ios::trunc);

    if (!saveFile.is_open()) {
        std::cerr << "[saveTargetHoleCenters] Cannot open file: " << saveDir + "circle_center_record.txt" << std::endl;
        return false;
    }

    // 获取当前系统时间
    auto now = std::chrono::system_clock::now();
    std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    saveFile << "time: " << std::put_time(std::localtime(&now_time), "%Y-%m-%d %H:%M:%S") << std::endl;

    saveFile << "lidar_centers:";
    for (const auto& pt : lidar_centers->points) {
        saveFile << " {" << pt.x << "," << pt.y << "," << pt.z << "}";
    }
    saveFile << std::endl;
    saveFile << "qr_centers:";
    for (const auto& pt : qr_centers->points) {
        saveFile << " {" << pt.x << "," << pt.y << "," << pt.z << "}";
    }
    saveFile << std::endl;
    saveFile.close();
    if (!saveFile) return false;
    std::cout << BOLDGREEN << "[Record] Saved four pairs of target centers to " << BOLDWHITE << saveDir << "circle_center_record.txt" << RESET << std::endl;
    return true;
}

// 保存单帧外参结果、彩色点云和 QR 检测图
bool saveCalibrationResults(const Params& params, const Eigen::Matrix4f& transformation,
     const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& colored_cloud, const cv::Mat& img_input)
{
  std::string directory_error;
  if (!ensureDirectoryTree(params.output_path, directory_error)) {
    ROS_ERROR_STREAM("[Output] " << directory_error);
    return false;
  }
  const std::string prefix = params.output_path + "/";
  std::ofstream out(prefix + "single_calib_result.txt", std::ios::trunc);
  if (!out) return false;
  out << std::setprecision(17) << "# Single-scene initializer; T_cam_lidar maps LiDAR into "
      << params.camera_name << "\ncam_model: TripleSphere\ncam_width: " << img_input.cols
      << "\ncam_height: " << img_input.rows << "\ncamera_config_path: " << params.camera_config_path
      << "\ncamera_name: " << params.camera_name << "\nintrinsics: [";
  for (std::size_t i = 0; i < params.camera_model.intrinsics.size(); ++i) {
    if (i) out << ", ";
    out << params.camera_model.intrinsics[i];
  }
  out << "]\nRcl: [";
  for (int row = 0; row < 3; ++row) for (int col = 0; col < 3; ++col) {
    if (row || col) out << ", ";
    out << transformation(row, col);
  }
  out << "]\nPcl: [" << transformation(0, 3) << ", " << transformation(1, 3)
      << ", " << transformation(2, 3) << "]\n";
  out.close();
  if (!out) return false;
  // Color overlap is a visualization diagnostic and must not discard extrinsics.
  if (colored_cloud && !colored_cloud->empty() &&
      pcl::io::savePCDFileASCII(prefix + "colored_cloud.pcd", *colored_cloud) != 0) return false;
  if (!img_input.empty() && !cv::imwrite(prefix + "qr_detect.png", img_input)) return false;
  ROS_INFO_STREAM("[Output] Saved single-scene initializer in " << params.output_path);
  return true;
}

// Parse a signed principal-axis token such as "+x", "-Y", or "z".
bool parseSignedAxis(const std::string& value,
                     Eigen::Vector3f& axis,
                     std::string& normalized)
{
  std::string token;
  token.reserve(value.size());
  for (char c : value) {
    if (!std::isspace(static_cast<unsigned char>(c))) {
      token.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
  }

  if (token.size() == 1 && (token[0] == 'x' || token[0] == 'y' || token[0] == 'z')) {
    token.insert(token.begin(), '+');
  }
  if (token.size() != 2 || (token[0] != '+' && token[0] != '-') ||
      (token[1] != 'x' && token[1] != 'y' && token[1] != 'z')) {
    return false;
  }

  axis = Eigen::Vector3f::Zero();
  const int index = token[1] == 'x' ? 0 : (token[1] == 'y' ? 1 : 2);
  axis[index] = token[0] == '+' ? 1.0f : -1.0f;
  normalized = token;
  return true;
}

// Resolve the LiDAR axes that point along the canonical body directions.
// All vectors are expressed in the native LiDAR frame.  ROS body convention:
// X forward, Y left, Z up, hence left = up x forward.
bool resolveLidarMountAxes(const std::string& forward_axis_name,
                           const std::string& up_axis_name,
                           Eigen::Vector3f& forward_axis,
                           Eigen::Vector3f& left_axis,
                           Eigen::Vector3f& up_axis,
                           std::string& normalized_forward,
                           std::string& normalized_left,
                           std::string& normalized_up,
                           std::string& error)
{
  if (!parseSignedAxis(forward_axis_name, forward_axis, normalized_forward)) {
    error = "invalid lidar_forward_axis '" + forward_axis_name +
            "' (expected one of +x, -x, +y, -y, +z, -z)";
    return false;
  }
  if (!parseSignedAxis(up_axis_name, up_axis, normalized_up)) {
    error = "invalid lidar_up_axis '" + up_axis_name +
            "' (expected one of +x, -x, +y, -y, +z, -z)";
    return false;
  }
  if (std::fabs(forward_axis.dot(up_axis)) > 1e-6f) {
    error = "lidar_forward_axis and lidar_up_axis must be perpendicular";
    return false;
  }

  left_axis = up_axis.cross(forward_axis);
  if (left_axis.norm() < 0.5f) {
    error = "failed to derive lidar left axis";
    return false;
  }
  left_axis.normalize();

  if (std::fabs(left_axis.x()) > 0.5f) {
    normalized_left = left_axis.x() > 0.0f ? "+x" : "-x";
  } else if (std::fabs(left_axis.y()) > 0.5f) {
    normalized_left = left_axis.y() > 0.0f ? "+y" : "-y";
  } else {
    normalized_left = left_axis.z() > 0.0f ? "+z" : "-z";
  }

  // Defensive right-handedness check: forward x left must equal up.
  if ((forward_axis.cross(left_axis) - up_axis).norm() > 1e-6f) {
    error = "resolved mounting axes are not right-handed";
    return false;
  }
  return true;
}

bool validateLidarMountAxes(const std::string& forward_axis_name,
                            const std::string& up_axis_name,
                            std::string& error)
{
  Eigen::Vector3f forward_axis;
  Eigen::Vector3f left_axis;
  Eigen::Vector3f up_axis;
  std::string normalized_forward;
  std::string normalized_left;
  std::string normalized_up;
  return resolveLidarMountAxes(forward_axis_name, up_axis_name,
                               forward_axis, left_axis, up_axis,
                               normalized_forward, normalized_left, normalized_up,
                               error);
}

// 将 4 个标定板中心按固定顺序排序，支持 camera 和 lidar 坐标输入。
// LiDAR 输入先依据用户配置转换为规范机体系，再映射为相机光学坐标
// (X right, Y down, Z forward)进行排序。
bool sortPatternCenters(pcl::PointCloud<pcl::PointXYZ>::Ptr pc,
                        pcl::PointCloud<pcl::PointXYZ>::Ptr v,
                        const std::string& axis_mode = "camera",
                        const std::string& lidar_forward_axis = "+x",
                        const std::string& lidar_up_axis = "+z")
{
  if (pc->size() != 4) {
    std::cerr << BOLDRED << "[sortPatternCenters] Number of " << axis_mode << " center points to be sorted is not 4." << RESET << std::endl;
    return false;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr work_pc(new pcl::PointCloud<pcl::PointXYZ>());

  if (axis_mode == "lidar") {
    Eigen::Vector3f forward_axis;
    Eigen::Vector3f left_axis;
    Eigen::Vector3f up_axis;
    std::string normalized_forward;
    std::string normalized_left;
    std::string normalized_up;
    std::string error;
    if (!resolveLidarMountAxes(lidar_forward_axis, lidar_up_axis,
                               forward_axis, left_axis, up_axis,
                               normalized_forward, normalized_left, normalized_up,
                               error)) {
      ROS_ERROR_STREAM("[sortPatternCenters] Invalid LiDAR mounting: " << error);
      v->clear();
      return false;
    }

    ROS_INFO_STREAM("[sortPatternCenters] LiDAR mounting resolved: forward="
                    << normalized_forward << ", left=" << normalized_left
                    << ", up=" << normalized_up);

    for (const auto& p : *pc) {
      const Eigen::Vector3f lidar_point(p.x, p.y, p.z);
      const float body_forward = lidar_point.dot(forward_axis);
      const float body_left = lidar_point.dot(left_axis);
      const float body_up = lidar_point.dot(up_axis);

      pcl::PointXYZ pt;
      pt.x = -body_left;  // body left -> optical right
      pt.y = -body_up;    // body up   -> optical down
      pt.z = body_forward;
      work_pc->push_back(pt);
    }
  } else if (axis_mode == "camera") {
    *work_pc = *pc;
  } else {
    ROS_ERROR_STREAM("[sortPatternCenters] Unknown axis_mode '" << axis_mode << "'.");
    v->clear();
    return false;
  }

  // --- Sorting based on the local coordinate system of the pattern ---
  // 1. Calculate the centroid of the points
  Eigen::Vector4f centroid;
  pcl::compute3DCentroid(*work_pc, centroid);
  pcl::PointXYZ ref_origin(centroid[0], centroid[1], centroid[2]);

  // 2. Project points to the XY plane relative to the centroid and calculate angles
  std::vector<std::pair<float, int>> proj_points;
  for (size_t i = 0; i < work_pc->size(); ++i) {
    const auto& p = work_pc->points[i];
    Eigen::Vector3f rel_vec(p.x - ref_origin.x, p.y - ref_origin.y, p.z - ref_origin.z);
    proj_points.emplace_back(atan2(rel_vec.y(), rel_vec.x()), i);
  }

  // 3. Sort points based on the calculated angle
  std::sort(proj_points.begin(), proj_points.end());

  // 4. Keep the point indices so orientation checks use the transformed
  // sorting frame while the returned coordinates stay in their native frame.
  std::vector<int> sorted_indices(4);
  for (int i = 0; i < 4; ++i) {
    sorted_indices[i] = proj_points[i].second;
  }

  // 5. Verify the order (ensure it's counter-clockwise) and fix if necessary
  const auto& p0 = work_pc->points[sorted_indices[0]];
  const auto& p1 = work_pc->points[sorted_indices[1]];
  const auto& p2 = work_pc->points[sorted_indices[2]];
  Eigen::Vector3f v01(p1.x - p0.x, p1.y - p0.y, 0);
  Eigen::Vector3f v12(p2.x - p1.x, p2.y - p1.y, 0);
  if (v01.cross(v12).z() > 0) {
    std::swap(sorted_indices[1], sorted_indices[3]);
  }

  // 6. Return the original camera/LiDAR coordinates in the resolved order.
  v->resize(4);
  for (int i = 0; i < 4; ++i) {
    (*v)[i] = pc->points[sorted_indices[i]];
  }
  return true;
}

// 计算两个三维点之间的欧氏距离
double distance3D(const pcl::PointXYZ& p1, const pcl::PointXYZ& p2) {
  return std::sqrt(std::pow(p1.x - p2.x, 2) +
                   std::pow(p1.y - p2.y, 2) +
                   std::pow(p1.z - p2.z, 2));
}

// 用已知 4 圆心宽高和对角线距离输出几何质检误差
void validateTargetGeometry(const pcl::PointCloud<pcl::PointXYZ>::Ptr& centers,
                            double target_width,
                            double target_height,
                            const std::string& label)
{
  if (centers->size() != 4) {
    std::cerr << "[Geometry][" << label << "] Need 4 centers, got "
              << centers->size() << std::endl;
    return;
  }

  double target_diagonal = std::sqrt(target_width * target_width +
                                     target_height * target_height);

  std::vector<double> target_distances = {
    target_height, target_height,
    target_width, target_width,
    target_diagonal, target_diagonal
  };

  std::vector<double> measured_distances;
  for (size_t i = 0; i < centers->size(); ++i) {
    for (size_t j = i + 1; j < centers->size(); ++j) {
      measured_distances.push_back(distance3D(centers->points[i],
                                              centers->points[j]));
    }
  }

  std::sort(measured_distances.begin(), measured_distances.end());

  double max_error = 0.0;
  double rmse = 0.0;

  std::cout << "[Geometry][" << label << "] distance / error (mm): ";

  for (size_t i = 0; i < measured_distances.size(); ++i) {
    double error = measured_distances[i] - target_distances[i];
    max_error = std::max(max_error, std::fabs(error));
    rmse += error * error;

    std::cout << measured_distances[i] * 1000.0
              << " / " << error * 1000.0;

    if (i + 1 < measured_distances.size()) {
      std::cout << ", ";
    }
  }

  rmse = std::sqrt(rmse / measured_distances.size());

  std::cout << std::endl;
  std::cout << "[Geometry][" << label << "] max error = "
            << max_error * 1000.0 << " mm, RMSE = "
            << rmse * 1000.0 << " mm" << std::endl;
}


class Square 
{
  private:
    pcl::PointXYZ _center;
    std::vector<pcl::PointXYZ> _candidates;
    float _target_width, _target_height, _target_diagonal;
 
  public:
    // 构造 4 点几何校验器，并缓存候选中心的质心和目标尺寸
    Square(std::vector<pcl::PointXYZ> candidates, float width, float height) {
      _candidates = candidates;
      _target_width = width;
      _target_height = height;
      _target_diagonal = sqrt(pow(width, 2) + pow(height, 2));
 
      // Compute candidates centroid
      _center.x = _center.y = _center.z = 0;
      for (int i = 0; i < candidates.size(); ++i) {
        _center.x += candidates[i].x;
        _center.y += candidates[i].y;
        _center.z += candidates[i].z;
      }
 
      _center.x /= candidates.size();
      _center.y /= candidates.size();
      _center.z /= candidates.size();
    }
 
    // 计算两个候选点之间的距离
    float distance(pcl::PointXYZ pt1, pcl::PointXYZ pt2) {
      return sqrt(pow(pt1.x - pt2.x, 2) + pow(pt1.y - pt2.y, 2) +
                  pow(pt1.z - pt2.z, 2));
    }
 
    // 按索引读取候选点
    pcl::PointXYZ at(int i) {
      assert(0 <= i && i < 4);
      return _candidates[i];
    }
 
    // ==================================================================================================
    // The original is_valid() was too rigid. This version is more robust by checking for two possible
    // orderings of the side lengths (width-height vs. height-width) after angular sorting.
    // ==================================================================================================
    // 判断 4 个候选点是否满足标定板矩形中心几何关系
    bool is_valid() 
    {
      if (_candidates.size() != 4) return false;

      pcl::PointCloud<pcl::PointXYZ>::Ptr candidates_cloud(new pcl::PointCloud<pcl::PointXYZ>());
      for(const auto& p : _candidates) candidates_cloud->push_back(p);

      // Check if candidates are at a reasonable distance from their centroid
      for (int i = 0; i < _candidates.size(); ++i) {
        float d = distance(_center, _candidates[i]);
        // Check if distance from center to corner is close to half the diagonal length
        if (fabs(d - _target_diagonal / 2.) / (_target_diagonal / 2.) > GEOMETRY_TOLERANCE * 2.0) { // Loosened tolerance slightly
          return false;
        }
      }
      
      // Sort the corners counter-clockwise
      pcl::PointCloud<pcl::PointXYZ>::Ptr sorted_centers(new pcl::PointCloud<pcl::PointXYZ>());
      sortPatternCenters(candidates_cloud, sorted_centers, "camera");
      
      // Get the four side lengths from the sorted points
      float s01 = distance(sorted_centers->points[0], sorted_centers->points[1]);
      float s12 = distance(sorted_centers->points[1], sorted_centers->points[2]);
      float s23 = distance(sorted_centers->points[2], sorted_centers->points[3]);
      float s30 = distance(sorted_centers->points[3], sorted_centers->points[0]);

      // Check for pattern 1: width, height, width, height
      bool pattern1_ok = 
        (fabs(s01 - _target_width) / _target_width < GEOMETRY_TOLERANCE) &&
        (fabs(s12 - _target_height) / _target_height < GEOMETRY_TOLERANCE) &&
        (fabs(s23 - _target_width) / _target_width < GEOMETRY_TOLERANCE) &&
        (fabs(s30 - _target_height) / _target_height < GEOMETRY_TOLERANCE);

      // Check for pattern 2: height, width, height, width
      bool pattern2_ok = 
        (fabs(s01 - _target_height) / _target_height < GEOMETRY_TOLERANCE) &&
        (fabs(s12 - _target_width) / _target_width < GEOMETRY_TOLERANCE) &&
        (fabs(s23 - _target_height) / _target_height < GEOMETRY_TOLERANCE) &&
        (fabs(s30 - _target_width) / _target_width < GEOMETRY_TOLERANCE);

      if (!pattern1_ok && !pattern2_ok) {
        return false;
      }
      
      // Final check on perimeter
      float perimeter = s01 + s12 + s23 + s30;
      float ideal_perimeter = 2 * (_target_width + _target_height);
      if (fabs(perimeter - ideal_perimeter) / ideal_perimeter > GEOMETRY_TOLERANCE) {
        return false;
      }
 
      return true;
    }
};

#endif
