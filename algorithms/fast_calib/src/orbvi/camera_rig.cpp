#include "orbvi/camera_rig.h"

#include <cmath>
#include <regex>
#include <stdexcept>

#include <opencv2/core.hpp>

namespace orbvi {
namespace {

cv::Mat readMatrix(const cv::FileNode& node, int rows, int cols, const std::string& name) {
  if (node.empty()) throw std::runtime_error("Missing camera matrix: " + name);
  cv::Mat matrix;
  node >> matrix;
  if (matrix.empty() || matrix.rows != rows || matrix.cols != cols || matrix.channels() != 1) {
    throw std::runtime_error(name + " must be a " + std::to_string(rows) + "x" +
                             std::to_string(cols) + " single-channel OpenCV matrix");
  }
  matrix.convertTo(matrix, CV_64F);
  for (int row = 0; row < rows; ++row) {
    for (int col = 0; col < cols; ++col) {
      if (!std::isfinite(matrix.at<double>(row, col))) {
        throw std::runtime_error("Non-finite value in camera matrix: " + name);
      }
    }
  }
  return matrix;
}

Eigen::Isometry3d readTransform(const cv::FileNode& node, const std::string& name) {
  const cv::Mat matrix = readMatrix(node, 3, 4, name);
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      transform.linear()(row, col) = matrix.at<double>(row, col);
    }
    transform.translation()[row] = matrix.at<double>(row, 3) / 1000.0;
  }
  const Eigen::Matrix3d& rotation = transform.linear();
  if ((rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > 1e-6 ||
      std::abs(rotation.determinant() - 1.0) > 1e-6) {
    throw std::runtime_error(name + " rotation must be a proper orthonormal matrix");
  }
  return transform;
}

}  // namespace

CameraRig CameraRig::load(const std::string& path, double max_incidence_deg) {
  try {
    cv::FileStorage storage(path, cv::FileStorage::READ);
    if (!storage.isOpened()) throw std::runtime_error("Cannot open camera config: " + path);
    CameraRig rig;
    const std::regex camera_pattern("^cam([0-9]+)$");
    for (const cv::FileNode& node : storage.root()) {
      const std::string name = node.name();
      std::smatch match;
      if (!std::regex_match(name, match, camera_pattern)) continue;
      const int index = std::stoi(match[1].str());
      if (name != "cam" + std::to_string(index)) {
        throw std::runtime_error("Camera names must use canonical camN indices: " + name);
      }
      const cv::Mat values = readMatrix(node, 1, 9, name);
      std::array<double, 9> intrinsics;
      for (int i = 0; i < 9; ++i) intrinsics[i] = values.at<double>(0, i);
      RigCamera camera;
      camera.index = index;
      camera.name = name;
      camera.model = TSCamera(intrinsics, max_incidence_deg);
      const std::string transform_name = "Twc" + std::to_string(index);
      const cv::FileNode transform_node = storage[transform_name];
      if (transform_node.empty()) {
        if (index != 0) throw std::runtime_error("Missing extrinsics: " + transform_name);
      } else {
        camera.T_cam0_cam = readTransform(transform_node, transform_name);
      }
      if (index == 0 &&
          (camera.T_cam0_cam.matrix() - Eigen::Matrix4d::Identity()).cwiseAbs().maxCoeff() > 1e-8) {
        throw std::runtime_error("Twc0 must be identity: cam0 is the rig reference frame");
      }
      if (!rig.cameras.emplace(index, camera).second) {
        throw std::runtime_error("Duplicate camera index: " + name);
      }
    }
    if (rig.cameras.empty() || rig.cameras.count(0) == 0) {
      throw std::runtime_error("Camera config must define cam0: " + path);
    }
    return rig;
  } catch (const cv::Exception& error) {
    throw std::runtime_error("Invalid OpenCV camera config " + path + ": " + error.what());
  }
}

const RigCamera& CameraRig::at(int index) const {
  return cameras.at(index);
}

}  // namespace orbvi
