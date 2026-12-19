#include "orbvi/camera_rig.h"

#include <cstdio>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <unistd.h>

namespace {

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

class TemporaryConfig {
 public:
  TemporaryConfig() {
    char name[] = "/tmp/fast_calib_camera_XXXXXX";
    const int fd = mkstemp(name);
    if (fd < 0) throw std::runtime_error("Cannot create temporary camera config");
    close(fd);
    path = name;
  }
  ~TemporaryConfig() { std::remove(path.c_str()); }
  std::string path;
};

cv::Mat intrinsics() {
  return (cv::Mat_<double>(1, 9) << 600, 610, 640, 540, -0.2, -0.06, 0.59, 0, 0);
}

cv::Mat identityTransform() {
  return (cv::Mat_<double>(3, 4) << 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0);
}

void write(const std::string& path, const cv::Mat& k0, const cv::Mat& t0,
           const cv::Mat& k1, const cv::Mat& t1) {
  cv::FileStorage storage(path, cv::FileStorage::WRITE | cv::FileStorage::FORMAT_YAML);
  if (!k0.empty()) storage << "cam0" << k0;
  if (!t0.empty()) storage << "Twc0" << t0;
  if (!k1.empty()) storage << "cam1" << k1;
  if (!t1.empty()) storage << "Twc1" << t1;
}

void requireRejected(const std::string& path, const char* message) {
  bool rejected = false;
  try { orbvi::CameraRig::load(path); }
  catch (const std::exception&) { rejected = true; }
  require(rejected, message);
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string fixture = argc > 1 ? argv[1] : "test/data/camera_config.yaml";
    const orbvi::CameraRig reference = orbvi::CameraRig::load(fixture, 115.0);
    require(reference.cameras.size() == 4, "Expected four cameras in existing config fixture");
    require(reference.at(0).T_cam0_cam.matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12),
            "cam0 is not identity");
    require(reference.at(1).name == "cam1" && reference.at(1).index == 1,
            "Camera metadata is incorrect");
    require(std::abs(reference.at(1).model.intrinsics[0] - 616.27704619825113) < 1e-12,
            "Intrinsics changed while loading");
    require(reference.at(1).model.max_incidence_deg == 115.0, "Incidence limit not forwarded");
    require((reference.at(1).T_cam0_cam.translation() -
             Eigen::Vector3d(0.067870074237335004, -0.00012891458508848133,
                             -0.066545021491934648)).norm() < 1e-14,
            "Extrinsic translation must convert millimetres into metres");
    require((reference.at(1).T_cam0_cam.linear().col(0) -
             Eigen::Vector3d(0.0058249982641798105, -0.016514673286691674,
                             -0.99984665572349463)).norm() < 1e-14,
            "Twc must map camera coordinates into cam0 without inversion");
    bool missing = false;
    try { reference.at(7); } catch (const std::out_of_range&) { missing = true; }
    require(missing, "Missing camera lookup did not throw out_of_range");

    TemporaryConfig temporary;
    cv::Mat extrinsic = (cv::Mat_<double>(3, 4) << 0, 0, 1, 100, 0, 1, 0, -20,
                         -1, 0, 0, 30);
    write(temporary.path, intrinsics(), cv::Mat(), intrinsics(), extrinsic);
    const orbvi::CameraRig loaded = orbvi::CameraRig::load(temporary.path);
    require(loaded.at(0).T_cam0_cam.matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12),
            "Optional missing Twc0 must default to identity");
    require((loaded.at(1).T_cam0_cam * Eigen::Vector3d(1, 2, 3) -
             Eigen::Vector3d(3.1, 1.98, -0.97)).norm() < 1e-12,
            "Transform direction or units are incorrect");

    cv::Mat k_float;
    intrinsics().convertTo(k_float, CV_32F);
    write(temporary.path, k_float, identityTransform(), cv::Mat(), cv::Mat());
    require(orbvi::CameraRig::load(temporary.path).cameras.size() == 1,
            "Valid single-camera float config rejected");

    write(temporary.path, intrinsics(), identityTransform(), intrinsics(), cv::Mat());
    requireRejected(temporary.path, "Missing non-cam0 extrinsics silently became identity");
    write(temporary.path, cv::Mat(), cv::Mat(), intrinsics(), extrinsic);
    requireRejected(temporary.path, "Rig without cam0 accepted");
    write(temporary.path, cv::Mat::zeros(9, 1, CV_64F), identityTransform(), cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Invalid intrinsics shape accepted");
    write(temporary.path, intrinsics(), cv::Mat::eye(4, 4, CV_64F), cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Invalid extrinsics shape accepted");

    cv::Mat k_nan = intrinsics();
    k_nan.at<double>(0, 4) = std::numeric_limits<double>::quiet_NaN();
    write(temporary.path, k_nan, identityTransform(), cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Non-finite intrinsics accepted");
    cv::Mat t_inf = identityTransform();
    t_inf.at<double>(0, 3) = std::numeric_limits<double>::infinity();
    write(temporary.path, intrinsics(), t_inf, cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Non-finite extrinsics accepted");

    cv::Mat invalid_k = intrinsics();
    invalid_k.at<double>(0, 6) = 1.0;
    write(temporary.path, invalid_k, identityTransform(), cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Invalid model alpha accepted");
    invalid_k = intrinsics();
    invalid_k.at<double>(0, 0) = 0.0;
    write(temporary.path, invalid_k, identityTransform(), cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Zero focal length accepted");
    invalid_k = intrinsics();
    invalid_k.at<double>(0, 7) = 600.0;
    invalid_k.at<double>(0, 8) = 610.0;
    write(temporary.path, invalid_k, identityTransform(), cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Singular intrinsic affine map accepted");

    cv::Mat invalid_t = identityTransform();
    invalid_t.at<double>(0, 3) = 1.0;
    write(temporary.path, intrinsics(), invalid_t, cv::Mat(), cv::Mat());
    requireRejected(temporary.path, "Non-identity Twc0 accepted");
    invalid_t = identityTransform();
    invalid_t.at<double>(0, 0) = 2.0;
    write(temporary.path, intrinsics(), identityTransform(), intrinsics(), invalid_t);
    requireRejected(temporary.path, "Non-orthonormal rotation accepted");
    invalid_t = identityTransform();
    invalid_t.at<double>(0, 0) = -1.0;
    write(temporary.path, intrinsics(), identityTransform(), intrinsics(), invalid_t);
    requireRejected(temporary.path, "Reflection accepted as rotation");

    write(temporary.path, intrinsics(), identityTransform(), cv::Mat(), cv::Mat());
    bool invalid_limit = false;
    try { orbvi::CameraRig::load(temporary.path, 181.0); }
    catch (const std::invalid_argument&) { invalid_limit = true; }
    require(invalid_limit, "Invalid incidence limit accepted");

    std::cout << "Camera rig tests passed: reference config, units, rotation, shapes, domains and finite values\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Camera rig test failure: " << error.what() << '\n';
    return 1;
  }
}
