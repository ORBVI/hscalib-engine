#pragma once

#include <map>
#include <string>

#include <Eigen/Geometry>

#include "orbvi/ts_camera.h"

namespace orbvi {

struct RigCamera {
  int index = 0;
  std::string name;
  TSCamera model;
  // Transform from this camera into cam0, with translation in metres.
  Eigen::Isometry3d T_cam0_cam = Eigen::Isometry3d::Identity();
};

class CameraRig {
 public:
  std::map<int, RigCamera> cameras;
  // Reads native OpenCV YAML. Invalid/missing intrinsics or extrinsics throw
  // std::runtime_error; cam0 must exist and its optional Twc0 must be identity.
  static CameraRig load(const std::string& path, double max_incidence_deg = 100.0);
  const RigCamera& at(int index) const;
};

}  // namespace orbvi
