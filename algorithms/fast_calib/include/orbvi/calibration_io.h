#pragma once
#include <string>
#include <vector>
#include "orbvi/rig_calibration.h"

namespace orbvi {
enum class ExitCode { Success = 0, Input = 2, CameraQuality = 3, LidarQuality = 4,
                      Solver = 5, Quality = 6, Output = 7 };
struct QualityThresholds {
  double max_rotation_sigma_deg = 0.1;
  double max_translation_sigma_m = 0.005;
  double max_reprojection_rms_px = 2.0;
  double max_center_rms_m = 0.02;
  double max_plane_rms_m = 0.04;
  double max_leave_one_out_rotation_deg = 0.1;
  double max_leave_one_out_translation_m = 0.002;
  int min_scenes = 3;
};
struct CalibrationInput {
  std::string camera_config_path;
  double max_incidence_deg = 100.0;
  BoardModel board;
  RigCalibrationOptions options;
  QualityThresholds thresholds;
  std::vector<RigScene> scenes;
};
struct QualityMetric {
  std::string name;
  double value = 0.0, threshold = 0.0;
  bool passed = false;
  std::string reason;
};
CalibrationInput readCalibrationInput(const std::string& path);
std::string createRunDirectory(const std::string& root, const std::string& serial = "");
std::vector<QualityMetric> assessCalibration(const RigCalibrationResult&, const QualityThresholds&);
void writeCalibrationReport(const std::string& directory, const CalibrationInput&,
                            const RigCalibrationResult&, const std::vector<QualityMetric>&,
                            ExitCode code, const std::string& failure_reason = "",
                            bool export_extrinsics = true);
void writeSceneInput(const std::string& path, const CalibrationInput& input);
} // namespace orbvi
