#pragma once
#include <string>
#include <vector>
#include "orbvi/rig_calibration.h"

namespace orbvi {
enum class ExitCode { Success = 0, Input = 2, CameraQuality = 3, LidarQuality = 4,
                      Solver = 5, Quality = 6, Output = 7 };
// Engine defaults for the joint-solve quality limits. They apply only when the caller asks for a
// quality gate (a "thresholds" object in the manifest, which may override any of them).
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
  // Without thresholds the report gives the metrics without a verdict and a solved run exits 0;
  // the caller judges the result. With thresholds every metric is checked and a solved run that
  // fails one exits 6 (ExitCode::Quality).
  bool has_thresholds = false;
  QualityThresholds thresholds;
  std::vector<RigScene> scenes;
};
struct QualityMetric {
  std::string name;
  double value = 0.0, threshold = 0.0;
  bool passed = false;
  std::string reason;
  // false: reported for the caller, not checked (threshold and passed are meaningless).
  bool gated = true;
};
CalibrationInput readCalibrationInput(const std::string& path);
std::string createRunDirectory(const std::string& root, const std::string& serial = "");
// With limits: every metric checked against them. Without (nullptr): the same metrics, ungated.
std::vector<QualityMetric> assessCalibration(const RigCalibrationResult&, const QualityThresholds*);
inline std::vector<QualityMetric> assessCalibration(const RigCalibrationResult& r, const QualityThresholds& q) {
  return assessCalibration(r, &q);
}
void writeCalibrationReport(const std::string& directory, const CalibrationInput&,
                            const RigCalibrationResult&, const std::vector<QualityMetric>&,
                            ExitCode code, const std::string& failure_reason = "",
                            bool export_extrinsics = true);
void writeSceneInput(const std::string& path, const CalibrationInput& input);
} // namespace orbvi
