#include "calibration_solver.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

int main() {
    try {
        tscm::Calibrate({});
        return 1;
    } catch (const std::invalid_argument&) {}
    tscm::CalibrationResult result;
    try {
        tscm::CalibrationYaml(result);
        return 2;
    } catch (const std::runtime_error&) {}
    result.target_columns = 11;
    result.target_rows = 8;
    result.square_size_mm = 50;
    result.image_sets = 3;
    result.common_observations.fill(2);
    for (auto& camera : result.cameras) {
        camera.width = 1280;
        camera.height = 1080;
        camera.detections = 3;
        camera.intrinsics = {{100, 100, 640, 540, 0, 0, 0.5, 0, 0}};
        camera.T_rig_camera = {{1, 0, 0, 25, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}};
        camera.T_camera_rig = camera.T_rig_camera;
        camera.T_camera_rig[3] = -25;
    }
    result.cameras[0].T_rig_camera[3] = 0;
    result.cameras[0].T_camera_rig[3] = 0;
    if (tscm::CalibrationYaml(result).find("tscm-physical-v3") == std::string::npos ||
        tscm::CalibrationReport(result).find("tscm-report-v1") == std::string::npos) return 3;
    result.cameras[2].T_rig_camera[3] = std::numeric_limits<double>::quiet_NaN();
    try {
        tscm::CalibrationReport(result);
        return 4;
    } catch (const std::runtime_error&) {}
    std::cout << "calibration library validation passed\n";
}
