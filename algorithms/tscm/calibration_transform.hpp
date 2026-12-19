#pragma once

#include <opencv2/core.hpp>

struct CalibrationTransforms {
    // T_A_B maps coordinates from frame B into frame A.
    cv::Mat T_camera_rig;
    cv::Mat T_rig_camera;
};

CalibrationTransforms MakeCalibrationTransforms(
    const cv::Mat& R_camera_rig,
    const cv::Mat& t_camera_rig);
