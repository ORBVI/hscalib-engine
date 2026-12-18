#include "calibration_transform.hpp"

#include <stdexcept>

CalibrationTransforms MakeCalibrationTransforms(
    const cv::Mat& R_camera_rig,
    const cv::Mat& t_camera_rig) {
    if (R_camera_rig.rows != 3 || R_camera_rig.cols != 3 ||
        R_camera_rig.type() != CV_64F || t_camera_rig.rows != 3 ||
        t_camera_rig.cols != 1 || t_camera_rig.type() != CV_64F) {
        throw std::invalid_argument("camera_rig_transform_shape_invalid");
    }

    CalibrationTransforms result;
    result.T_camera_rig = cv::Mat::zeros(3, 4, CV_64F);
    R_camera_rig.copyTo(result.T_camera_rig(cv::Rect(0, 0, 3, 3)));
    t_camera_rig.copyTo(result.T_camera_rig(cv::Rect(3, 0, 1, 3)));

    const cv::Mat R_rig_camera = R_camera_rig.t();
    const cv::Mat t_rig_camera = -R_rig_camera * t_camera_rig;
    result.T_rig_camera = cv::Mat::zeros(3, 4, CV_64F);
    R_rig_camera.copyTo(result.T_rig_camera(cv::Rect(0, 0, 3, 3)));
    t_rig_camera.copyTo(result.T_rig_camera(cv::Rect(3, 0, 1, 3)));
    return result;
}
