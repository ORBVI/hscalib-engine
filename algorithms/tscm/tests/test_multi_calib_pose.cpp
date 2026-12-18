#include "multi_calib.h"
#include "calibration_transform.hpp"

#include <cmath>
#include <iostream>
#include <vector>

namespace {

bool MatricesEqual(const cv::Mat& left, const cv::Mat& right) {
    return left.size() == right.size() && left.type() == right.type() &&
           cv::norm(left, right, cv::NORM_INF) <= 1e-12;
}

bool TestExplicitTransformContract() {
    const double angle = 0.6;
    const cv::Mat rotation =
        (cv::Mat_<double>(3, 3) << std::cos(angle), 0.0, std::sin(angle),
         0.0, 1.0, 0.0,
         -std::sin(angle), 0.0, std::cos(angle));
    const cv::Mat translation =
        (cv::Mat_<double>(3, 1) << 12.0, -3.5, 48.0);
    const cv::Mat rotation_before = rotation.clone();
    const cv::Mat translation_before = translation.clone();

    const CalibrationTransforms transforms =
        MakeCalibrationTransforms(rotation, translation);
    cv::Mat T_camera_rig = cv::Mat::eye(4, 4, CV_64F);
    transforms.T_camera_rig.copyTo(T_camera_rig(cv::Rect(0, 0, 4, 3)));
    cv::Mat T_rig_camera = cv::Mat::eye(4, 4, CV_64F);
    transforms.T_rig_camera.copyTo(T_rig_camera(cv::Rect(0, 0, 4, 3)));

    if (!MatricesEqual(T_camera_rig * T_rig_camera,
                       cv::Mat::eye(4, 4, CV_64F))) {
        std::cerr << "explicit camera/rig transforms are not inverses"
                  << std::endl;
        return false;
    }
    if (!MatricesEqual(rotation_before, rotation) ||
        !MatricesEqual(translation_before, translation)) {
        std::cerr << "transform export mutated optimizer pose" << std::endl;
        return false;
    }
    return true;
}

}  // namespace

int main() {
    if (!TestExplicitTransformContract()) return 1;

    TripleSphereCamera source_camera;
    source_camera.setHasChessboard({});
    MultiCalib calibration({source_camera}, {});

    const double angle = 0.6;
    const cv::Mat rotation =
        (cv::Mat_<double>(3, 3) << std::cos(angle), 0.0, std::sin(angle),
         0.0, 1.0, 0.0,
         -std::sin(angle), 0.0, std::cos(angle));
    const cv::Mat translation =
        (cv::Mat_<double>(3, 1) << 12.0, -3.5, 48.0);
    calibration.cameras_[0] = MultiCalib_camera(
        640.0, 540.0, 600.0, 601.0, -0.2, -0.06, 0.59, 0.0, 0.0,
        rotation.clone(), translation.clone(), {}, {});

    const cv::Mat rotation_before = calibration.cameras_[0].R().clone();
    const cv::Mat translation_before = calibration.cameras_[0].t().clone();
    calibration.show_result_simple();

    if (!MatricesEqual(rotation_before, calibration.cameras_[0].R())) {
        std::cerr << "show_result_simple mutated camera rotation" << std::endl;
        return 1;
    }
    if (!MatricesEqual(translation_before, calibration.cameras_[0].t())) {
        std::cerr << "show_result_simple mutated camera translation" << std::endl;
        return 1;
    }
    return 0;
}
