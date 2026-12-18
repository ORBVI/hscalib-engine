// SPDX-License-Identifier: MPL-2.0
// Transform contract of the rig result: T_camera_rig and T_rig_camera are exact inverses,
// exporting does not alter the optimizer's pose, and pose composition follows T_A_B * T_B_C.
#include "calibration_transform.hpp"
#include "camera_calibration.hpp"

#include <cmath>
#include <iostream>
#include <vector>

namespace {

bool MatricesEqual(const cv::Mat& left, const cv::Mat& right, double tolerance = 1e-12) {
    return left.size() == right.size() && left.type() == right.type() &&
           cv::norm(left, right, cv::NORM_INF) <= tolerance;
}

bool TestExplicitTransformContract() {
    const double angle = 0.6;
    const cv::Mat rotation(cv::Matx33d(std::cos(angle), 0.0, std::sin(angle),
                                       0.0, 1.0, 0.0,
                                       -std::sin(angle), 0.0, std::cos(angle)));
    const cv::Mat translation(cv::Vec3d(12.0, -3.5, 48.0));
    const cv::Mat rotation_before = rotation.clone();
    const cv::Mat translation_before = translation.clone();

    const CalibrationTransforms transforms = MakeCalibrationTransforms(rotation, translation);
    cv::Mat T_camera_rig = cv::Mat::eye(4, 4, CV_64F);
    transforms.T_camera_rig.copyTo(T_camera_rig(cv::Rect(0, 0, 4, 3)));
    cv::Mat T_rig_camera = cv::Mat::eye(4, 4, CV_64F);
    transforms.T_rig_camera.copyTo(T_rig_camera(cv::Rect(0, 0, 4, 3)));

    if (!MatricesEqual(T_camera_rig * T_rig_camera, cv::Mat::eye(4, 4, CV_64F))) {
        std::cerr << "explicit camera/rig transforms are not inverses" << std::endl;
        return false;
    }
    if (!MatricesEqual(rotation_before, rotation) || !MatricesEqual(translation_before, translation)) {
        std::cerr << "transform export mutated optimizer pose" << std::endl;
        return false;
    }
    return true;
}

bool TestPoseComposition() {
    const tscm::Pose a = tscm::Pose::FromRt(
        cv::Matx33d(0, 0, 1, 0, 1, 0, -1, 0, 0), cv::Vec3d(66.8, 2.6, -66.8));
    tscm::Pose b;
    b.data = {{0.1, -0.2, 0.3, 10.0, 20.0, 1500.0}};
    const cv::Point3d x(120.0, -40.0, 3.0);
    const cv::Point3d direct = a.Apply(b.Apply(x));
    const cv::Point3d composed = (a * b).Apply(x);
    if (cv::norm(direct - composed) > 1e-9) {
        std::cerr << "pose composition is not T_A_B * T_B_C" << std::endl;
        return false;
    }
    const cv::Point3d round = a.Inverse().Apply(a.Apply(x));
    if (cv::norm(round - x) > 1e-9) {
        std::cerr << "pose inverse is wrong" << std::endl;
        return false;
    }
    // Exported transforms of a rig pose (T_camera_rig) place the camera centre at -R^T t.
    const cv::Matx33d R = a.R();
    const cv::Vec3d t = a.t();
    const auto transforms = MakeCalibrationTransforms(cv::Mat(R).clone(), cv::Mat(t).clone());
    const cv::Mat centre = transforms.T_rig_camera(cv::Rect(3, 0, 1, 3));
    const cv::Vec3d expected = -(R.t() * t);
    for (int i = 0; i < 3; ++i) {
        if (std::abs(centre.at<double>(i) - expected[i]) > 1e-9) {
            std::cerr << "T_rig_camera translation is not the camera centre" << std::endl;
            return false;
        }
    }
    return true;
}

}  // namespace

int main() {
    if (!TestExplicitTransformContract()) return 1;
    if (!TestPoseComposition()) return 1;
    std::cout << "rig transform contract tests passed" << std::endl;
    return 0;
}
