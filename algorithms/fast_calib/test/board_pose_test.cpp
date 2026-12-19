#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>

#include "orbvi/board_pose.h"
#include "orbvi/camera_rig.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
std::string camera_config_path;
std::string corners_path;
std::string images_directory;

double rotationErrorDegrees(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) {
    return Eigen::AngleAxisd(a * b.transpose()).angle() * 180.0 / kPi;
}

orbvi::TSCamera syntheticCamera() {
    return orbvi::TSCamera(std::array<double, 9>{{617.3897730247629, 622.0483838990019,
                             644.0220906059784, 552.2448876539988,
                             -0.20389208692403207, -0.0658910089324128,
                             0.5924890922383411, 0.0, 0.0}});
}

orbvi::BoardObservation syntheticObservation(const orbvi::TSCamera& camera,
                                              const Eigen::Isometry3d& transform,
                                              const orbvi::BoardModel& board = orbvi::BoardModel()) {
    orbvi::BoardObservation observation;
    // Deliberately use detection order, not slot order or image sorting.
    for (const int id : {board.marker_ids[2], board.marker_ids[0],
                         board.marker_ids[3], board.marker_ids[1]}) {
        observation.ids.push_back(id);
        for (const auto& corner : board.cornersForId(id)) {
            Eigen::Vector2d pixel;
            if (!camera.project(transform * corner, pixel)) {
                throw std::runtime_error("Synthetic corner outside camera domain");
            }
            observation.board_points.push_back(corner);
            observation.pixels.push_back(pixel);
        }
    }
    return observation;
}

Eigen::Isometry3d syntheticTransform(bool upside_down = false, double bearing_angle = 0.0) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    const Eigen::Matrix3d recenter =
        Eigen::AngleAxisd(bearing_angle, Eigen::Vector3d::UnitY()).toRotationMatrix();
    transform.linear() = recenter *
        Eigen::AngleAxisd(upside_down ? kPi : 0.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
        Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitY()).toRotationMatrix() *
        Eigen::AngleAxisd(kPi - 0.10, Eigen::Vector3d::UnitX()).toRotationMatrix();
    transform.translation() = recenter * Eigen::Vector3d(0.06, -0.04, 2.0);
    return transform;
}

struct ReferenceCase {
    std::string image;
    orbvi::BoardObservation observation;
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    double rms = 0.0;
};

std::vector<ReferenceCase> readReferences() {
    std::ifstream input(corners_path);
    if (!input) throw std::runtime_error("Cannot read corner JSON: " + corners_path);
    const std::string json((std::istreambuf_iterator<char>(input)),
                            std::istreambuf_iterator<char>());
    // OpenCV's JSON reader expects an object at its root; Python intentionally
    // exports a plain list. Wrap that list without changing the exported file.
    cv::FileStorage file("{\"frames\":" + json + "}",
                         cv::FileStorage::READ | cv::FileStorage::MEMORY |
                         cv::FileStorage::FORMAT_JSON);
    const auto root = file["frames"];
    if (!root.isSeq()) throw std::runtime_error("Corner JSON must be an array");
    std::vector<ReferenceCase> cases;
    for (const auto& entry : root) {
        ReferenceCase reference;
        entry["image"] >> reference.image;
        entry["cam"] >> reference.observation.camera_index;
        entry["rms_px"] >> reference.rms;
        for (const auto& id : entry["ids"]) reference.observation.ids.push_back(static_cast<int>(id));
        for (const auto& point : entry["board_pts"]) {
            if (point.size() != 3) throw std::runtime_error("Invalid reference board point");
            reference.observation.board_points.emplace_back(
                static_cast<double>(point[0]), static_cast<double>(point[1]), static_cast<double>(point[2]));
        }
        for (const auto& pixel : entry["corners_px"]) {
            if (pixel.size() != 2) throw std::runtime_error("Invalid reference pixel");
            reference.observation.pixels.emplace_back(static_cast<double>(pixel[0]), static_cast<double>(pixel[1]));
        }
        cv::Vec3d vector;
        if (entry["rvec"].size() != 3 || entry["t_m"].size() != 3) {
            throw std::runtime_error("Invalid reference pose");
        }
        for (int axis = 0; axis < 3; ++axis) {
            vector[axis] = static_cast<double>(entry["rvec"][axis]);
            reference.transform.translation()[axis] = static_cast<double>(entry["t_m"][axis]);
        }
        cv::Matx33d rotation;
        cv::Rodrigues(vector, rotation);
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) reference.transform.linear()(row, col) = rotation(row, col);
        }
        cases.push_back(reference);
    }
    if (cases.empty()) throw std::runtime_error("Corner JSON is empty");
    return cases;
}

TEST(BoardModel, ConfigurableSlotGeometryStaysInBoardCoordinates) {
    orbvi::BoardModel model;
    model.marker_size = 0.18;
    model.marker_half_width = 0.60;
    model.marker_half_height = 0.38;
    model.center_width = 0.56;
    model.center_height = 0.44;
    model.marker_ids = {{7, 11, 23, 19}};
    const auto tl = model.cornersForId(7);
    EXPECT_NEAR(tl[0].x(), -0.69, 1e-12);
    EXPECT_NEAR(tl[0].y(), 0.47, 1e-12);
    EXPECT_NEAR(tl[2].x(), -0.51, 1e-12);
    EXPECT_NEAR(tl[2].y(), 0.29, 1e-12);
    const auto centers = model.centers();
    EXPECT_NEAR(centers[0].x(), -0.28, 1e-12);
    EXPECT_NEAR(centers[0].y(), 0.22, 1e-12);
    EXPECT_NEAR(centers[2].x(), 0.28, 1e-12);
    EXPECT_NEAR(centers[2].y(), -0.22, 1e-12);
    EXPECT_THROW(model.cornersForId(1), std::invalid_argument);
    model.marker_ids[1] = model.marker_ids[0];
    EXPECT_THROW(model.centers(), std::invalid_argument);
}

TEST(BoardPose, RecoversUprightUpsideDownAndPeripheralSyntheticPoses) {
    const auto camera = syntheticCamera();
    for (const bool upside_down : {false, true}) {
        for (const double bearing : {0.0, 65.0 * kPi / 180.0}) {
            SCOPED_TRACE(upside_down ? "upside down" : "upright");
            SCOPED_TRACE(bearing);
            const auto truth = syntheticTransform(upside_down, bearing);
            const auto observation = syntheticObservation(camera, truth);
            const auto result = orbvi::BoardPose::estimate(camera, observation);
            ASSERT_TRUE(result.success) << result.failure_reason;
            EXPECT_LT(rotationErrorDegrees(result.T_camera_board.linear(), truth.linear()), 1e-5);
            EXPECT_LT((result.T_camera_board.translation() - truth.translation()).norm(), 1e-7);
            EXPECT_LT(result.rms_px, 1e-7);
            EXPECT_TRUE(result.covariance.allFinite());
            EXPECT_LT((result.covariance - result.covariance.transpose()).norm(), 1e-12);
            EXPECT_EQ(result.marker_rms_px.size(), 4u);
            EXPECT_EQ(result.joint_marker_rms_px.size(), 4u);
        }
    }
}

TEST(BoardPose, RejectsPoorRmsButRetainsDiagnostics) {
    const auto camera = syntheticCamera();
    auto observation = syntheticObservation(camera, syntheticTransform(true));
    observation.pixels[0] += Eigen::Vector2d(12.0, -8.0);
    orbvi::BoardPoseOptions options;
    options.compute_single_marker = false;
    options.max_reprojection_rms_px = 0.2;
    const auto rejected = orbvi::BoardPose::estimate(camera, observation, options);
    EXPECT_FALSE(rejected.success);
    EXPECT_NE(rejected.failure_reason.find("RMS"), std::string::npos);
    EXPECT_GT(rejected.rms_px, options.max_reprojection_rms_px);
    EXPECT_TRUE(rejected.covariance.allFinite());
    options.max_reprojection_rms_px = 10.0;
    const auto accepted = orbvi::BoardPose::estimate(camera, observation, options);
    EXPECT_TRUE(accepted.success) << accepted.failure_reason;
    EXPECT_NEAR(accepted.rms_px, rejected.rms_px, 1e-10);
    EXPECT_TRUE(accepted.marker_rms_px.empty());
}

TEST(BoardPose, RejectsInvalidDomainInsufficientMarkersAndMalformedInput) {
    auto camera = syntheticCamera();
    const auto valid = syntheticObservation(camera, syntheticTransform());
    auto observation = valid;
    observation.pixels[0] = Eigen::Vector2d(1e8, -1e8);
    const auto invalid_domain = orbvi::BoardPose::estimate(camera, observation);
    EXPECT_FALSE(invalid_domain.success);
    EXPECT_NE(invalid_domain.failure_reason.find("domain"), std::string::npos);
    camera.max_incidence_deg = 2.0;
    EXPECT_FALSE(orbvi::BoardPose::estimate(camera, valid).success);
    camera = syntheticCamera();
    observation = valid;
    observation.ids.resize(2);
    observation.board_points.resize(8);
    observation.pixels.resize(8);
    EXPECT_FALSE(orbvi::BoardPose::estimate(camera, observation).success);
    observation = valid;
    observation.pixels.pop_back();
    EXPECT_FALSE(orbvi::BoardPose::estimate(camera, observation).success);
    observation = valid;
    observation.ids[0] = observation.ids[1];
    EXPECT_FALSE(orbvi::BoardPose::estimate(camera, observation).success);
    observation = valid;
    observation.board_points[0].x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(orbvi::BoardPose::estimate(camera, observation).success);
    orbvi::BoardPoseOptions bad_options;
    bad_options.cauchy_scale_px = 0.0;
    EXPECT_FALSE(orbvi::BoardPose::estimate(camera, valid, bad_options).success);
    const auto empty = orbvi::BoardPose::detect(cv::Mat(), 2, orbvi::BoardModel());
    EXPECT_EQ(empty.camera_index, 2);
    EXPECT_TRUE(empty.ids.empty());
}

TEST(BoardPoseReference, MatchesPythonAtIdenticalDetectedCorners) {
    if (camera_config_path.empty() || corners_path.empty()) {
        GTEST_SKIP() << "Set --camera-config and --corners to run Python reference regression";
    }
    const auto rig = orbvi::CameraRig::load(camera_config_path);
    const auto references = readReferences();
    double worst_rotation = 0.0, worst_translation_mm = 0.0, worst_rms = 0.0;
    for (const auto& reference : references) {
        SCOPED_TRACE(reference.image);
        orbvi::BoardPoseOptions options;
        // The reference includes cam3_scene1 > the production 1 px threshold.
        // Numerical comparison must include that scene and exercise rejection separately.
        options.max_reprojection_rms_px = 10.0;
        const auto result = orbvi::BoardPose::estimate(rig.at(reference.observation.camera_index).model,
                                                       reference.observation, options);
        ASSERT_TRUE(result.success) << result.failure_reason;
        const double rotation = rotationErrorDegrees(result.T_camera_board.linear(), reference.transform.linear());
        const double translation_mm = 1000.0 *
            (result.T_camera_board.translation() - reference.transform.translation()).norm();
        const double rms = std::abs(result.rms_px - reference.rms);
        EXPECT_LT(rotation, 0.01);
        EXPECT_LT(translation_mm, 0.1);
        EXPECT_LT(rms, 0.01);
        EXPECT_TRUE(result.covariance.allFinite());
        EXPECT_EQ(result.marker_rms_px.size(), reference.observation.ids.size());
        EXPECT_EQ(result.joint_marker_rms_px.size(), reference.observation.ids.size());
        worst_rotation = std::max(worst_rotation, rotation);
        worst_translation_mm = std::max(worst_translation_mm, translation_mm);
        worst_rms = std::max(worst_rms, rms);
        std::cout << reference.image << ": RMS " << result.rms_px
                  << " px, delta " << rotation << " deg / " << translation_mm << " mm\n";
    }
    std::cout << "Compared " << references.size() << " reference images; worst delta "
              << worst_rotation << " deg / " << worst_translation_mm << " mm / "
              << worst_rms << " px\n";
}

TEST(BoardPoseReference, DetectsRawImagesWithoutAssumingUprightBoard) {
    if (camera_config_path.empty() || corners_path.empty() || images_directory.empty()) {
        GTEST_SKIP() << "Set --images-dir in addition to reference paths for raw-image detection";
    }
    const auto rig = orbvi::CameraRig::load(camera_config_path);
    for (const auto& reference : readReferences()) {
        SCOPED_TRACE(reference.image);
        const auto image = cv::imread(images_directory + "/" + reference.image, cv::IMREAD_GRAYSCALE);
        ASSERT_FALSE(image.empty());
        const auto observation = orbvi::BoardPose::detect(image, reference.observation.camera_index,
                                                         orbvi::BoardModel());
        ASSERT_EQ(observation.ids.size(), reference.observation.ids.size());
        orbvi::BoardPoseOptions options;
        options.max_reprojection_rms_px = 2.0;
        const auto result = orbvi::BoardPose::estimate(rig.at(observation.camera_index).model, observation, options);
        ASSERT_TRUE(result.success) << result.failure_reason;
        EXPECT_LT(std::abs(result.rms_px - reference.rms), 0.03);
        const auto production = orbvi::BoardPose::estimate(rig.at(observation.camera_index).model, observation);
        EXPECT_EQ(production.success, result.rms_px <= 1.0);
    }
}

std::string fromEnvironment(const char* name) {
    const char* value = std::getenv(name);
    return value ? value : "";
}

}  // namespace

int main(int argc, char** argv) {
#ifdef ORBVI_TEST_CAMERA_CONFIG
    camera_config_path = ORBVI_TEST_CAMERA_CONFIG;
#endif
#ifdef ORBVI_TEST_CORNERS
    corners_path = ORBVI_TEST_CORNERS;
#endif
#ifdef ORBVI_TEST_DATA_DIR
    images_directory = ORBVI_TEST_DATA_DIR;
#endif
    const auto camera_env = fromEnvironment("ORBVI_CAMERA_CONFIG");
    const auto corners_env = fromEnvironment("ORBVI_CORNERS");
    const auto images_env = fromEnvironment("ORBVI_IMAGES_DIR");
    if (!camera_env.empty()) camera_config_path = camera_env;
    if (!corners_env.empty()) corners_path = corners_env;
    if (!images_env.empty()) images_directory = images_env;
    int retained = 1;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        std::string* target = nullptr;
        if (argument == "--camera-config") target = &camera_config_path;
        else if (argument == "--corners") target = &corners_path;
        else if (argument == "--images-dir") target = &images_directory;
        if (target) {
            if (i + 1 >= argc) {
                std::cerr << "Missing value after " << argument << '\n';
                return 2;
            }
            *target = argv[++i];
        } else argv[retained++] = argv[i];
    }
    argc = retained;
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
