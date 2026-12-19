#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "orbvi/calibration_io.h"

namespace {
namespace fs = std::filesystem;

class CalibrationIOTest : public testing::Test {
protected:
    void SetUp() override {
        static unsigned counter = 0;
        directory = fs::temp_directory_path() /
            ("fast_calib2_io_test_" + std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count()) +
                "_" + std::to_string(counter++));
        ASSERT_TRUE(fs::create_directories(directory));
    }
    void TearDown() override {
        std::error_code error;
        fs::remove_all(directory, error);
    }
    fs::path writeManifest(const std::string& json, const std::string& name = "input.json") {
        const auto path = directory / name;
        std::ofstream output(path);
        output << json;
        if (!output) throw std::runtime_error("Cannot write test manifest");
        return path;
    }
    fs::path directory;
};

std::string readText(const fs::path& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot read test output: " + path.string());
    return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

std::string replaceOnce(std::string source, const std::string& before, const std::string& after) {
    const auto position = source.find(before);
    if (position == std::string::npos) throw std::runtime_error("Missing test replacement token: " + before);
    source.replace(position, before.size(), after);
    return source;
}

// An example LiDAR-to-IMU transform (a small rotation and offset), as a caller passes it.
Eigen::Isometry3d exampleTImuLidar() {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() = Eigen::AngleAxisd(0.02, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    transform.translation() = Eigen::Vector3d(-0.011, -0.02329, 0.04412);
    return transform;
}

std::string rawManifest() {
    return R"JSON({
 "camera_config_path":"rig/camera_config.yaml",
 "T_imu_lidar":[[0.99980000666657776,-0.019998666693333080,0,-0.011],
                [0.019998666693333080,0.99980000666657776,0,-0.02329],
                [0,0,1,0.04412],[0,0,0,1]],
 "max_incidence_deg":117.0,
 "board":{"marker_size":0.18,"marker_half_width":0.60,
   "marker_half_height":0.38,"center_width":0.56,"center_height":0.44,
   "marker_ids":[7,11,23,19]},
 "solver":{"sigma_pixel_px":0.8,"sigma_center_m":0.004,
   "sigma_plane_m":0.013,"cauchy_scale":1.3,"max_iterations":137,
   "num_threads":2,"max_plane_points_per_scene":97,"compute_leave_one_out":0,
   "max_board_reproj_rms_px":0.7,"min_detected_markers":2},
 "thresholds":{"max_rotation_sigma_deg":0.07,"max_translation_sigma_m":0.003,
   "max_reprojection_rms_px":0.9,"max_center_rms_m":0.012,"max_plane_rms_m":0.025,
   "max_leave_one_out_rotation_deg":0.08,"max_leave_one_out_translation_m":0.0016,
   "min_scenes":4},
 "scenes":[{"name":"tilted_board","lidar_centers_are_ordered":1,
   "lidar_centers":[[-0.28,0.22,2.4],[0.28,0.22,2.4],
                    [0.28,-0.22,2.4],[-0.28,-0.22,2.4]],
   "lidar_plane_points":[[0.0,0.0,2.4],[0.1,-0.1,2.4]],
   "observations":[{"camera_index":2,"ids":[23,7,19],
     "pixels":[[100,101],[102,103],[104,105],[106,107],
               [108,109],[110,111],[112,113],[114,115],
               [116,117],[118,119],[120,121],[122,123]]}]}]
})JSON";
}

void expectSameScenes(const orbvi::CalibrationInput& a, const orbvi::CalibrationInput& b) {
    EXPECT_EQ(a.camera_config_path, b.camera_config_path);
    EXPECT_DOUBLE_EQ(a.max_incidence_deg, b.max_incidence_deg);
    EXPECT_DOUBLE_EQ(a.board.marker_size, b.board.marker_size);
    EXPECT_DOUBLE_EQ(a.board.marker_half_width, b.board.marker_half_width);
    EXPECT_DOUBLE_EQ(a.board.marker_half_height, b.board.marker_half_height);
    EXPECT_DOUBLE_EQ(a.board.center_width, b.board.center_width);
    EXPECT_DOUBLE_EQ(a.board.center_height, b.board.center_height);
    EXPECT_EQ(a.board.marker_ids, b.board.marker_ids);
    ASSERT_EQ(a.scenes.size(), b.scenes.size());
    for (std::size_t i = 0; i < a.scenes.size(); ++i) {
        const auto& x = a.scenes[i];
        const auto& y = b.scenes[i];
        EXPECT_EQ(x.name, y.name);
        EXPECT_EQ(x.lidar_centers_are_ordered, y.lidar_centers_are_ordered);
        ASSERT_EQ(x.lidar_centers.size(), y.lidar_centers.size());
        ASSERT_EQ(x.lidar_plane_points.size(), y.lidar_plane_points.size());
        for (std::size_t j = 0; j < x.lidar_centers.size(); ++j) {
            EXPECT_LT((x.lidar_centers[j] - y.lidar_centers[j]).norm(), 1e-12);
        }
        for (std::size_t j = 0; j < x.lidar_plane_points.size(); ++j) {
            EXPECT_LT((x.lidar_plane_points[j] - y.lidar_plane_points[j]).norm(), 1e-12);
        }
        ASSERT_EQ(x.observations.size(), y.observations.size());
        for (std::size_t j = 0; j < x.observations.size(); ++j) {
            const auto& p = x.observations[j];
            const auto& q = y.observations[j];
            EXPECT_EQ(p.camera_index, q.camera_index);
            EXPECT_EQ(p.ids, q.ids);
            ASSERT_EQ(p.board_points.size(), q.board_points.size());
            ASSERT_EQ(p.pixels.size(), q.pixels.size());
            for (std::size_t k = 0; k < p.board_points.size(); ++k) {
                EXPECT_LT((p.board_points[k] - q.board_points[k]).norm(), 1e-12);
                EXPECT_LT((p.pixels[k] - q.pixels[k]).norm(), 1e-12);
            }
        }
    }
}

TEST_F(CalibrationIOTest, ReadsRawJsonAndRoundTripsBoardObservationsAndPlanePoints) {
    const auto manifest = writeManifest(rawManifest());
    const auto input = orbvi::readCalibrationInput(manifest.string());
    EXPECT_EQ(fs::path(input.camera_config_path), directory / "rig/camera_config.yaml");
    EXPECT_DOUBLE_EQ(input.max_incidence_deg, 117.0);
    EXPECT_EQ(input.board.marker_ids, (std::array<int, 4>{{7, 11, 23, 19}}));
    ASSERT_EQ(input.scenes.size(), 1u);
    ASSERT_EQ(input.scenes[0].observations.size(), 1u);
    const auto& observation = input.scenes[0].observations[0];
    EXPECT_EQ(observation.camera_index, 2);
    EXPECT_EQ(observation.ids, (std::vector<int>{23, 7, 19}));
    ASSERT_EQ(observation.board_points.size(), 12u);
    EXPECT_LT((observation.board_points.front() - input.board.cornersForId(23)[0]).norm(), 1e-12);
    EXPECT_DOUBLE_EQ(observation.pixels.front().x(), 100.0);
    EXPECT_DOUBLE_EQ(input.scenes[0].lidar_centers.front().z(), 2.4);
    ASSERT_EQ(input.scenes[0].lidar_plane_points.size(), 2u);
    const auto roundtrip = directory / "roundtrip.json";
    orbvi::writeSceneInput(roundtrip.string(), input);
    expectSameScenes(input, orbvi::readCalibrationInput(roundtrip.string()));
}

TEST_F(CalibrationIOTest, RoundTripPreservesSolverSettingsAndQualityThresholds) {
    const auto original = orbvi::readCalibrationInput(writeManifest(rawManifest()).string());
    const auto path = directory / "roundtrip.json";
    orbvi::writeSceneInput(path.string(), original);
    const auto restored = orbvi::readCalibrationInput(path.string());
    EXPECT_DOUBLE_EQ(original.options.sigma_pixel_px, restored.options.sigma_pixel_px);
    EXPECT_DOUBLE_EQ(original.options.sigma_center_m, restored.options.sigma_center_m);
    EXPECT_DOUBLE_EQ(original.options.sigma_plane_m, restored.options.sigma_plane_m);
    EXPECT_DOUBLE_EQ(original.options.cauchy_scale, restored.options.cauchy_scale);
    EXPECT_EQ(original.options.max_iterations, restored.options.max_iterations);
    EXPECT_EQ(original.options.num_threads, restored.options.num_threads);
    EXPECT_EQ(original.options.max_plane_points_per_scene, restored.options.max_plane_points_per_scene);
    EXPECT_EQ(original.options.compute_leave_one_out, restored.options.compute_leave_one_out);
    EXPECT_EQ(original.options.board_pose_options.min_markers, restored.options.board_pose_options.min_markers);
    EXPECT_DOUBLE_EQ(original.options.board_pose_options.max_reprojection_rms_px,
                     restored.options.board_pose_options.max_reprojection_rms_px);
    EXPECT_DOUBLE_EQ(original.thresholds.max_rotation_sigma_deg, restored.thresholds.max_rotation_sigma_deg);
    EXPECT_DOUBLE_EQ(original.thresholds.max_translation_sigma_m, restored.thresholds.max_translation_sigma_m);
    EXPECT_DOUBLE_EQ(original.thresholds.max_reprojection_rms_px, restored.thresholds.max_reprojection_rms_px);
    EXPECT_DOUBLE_EQ(original.thresholds.max_center_rms_m, restored.thresholds.max_center_rms_m);
    EXPECT_DOUBLE_EQ(original.thresholds.max_plane_rms_m, restored.thresholds.max_plane_rms_m);
    EXPECT_DOUBLE_EQ(original.thresholds.max_leave_one_out_rotation_deg,
                     restored.thresholds.max_leave_one_out_rotation_deg);
    EXPECT_DOUBLE_EQ(original.thresholds.max_leave_one_out_translation_m,
                     restored.thresholds.max_leave_one_out_translation_m);
    EXPECT_EQ(original.thresholds.min_scenes, restored.thresholds.min_scenes);
    EXPECT_TRUE(original.has_thresholds);
    EXPECT_TRUE(restored.has_thresholds);
    ASSERT_TRUE(original.options.has_T_imu_lidar);
    ASSERT_TRUE(restored.options.has_T_imu_lidar);
    EXPECT_LT((original.options.T_imu_lidar.matrix() - exampleTImuLidar().matrix()).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((restored.options.T_imu_lidar.matrix() - exampleTImuLidar().matrix()).cwiseAbs().maxCoeff(), 1e-12);
}

TEST_F(CalibrationIOTest, ThresholdsAndImuTransformAreOptionalAndStayAbsent) {
    auto json = replaceOnce(rawManifest(), R"("thresholds":{"max_rotation_sigma_deg":0.07,"max_translation_sigma_m":0.003,
   "max_reprojection_rms_px":0.9,"max_center_rms_m":0.012,"max_plane_rms_m":0.025,
   "max_leave_one_out_rotation_deg":0.08,"max_leave_one_out_translation_m":0.0016,
   "min_scenes":4},)", "");
    json = replaceOnce(json, R"( "T_imu_lidar":[[0.99980000666657776,-0.019998666693333080,0,-0.011],
                [0.019998666693333080,0.99980000666657776,0,-0.02329],
                [0,0,1,0.04412],[0,0,0,1]],)", "");
    const auto input = orbvi::readCalibrationInput(writeManifest(json).string());
    EXPECT_FALSE(input.has_thresholds);
    EXPECT_FALSE(input.options.has_T_imu_lidar);
    const auto path = directory / "roundtrip.json";
    orbvi::writeSceneInput(path.string(), input);
    const auto text = readText(path);
    EXPECT_EQ(text.find("thresholds"), std::string::npos);
    EXPECT_EQ(text.find("T_imu_lidar"), std::string::npos);
    const auto restored = orbvi::readCalibrationInput(path.string());
    EXPECT_FALSE(restored.has_thresholds);
    EXPECT_FALSE(restored.options.has_T_imu_lidar);
    // An empty object asks for the gate with the engine's default limits.
    auto defaults = replaceOnce(rawManifest(), R"("thresholds":{"max_rotation_sigma_deg":0.07,"max_translation_sigma_m":0.003,
   "max_reprojection_rms_px":0.9,"max_center_rms_m":0.012,"max_plane_rms_m":0.025,
   "max_leave_one_out_rotation_deg":0.08,"max_leave_one_out_translation_m":0.0016,
   "min_scenes":4},)", R"("thresholds":{},)");
    const auto gated = orbvi::readCalibrationInput(writeManifest(defaults, "defaults.json").string());
    EXPECT_TRUE(gated.has_thresholds);
    EXPECT_DOUBLE_EQ(gated.thresholds.max_rotation_sigma_deg, orbvi::QualityThresholds().max_rotation_sigma_deg);
    EXPECT_EQ(gated.thresholds.min_scenes, orbvi::QualityThresholds().min_scenes);
}

TEST_F(CalibrationIOTest, RejectsImuTransformThatIsNotRigid) {
    for (const std::string bad : {
             R"([[2,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]])",
             R"([[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,1,1]])",
             R"([[1,0,0],[0,1,0],[0,0,1]])",
             R"("identity")"}) {
        SCOPED_TRACE(bad);
        const auto json = replaceOnce(rawManifest(), R"([[0.99980000666657776,-0.019998666693333080,0,-0.011],
                [0.019998666693333080,0.99980000666657776,0,-0.02329],
                [0,0,1,0.04412],[0,0,0,1]])", bad);
        EXPECT_THROW(orbvi::readCalibrationInput(writeManifest(json, "bad.json").string()), std::invalid_argument);
    }
}

TEST_F(CalibrationIOTest, AllocatesUniqueDirectoriesAndRejectsUnsafeSerials) {
    const auto root = directory / "runs";
    const auto first = orbvi::createRunDirectory(root.string(), "Orbvi_4VL-123");
    std::ofstream(fs::path(first) / "sentinel.txt") << "first run";
    for (int run = 0; run < 20; ++run) {
        const auto next = orbvi::createRunDirectory(root.string(), "Orbvi_4VL-123");
        EXPECT_NE(first, next);
        EXPECT_TRUE(fs::is_directory(next));
        EXPECT_TRUE(fs::path(next).is_absolute());
    }
    EXPECT_EQ(readText(fs::path(first) / "sentinel.txt"), "first run");
    for (const std::string serial : {"../escape", "a/b", "a\\b", "a b", ".", "..", "device:1"}) {
        SCOPED_TRACE(serial);
        EXPECT_ANY_THROW(orbvi::createRunDirectory(root.string(), serial));
    }
    EXPECT_ANY_THROW(orbvi::createRunDirectory("", "device"));
}

TEST_F(CalibrationIOTest, RejectsMissingRequiredFieldsAndMalformedCoordinates) {
    const auto valid = rawManifest();
    const std::vector<std::pair<std::string, std::string>> changes = {
        {"\"camera_config_path\":\"rig/camera_config.yaml\",", ""},
        {"\"name\":\"tilted_board\"", "\"name\":\"\""},
        {"\"camera_index\":2", "\"camera_index\":-1"},
        {"\"marker_ids\":[7,11,23,19]", "\"marker_ids\":[7,11,23]"},
        {"\"marker_ids\":[7,11,23,19]", "\"marker_ids\":[7,7,23,19]"},
        {"\"ids\":[23,7,19]", "\"ids\":[23,7,99]"},
        {"[100,101]", "[100]"},
        {"[100,101]", "[100,101,102]"},
        {"[-0.28,0.22,2.4]", "[-0.28,0.22]"},
        {"\"observations\":[{", "\"invalid_observations\":[{"},
        {"\"lidar_centers\":[", "\"invalid_lidar_centers\":["}
    };
    for (const auto& change : changes) {
        SCOPED_TRACE(change.first + " -> " + change.second);
        const auto path = writeManifest(replaceOnce(valid, change.first, change.second));
        EXPECT_ANY_THROW(orbvi::readCalibrationInput(path.string()));
    }
}

TEST_F(CalibrationIOTest, RejectsNonnumericCoordinatesFractionalIdsAndNonFiniteValues) {
    const auto valid = rawManifest();
    const std::vector<std::pair<std::string, std::string>> changes = {
        {"[100,101]", "[\"100\",101]"},
        {"[-0.28,0.22,2.4]", "[\"wrong\",0.22,2.4]"},
        {"\"marker_ids\":[7,11,23,19]", "\"marker_ids\":[7.1,11,23,19]"},
        {"\"ids\":[23,7,19]", "\"ids\":[23.1,7,19]"},
        {"\"ids\":[23,7,19]", "\"ids\":[23,23,19]"},
        {"\"camera_index\":2", "\"camera_index\":2.1"},
        {"[100,101]", "[1e999,101]"},
        {"[-0.28,0.22,2.4]", "[-0.28,0.22,1e999]"},
        {"\"max_rotation_sigma_deg\":0.07", "\"max_rotation_sigma_deg\":1e999"}
    };
    for (const auto& change : changes) {
        SCOPED_TRACE(change.first + " -> " + change.second);
        EXPECT_ANY_THROW(orbvi::readCalibrationInput(
            writeManifest(replaceOnce(valid, change.first, change.second)).string()));
    }
    // OpenCV YAML supports explicit NaN even though standard JSON does not.
    EXPECT_ANY_THROW(orbvi::readCalibrationInput(writeManifest(
        "%YAML:1.0\n---\ncamera_config_path: rig/camera_config.yaml\nmax_incidence_deg: .Nan\n",
        "nan.yaml").string()));
}

TEST_F(CalibrationIOTest, RejectsInvalidThresholdsAndSolverSettingsAtInputBoundary) {
    const auto valid = rawManifest();
    const std::vector<std::pair<std::string, std::string>> changes = {
        {"\"max_rotation_sigma_deg\":0.07", "\"max_rotation_sigma_deg\":-0.1"},
        {"\"max_translation_sigma_m\":0.003", "\"max_translation_sigma_m\":0"},
        {"\"min_scenes\":4", "\"min_scenes\":2"},
        {"\"sigma_pixel_px\":0.8", "\"sigma_pixel_px\":-1"},
        {"\"sigma_center_m\":0.004", "\"sigma_center_m\":0"},
        {"\"sigma_plane_m\":0.013", "\"sigma_plane_m\":-0.01"},
        {"\"cauchy_scale\":1.3", "\"cauchy_scale\":-1"},
        {"\"max_iterations\":137", "\"max_iterations\":0"},
        {"\"num_threads\":2", "\"num_threads\":-1"},
        {"\"max_plane_points_per_scene\":97", "\"max_plane_points_per_scene\":0"},
        {"\"max_board_reproj_rms_px\":0.7", "\"max_board_reproj_rms_px\":-1"},
        {"\"min_detected_markers\":2", "\"min_detected_markers\":0"},
        {"\"max_incidence_deg\":117.0", "\"max_incidence_deg\":0"},
        {"\"max_incidence_deg\":117.0", "\"max_incidence_deg\":181.0"}
    };
    for (const auto& change : changes) {
        SCOPED_TRACE(change.first + " -> " + change.second);
        EXPECT_ANY_THROW(orbvi::readCalibrationInput(
            writeManifest(replaceOnce(valid, change.first, change.second)).string()));
    }
}

orbvi::RigCalibrationResult acceptedResult() {
    orbvi::RigCalibrationResult result;
    result.success = true;
    result.covariance_valid = true;
    result.covariance = Eigen::Matrix<double, 6, 6>::Identity() * 1e-8;
    result.rotation_sigma_deg = Eigen::Vector3d::Constant(0.02);
    result.translation_sigma_m = Eigen::Vector3d::Constant(0.0004);
    result.leave_one_out_valid = true;
    result.leave_one_out_max_rotation_deg = 0.03;
    result.leave_one_out_max_translation_m = 0.0005;
    result.T_cam0_lidar.linear() =
        Eigen::AngleAxisd(0.12, Eigen::Vector3d::UnitX()).toRotationMatrix() *
        Eigen::AngleAxisd(-0.23, Eigen::Vector3d::UnitY()).toRotationMatrix() *
        Eigen::AngleAxisd(0.34, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    result.T_cam0_lidar.translation() = Eigen::Vector3d(0.123, -0.045, 0.067);
    result.imu_valid = true;
    result.T_cam0_imu = result.T_cam0_lidar * exampleTImuLidar().inverse();
    for (int camera = 0; camera < 4; ++camera) {
        Eigen::Isometry3d transform = result.T_cam0_lidar;
        transform.translation().x() -= camera * 0.095;
        result.T_camera_lidar[camera] = transform;
        result.camera_reprojection_px[camera] = {48, 0.5, 0.6, 1.2};
    }
    for (int scene = 0; scene < 3; ++scene) {
        orbvi::RigSceneStatistics stats;
        stats.name = "scene" + std::to_string(scene + 1);
        stats.center_m = {4, 0.003, 0.004, 0.006};
        stats.plane_input_count = 100;
        stats.plane_m = {100, 0.005, 0.008, 0.018};
        stats.reprojection_px[scene] = {16, 0.5, 0.6, 1.2};
        result.scenes.push_back(stats);
        result.leave_one_out.push_back({stats.name, true, "", 0.02, 0.0004});
    }
    return result;
}

bool allPass(const std::vector<orbvi::QualityMetric>& metrics) {
    return !metrics.empty() && std::all_of(metrics.begin(), metrics.end(),
        [](const auto& metric) { return metric.passed; });
}

TEST(CalibrationQuality, RequiresCovarianceLeaveOneOutAndEnoughScenes) {
    const orbvi::QualityThresholds thresholds;
    auto result = acceptedResult();
    EXPECT_TRUE(allPass(orbvi::assessCalibration(result, thresholds)));
    result.covariance_valid = false;
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
    result = acceptedResult();
    result.leave_one_out_valid = false;
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
    result = acceptedResult();
    result.scenes.resize(2);
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
    result = acceptedResult();
    result.scenes[0].center_m.count = 3;
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
    result = acceptedResult();
    result.scenes[0].plane_m.count = 0;
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
    result = acceptedResult();
    result.rotation_sigma_deg.x() = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
}

TEST(CalibrationQuality, RequiresSuccessfulSolverAndAvailableCameraResiduals) {
    const orbvi::QualityThresholds thresholds;
    auto result = acceptedResult();
    result.success = false;
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
    result = acceptedResult();
    result.scenes[0].reprojection_px.clear();
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
    result = acceptedResult();
    result.scenes[0].reprojection_px.begin()->second.count = 0;
    EXPECT_FALSE(allPass(orbvi::assessCalibration(result, thresholds)));
}

TEST_F(CalibrationIOTest, FailureReportIsJsonAndDoesNotPublishLivo2Files) {
    orbvi::CalibrationInput input;
    input.has_thresholds = true;
    input.camera_config_path = "camera_config.yaml";
    orbvi::RigCalibrationResult result;
    result.failure_reason = "camera \"cam2\" rejected\ninvalid corner";
    const std::vector<orbvi::QualityMetric> metrics = {
        {"scene1/cam2/initial_rms_px", 1.7, 1.0, false, result.failure_reason}
    };
    orbvi::writeCalibrationReport(directory.string(), input, result, metrics,
                                   orbvi::ExitCode::CameraQuality, result.failure_reason);
    cv::FileStorage report((directory / "report.json").string(),
                            cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    ASSERT_TRUE(report.isOpened());
    EXPECT_EQ(static_cast<int>(report["passed"]), 0);
    EXPECT_EQ(static_cast<int>(report["exit_code"]), 3);
    std::string reason;
    report["failure_reason"] >> reason;
    EXPECT_EQ(reason, result.failure_reason);
    ASSERT_EQ(report["metrics"].size(), 1u);
    EXPECT_EQ(static_cast<int>(report["metrics"][0]["passed"]), 0);
    EXPECT_TRUE(report["T_cam0_lidar"].empty());
    for (int camera = 0; camera < 4; ++camera) {
        EXPECT_FALSE(fs::exists(directory / ("cam" + std::to_string(camera) + "_livo2.yaml")));
    }
}

TEST_F(CalibrationIOTest, SuccessfulReportAndFourCameraFilesKeepMetresAndMatrixOrder) {
    orbvi::CalibrationInput input;
    input.has_thresholds = true;
    input.options.has_T_imu_lidar = true;
    input.options.T_imu_lidar = exampleTImuLidar();
    input.camera_config_path = "camera_config.yaml";
    auto result = acceptedResult();
    const auto metrics = orbvi::assessCalibration(result, input.thresholds);
    ASSERT_TRUE(allPass(metrics));
    orbvi::writeCalibrationReport(directory.string(), input, result, metrics, orbvi::ExitCode::Success);
    cv::FileStorage report((directory / "report.json").string(),
                            cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    ASSERT_TRUE(report.isOpened());
    EXPECT_EQ(static_cast<int>(report["passed"]), 1);
    EXPECT_EQ(static_cast<int>(report["exit_code"]), 0);
    std::string gate;
    report["quality_gate"] >> gate;
    EXPECT_EQ(gate, "applied");
    EXPECT_TRUE(report["lidar_imu_is_factory_nominal"].empty());
    ASSERT_EQ(report["T_imu_lidar"].size(), 4u);
    EXPECT_DOUBLE_EQ(static_cast<double>(report["T_imu_lidar"][1][3]), -0.02329);
    ASSERT_EQ(report["T_cam0_imu"].size(), 4u);
    EXPECT_DOUBLE_EQ(static_cast<double>(report["T_cam0_imu"][2][3]), result.T_cam0_imu.translation().z());
    EXPECT_DOUBLE_EQ(static_cast<double>(report["T_cam0_lidar"][0][3]), 0.123);
    EXPECT_DOUBLE_EQ(static_cast<double>(report["T_cam0_lidar"][1][3]), -0.045);
    ASSERT_EQ(report["cameras"].size(), 4u);
    for (int camera = 0; camera < 4; ++camera) {
        SCOPED_TRACE(camera);
        const auto node = report["cameras"][camera];
        EXPECT_EQ(static_cast<int>(node["camera_index"]), camera);
        ASSERT_EQ(node["Rcl"].size(), 9u);
        ASSERT_EQ(node["Pcl"].size(), 3u);
        for (int axis = 0; axis < 3; ++axis) {
            EXPECT_DOUBLE_EQ(static_cast<double>(node["Pcl"][axis]), result.T_camera_lidar[camera].translation()[axis]);
        }
        const auto path = directory / ("cam" + std::to_string(camera) + "_livo2.yaml");
        ASSERT_TRUE(fs::exists(path));
        const auto yaml = readText(path);
        // Output is ordinary FAST-LIVO2 YAML without OpenCV's YAML header.
        cv::FileStorage camera_file("%YAML:1.0\n---\n" + yaml,
            cv::FileStorage::READ | cv::FileStorage::MEMORY | cv::FileStorage::FORMAT_YAML);
        ASSERT_EQ(camera_file["Rcl"].size(), 9u);
        ASSERT_EQ(camera_file["Pcl"].size(), 3u);
        for (int row = 0; row < 3; ++row) {
            EXPECT_DOUBLE_EQ(static_cast<double>(camera_file["Pcl"][row]),
                             result.T_camera_lidar[camera].translation()[row]);
            for (int col = 0; col < 3; ++col) {
                EXPECT_DOUBLE_EQ(static_cast<double>(camera_file["Rcl"][3 * row + col]),
                                 result.T_camera_lidar[camera].linear()(row, col));
            }
        }
    }
}

TEST_F(CalibrationIOTest, OutputFailureCleansPartialFilesAndReplacesPassingReport) {
    orbvi::CalibrationInput input;
    input.has_thresholds = true;
    const auto result = acceptedResult();
    const auto metrics = orbvi::assessCalibration(result, input.thresholds);
    // The first two temporary files can be written; the third cannot.
    fs::create_directory(directory / "cam2_livo2.yaml.tmp");
    EXPECT_THROW(orbvi::writeCalibrationReport(directory.string(), input, result, metrics,
                                              orbvi::ExitCode::Success), std::runtime_error);
    for (int camera = 0; camera < 4; ++camera) {
        EXPECT_FALSE(fs::exists(directory / ("cam" + std::to_string(camera) + "_livo2.yaml")));
    }
    cv::FileStorage report((directory / "report.json").string(), cv::FileStorage::READ);
    ASSERT_TRUE(report.isOpened());
    EXPECT_EQ(static_cast<int>(report["passed"]), 0);
    EXPECT_EQ(static_cast<int>(report["exit_code"]), 7);
    std::string stage;
    report["stage"] >> stage;
    EXPECT_EQ(stage, "joint_calibration");
}

TEST_F(CalibrationIOTest, QualityFailureKeepsDiagnosticsWithoutPublishingConsumerFiles) {
    orbvi::CalibrationInput input;
    input.has_thresholds = true;
    const auto result = acceptedResult();
    auto thresholds = input.thresholds;
    thresholds.max_rotation_sigma_deg = 0.001;
    const auto metrics = orbvi::assessCalibration(result, thresholds);
    ASSERT_FALSE(allPass(metrics));
    orbvi::writeCalibrationReport(directory.string(), input, result, metrics,
                                   orbvi::ExitCode::Quality, "rotation uncertainty too high");
    cv::FileStorage report((directory / "report.json").string(), cv::FileStorage::READ);
    EXPECT_EQ(static_cast<int>(report["passed"]), 0);
    EXPECT_EQ(static_cast<int>(report["exit_code"]), 6);
    EXPECT_FALSE(report["T_cam0_lidar"].empty());
    EXPECT_EQ(report["cameras"].size(), 4u);
    EXPECT_FALSE(fs::exists(directory / "cam0_livo2.yaml"));
}

TEST_F(CalibrationIOTest, RejectsFalseSuccessBeforeWritingAnyConsumerFiles) {
    orbvi::CalibrationInput input;
    auto result = acceptedResult();
    const auto metrics = orbvi::assessCalibration(result, input.thresholds);
    result.success = false;
    EXPECT_ANY_THROW(orbvi::writeCalibrationReport(directory.string(), input, result,
                                                   metrics, orbvi::ExitCode::Success));
    result = acceptedResult();
    EXPECT_ANY_THROW(orbvi::writeCalibrationReport(directory.string(), input, result,
                                                   {}, orbvi::ExitCode::Success));
    auto failed_metrics = metrics;
    failed_metrics[0].passed = false;
    EXPECT_ANY_THROW(orbvi::writeCalibrationReport(directory.string(), input, result,
                                                   failed_metrics, orbvi::ExitCode::Success));
    EXPECT_FALSE(fs::exists(directory / "cam0_livo2.yaml"));
}

TEST_F(CalibrationIOTest, NonFiniteFailedMetricsRemainStandardJson) {
    orbvi::CalibrationInput input;
    input.has_thresholds = true;
    orbvi::RigCalibrationResult result;
    const std::vector<orbvi::QualityMetric> metrics = {
        {"unavailable_sigma", std::numeric_limits<double>::infinity(), 0.1, false, "covariance unavailable"},
        {"unavailable_rms", std::numeric_limits<double>::quiet_NaN(), 1.0, false, "no valid corners"}
    };
    orbvi::writeCalibrationReport(directory.string(), input, result, metrics,
                                   orbvi::ExitCode::Quality, "required measurements unavailable");
    const auto json = readText(directory / "report.json");
    EXPECT_EQ(json.find(".Inf"), std::string::npos);
    EXPECT_EQ(json.find(".Nan"), std::string::npos);
    EXPECT_EQ(json.find("Infinity"), std::string::npos);
    EXPECT_EQ(json.find("NaN"), std::string::npos);
    cv::FileStorage report((directory / "report.json").string(),
                            cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    ASSERT_TRUE(report.isOpened());
    EXPECT_EQ(static_cast<int>(report["passed"]), 0);
    EXPECT_FALSE(fs::exists(directory / "cam0_livo2.yaml"));
}

TEST_F(CalibrationIOTest, WithoutThresholdsReportsMetricsWithoutVerdictAndPublishesFiles) {
    orbvi::CalibrationInput input;
    input.camera_config_path = "camera_config.yaml";
    auto result = acceptedResult();
    result.imu_valid = false;
    // Values that a gate would reject are still a solved run without one.
    result.rotation_sigma_deg = Eigen::Vector3d::Constant(5.0);
    const auto metrics = orbvi::assessCalibration(result, nullptr);
    ASSERT_FALSE(metrics.empty());
    for (const auto& metric : metrics) EXPECT_FALSE(metric.gated) << metric.name;
    orbvi::writeCalibrationReport(directory.string(), input, result, metrics, orbvi::ExitCode::Success);
    cv::FileStorage report((directory / "report.json").string(),
                            cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
    ASSERT_TRUE(report.isOpened());
    EXPECT_TRUE(report["passed"].empty());
    std::string gate;
    report["quality_gate"] >> gate;
    EXPECT_EQ(gate, "not_requested");
    EXPECT_EQ(static_cast<int>(report["exit_code"]), 0);
    EXPECT_TRUE(report["thresholds"].empty());
    EXPECT_TRUE(report["T_imu_lidar"].empty());
    EXPECT_TRUE(report["T_cam0_imu"].empty());
    bool found = false;
    for (const auto& metric : report["metrics"]) {
        EXPECT_TRUE(metric["threshold"].empty());
        EXPECT_TRUE(metric["passed"].empty());
        EXPECT_EQ(static_cast<int>(metric["gated"]), 0);
        std::string name;
        metric["name"] >> name;
        if (name == "rotation_sigma_deg") {
            found = true;
            EXPECT_DOUBLE_EQ(static_cast<double>(metric["value"]), 5.0);
        }
    }
    EXPECT_TRUE(found);
    for (int camera = 0; camera < 4; ++camera) {
        EXPECT_TRUE(fs::exists(directory / ("cam" + std::to_string(camera) + "_livo2.yaml")));
    }
}

}  // namespace

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
