#include <gtest/gtest.h>

#include <array>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#include "common_lib.h"

namespace
{
pcl::PointXYZ makePoint(const Eigen::Vector3f& p)
{
  pcl::PointXYZ out;
  out.x = p.x();
  out.y = p.y();
  out.z = p.z();
  return out;
}

Eigen::Vector3f toOptical(const Eigen::Vector3f& native,
                         const Eigen::Vector3f& forward,
                         const Eigen::Vector3f& left,
                         const Eigen::Vector3f& up)
{
  return Eigen::Vector3f(-native.dot(left),
                         -native.dot(up),
                          native.dot(forward));
}
}  // namespace

TEST(LidarMountAxes, ResolvesAll24RightHandedCombinations)
{
  const std::vector<std::string> axes = {"+x", "-x", "+y", "-y", "+z", "-z"};
  const std::array<Eigen::Vector3f, 4> body_points = {{
      Eigen::Vector3f(3.0f,  0.25f,  0.20f),
      Eigen::Vector3f(3.0f, -0.25f, -0.20f),
      Eigen::Vector3f(3.0f,  0.25f, -0.20f),
      Eigen::Vector3f(3.0f, -0.25f,  0.20f)}};

  int valid_combinations = 0;
  for (const auto& forward_name : axes)
  {
    for (const auto& up_name : axes)
    {
      Eigen::Vector3f forward;
      Eigen::Vector3f left;
      Eigen::Vector3f up;
      std::string normalized_forward;
      std::string normalized_left;
      std::string normalized_up;
      std::string error;
      if (!resolveLidarMountAxes(forward_name, up_name,
                                 forward, left, up,
                                 normalized_forward, normalized_left, normalized_up,
                                 error))
      {
        continue;
      }

      ++valid_combinations;
      EXPECT_NEAR(forward.dot(up), 0.0f, 1e-6f);
      EXPECT_NEAR((forward.cross(left) - up).norm(), 0.0f, 1e-6f);

      pcl::PointCloud<pcl::PointXYZ>::Ptr camera_points(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::PointCloud<pcl::PointXYZ>::Ptr lidar_points(new pcl::PointCloud<pcl::PointXYZ>);
      for (const auto& body : body_points)
      {
        const Eigen::Vector3f native =
            forward * body.x() + left * body.y() + up * body.z();
        lidar_points->push_back(makePoint(native));
        camera_points->push_back(makePoint(Eigen::Vector3f(-body.y(), -body.z(), body.x())));
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr sorted_camera(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::PointCloud<pcl::PointXYZ>::Ptr sorted_lidar(new pcl::PointCloud<pcl::PointXYZ>);
      ASSERT_TRUE(sortPatternCenters(camera_points, sorted_camera, "camera"));
      ASSERT_TRUE(sortPatternCenters(lidar_points, sorted_lidar, "lidar",
                                     forward_name, up_name));

      ASSERT_EQ(sorted_camera->size(), sorted_lidar->size());
      for (std::size_t i = 0; i < sorted_lidar->size(); ++i)
      {
        const auto& p = sorted_lidar->points[i];
        const Eigen::Vector3f optical =
            toOptical(Eigen::Vector3f(p.x, p.y, p.z), forward, left, up);
        EXPECT_NEAR(optical.x(), sorted_camera->points[i].x, 1e-5f);
        EXPECT_NEAR(optical.y(), sorted_camera->points[i].y, 1e-5f);
        EXPECT_NEAR(optical.z(), sorted_camera->points[i].z, 1e-5f);
      }
    }
  }

  EXPECT_EQ(valid_combinations, 24);
}

TEST(LidarMountAxes, RejectsInvalidOrParallelAxes)
{
  std::string error;
  EXPECT_FALSE(validateLidarMountAxes("+x", "-x", error));
  EXPECT_FALSE(validateLidarMountAxes("front", "+z", error));
  EXPECT_FALSE(validateLidarMountAxes("+x", "", error));
}

TEST(CameraCalibration, RequiresMatchingResolution)
{
  Params params{};
  params.camera_width = 1280;
  params.camera_height = 1080;
  params.camera_model = orbvi::TSCamera(std::array<double, 9>{{600, 610, 640, 540, -0.2, -0.06, 0.59, 0, 0}});

  std::string error;
  EXPECT_TRUE(validateCameraCalibrationForImage(params, 1280, 1080, error));
  EXPECT_FALSE(validateCameraCalibrationForImage(params, 640, 540, error));

  params.camera_width = 0;  // only one of the two left at "use the image size"
  EXPECT_FALSE(validateCameraCalibrationForImage(params, 1280, 1080, error));
}

TEST(CameraCalibration, DefaultsToTheInputImageSize)
{
  Params params{};
  params.camera_model = orbvi::TSCamera(std::array<double, 9>{{600, 610, 640, 540, -0.2, -0.06, 0.59, 0, 0}});
  std::string error;
  EXPECT_TRUE(validateCameraCalibrationForImage(params, 1280, 1088, error)) << error;  // field images
  EXPECT_TRUE(validateCameraCalibrationForImage(params, 1280, 1080, error)) << error;
  EXPECT_FALSE(validateCameraCalibrationForImage(params, 600, 500, error));  // principal point outside
}

TEST(CameraCalibration, ResolvesExplicitAndFilenameCameraNames)
{
  EXPECT_EQ(cameraIndexFromName("cam2", "unused.jpg"), 2);
  EXPECT_EQ(cameraIndexFromName("auto", "/data/cam3_scene1.jpg"), 3);
  EXPECT_EQ(cameraIndexFromName("auto", "/data/2026_cam0_scene1.jpg"), 0);
  EXPECT_THROW(cameraIndexFromName("auto", "/data/cam2/image.jpg"), std::invalid_argument);
  EXPECT_THROW(cameraIndexFromName("front", "cam0_scene1.jpg"), std::invalid_argument);
}

TEST(CameraProjection, ColorsRawFisheyeIncludingValidRearHemisphere)
{
  const orbvi::TSCamera camera({{600, 610, 640, 540, -0.2, -0.06, 0.59, 0, 0}}, 115);
  pcl::PointCloud<Common::Point>::Ptr input(new pcl::PointCloud<Common::Point>);
  for (double degrees : {0.0, 105.0, 120.0}) {
    const double radians = degrees * 3.14159265358979323846 / 180.0;
    Common::Point p;
    p.x = std::sin(radians); p.y = 0; p.z = std::cos(radians);
    input->push_back(p);
  }
  const cv::Mat raw(1080, 1280, CV_8UC3, cv::Scalar(10, 20, 30));
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored(new pcl::PointCloud<pcl::PointXYZRGB>);
  projectPointCloudToImage(input, Eigen::Matrix4f::Identity(), camera, raw, colored);
  ASSERT_EQ(colored->size(), 2u);
  EXPECT_LT(colored->points[1].z, 0.0f);
  EXPECT_EQ(colored->points[1].r, 30);
  EXPECT_EQ(colored->points[1].g, 20);
  EXPECT_EQ(colored->points[1].b, 10);
}

TEST(CalibrationOutput, SavesExtrinsicsWithoutColoredOverlapAndTruncatesRecords)
{
  Params params{};
  params.output_path = "/tmp/fast_calib_output_test_" + std::to_string(static_cast<long long>(::getpid()));
  params.camera_name = "cam0";
  params.camera_config_path = "/var/lib/board-calib/camera_config.yaml";
  pcl::PointCloud<pcl::PointXYZRGB>::Ptr empty(new pcl::PointCloud<pcl::PointXYZRGB>);
  ASSERT_TRUE(saveCalibrationResults(params, Eigen::Matrix4f::Identity(), empty, cv::Mat()));
  std::ifstream extrinsics(params.output_path + "/single_calib_result.txt");
  ASSERT_TRUE(extrinsics.good());
  pcl::PointCloud<pcl::PointXYZ>::Ptr centers(new pcl::PointCloud<pcl::PointXYZ>);
  for (int i = 0; i < 4; ++i) centers->push_back(pcl::PointXYZ(i, 0, 1));
  ASSERT_TRUE(saveTargetHoleCenters(centers, centers, params));
  ASSERT_TRUE(saveTargetHoleCenters(centers, centers, params));
  std::ifstream record(params.output_path + "/circle_center_record.txt");
  std::string line;
  int records = 0;
  while (std::getline(record, line)) if (line.find("lidar_centers:") == 0) ++records;
  EXPECT_EQ(records, 1);
  std::remove((params.output_path + "/single_calib_result.txt").c_str());
  std::remove((params.output_path + "/circle_center_record.txt").c_str());
  EXPECT_EQ(::rmdir(params.output_path.c_str()), 0);
}

TEST(OutputDirectory, CreatesMissingParents)
{
  const std::string root =
      "/tmp/fast_calib_common_lib_test_" + std::to_string(static_cast<long long>(::getpid()));
  const std::string first = root + "/first";
  const std::string nested = first + "/second";

  std::string error;
  ASSERT_TRUE(ensureDirectoryTree(nested, error)) << error;

  struct stat status;
  ASSERT_EQ(::stat(nested.c_str(), &status), 0);
  EXPECT_TRUE(S_ISDIR(status.st_mode));

  EXPECT_EQ(::rmdir(nested.c_str()), 0);
  EXPECT_EQ(::rmdir(first.c_str()), 0);
  EXPECT_EQ(::rmdir(root.c_str()), 0);
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
