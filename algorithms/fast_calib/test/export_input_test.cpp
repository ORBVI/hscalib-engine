// ROS-free input layer: JSON parameters and SDK station-B export reading.
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "data_preprocess.hpp"

namespace fs = std::filesystem;

namespace {
fs::path freshDirectory(const std::string& name) {
  const fs::path path = fs::temp_directory_path() /
      ("fast_calib_export_test_" + name + "_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()));
  fs::remove_all(path);
  fs::create_directories(path);
  return path;
}

void writeText(const fs::path& path, const std::string& text) {
  std::ofstream(path) << text;
}

struct RawPoint { std::uint32_t offset; float x, y, z; std::uint8_t reflectivity, tag, line; };

std::vector<unsigned char> livoxPayload(const std::vector<RawPoint>& points, std::uint64_t timebase = 7) {
  std::vector<unsigned char> bytes(16 + points.size() * 19);
  const std::uint32_t count = static_cast<std::uint32_t>(points.size());
  std::memcpy(bytes.data(), &timebase, 8);
  std::memcpy(bytes.data() + 8, &count, 4);
  bytes[12] = 1;  // lidar_id, reserved bytes stay zero
  for (std::size_t i = 0; i < points.size(); ++i) {
    unsigned char* raw = bytes.data() + 16 + i * 19;
    std::memcpy(raw, &points[i].offset, 4);
    std::memcpy(raw + 4, &points[i].x, 4);
    std::memcpy(raw + 8, &points[i].y, 4);
    std::memcpy(raw + 12, &points[i].z, 4);
    raw[16] = points[i].reflectivity;
    raw[17] = points[i].tag;
    raw[18] = points[i].line;
  }
  return bytes;
}

void writeBytes(const fs::path& path, const std::vector<unsigned char>& bytes) {
  std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

// Two frames listed out of time order; the reader must restore time order.
fs::path writeExport(const std::string& name, const std::string& point_count = "3",
                     const std::string& second_path = "clouds/0.livox", bool bare_integers = false) {
  const std::string q = bare_integers ? "" : "\"";
  const fs::path root = freshDirectory(name);
  fs::create_directories(root / "clouds");
  writeBytes(root / "clouds/0.livox", livoxPayload({{0, 1.5f, -2.25f, 0.125f, 200, 0, 3},
                                                    {1, 4.0f, 5.0f, 6.0f, 17, 0, 1}}));
  writeBytes(root / "clouds/1.livox", livoxPayload({{0, -7.0f, 8.5f, 9.75f, 99, 16, 2}}));
  writeText(root / "export.json",
            "{\"schema_version\":\"hscalib-b-export-v1\",\"static_position_required\":1,\"images\":[],"
            "\"clouds\":[{\"path\":\"clouds/1.livox\",\"timestamp_ns\":" + q + "1791946547039408001" + q + ",\"frame_id\":\"livox\"},"
            "{\"path\":\"" + second_path + "\",\"timestamp_ns\": " + q + "1791946547039408000" + q + ",\"frame_id\":\"livox\"}],"
            "\"point_count\":" + q + point_count + q + ",\"complete\":1,\"cloud_preview\":[]}");
  cv::imwrite((root / "cam0.png").string(), cv::Mat(4, 4, CV_8UC3, cv::Scalar(1, 2, 3)));
  return root;
}

Params paramsFor(const fs::path& root) {
  Params params{};
  params.image_path = (root / "cam0.png").string();
  params.lidar_export_dir = root.string();
  return params;
}
}  // namespace

TEST(JsonParamSource, FollowsRosParamTypeRules) {
  const fs::path root = freshDirectory("params");
  writeText(root / "params.json",
            "{\"camera_width\":1280,\"marker_size\":1,\"circle_radius\":0.12,\"publish_debug\":true,"
            "\"use_auto_lidar_roi\":false,\"camera_name\":\"cam2\",\"marker_ids\":[1,2,4,3],"
            "\"cameras\":{\"cam2\":{\"topic\":\"/front\"}},\"camera_height\":1080.5}");
  JsonParamSource source((root / "params.json").string());
  int width = 0, height = 0;
  double size = 0, radius = 0;
  bool debug = false, roi = true;
  std::string name, topic;
  std::vector<int> ids;
  EXPECT_TRUE(source.getParam("camera_width", width));
  EXPECT_EQ(width, 1280);
  EXPECT_TRUE(source.getParam("marker_size", size));  // int widens to double, as in XmlRpc
  EXPECT_DOUBLE_EQ(size, 1.0);
  EXPECT_TRUE(source.getParam("circle_radius", radius));
  EXPECT_DOUBLE_EQ(radius, 0.12);
  EXPECT_FALSE(source.getParam("camera_height", height));  // real does not narrow to int
  EXPECT_TRUE(source.getParam("publish_debug", debug));
  EXPECT_TRUE(debug);
  EXPECT_TRUE(source.getParam("use_auto_lidar_roi", roi));
  EXPECT_FALSE(roi);
  EXPECT_TRUE(source.getParam("camera_name", name));
  EXPECT_EQ(name, "cam2");
  EXPECT_TRUE(source.getParam("cameras/cam2/topic", topic));
  EXPECT_EQ(topic, "/front");
  EXPECT_FALSE(source.getParam("cameras/cam3/topic", topic));
  EXPECT_TRUE(source.getParam("marker_ids", ids));
  EXPECT_EQ(ids, (std::vector<int>{1, 2, 4, 3}));
  int fallback = 0;
  EXPECT_FALSE(source.param("missing", fallback, 42));
  EXPECT_EQ(fallback, 42);
}

TEST(JsonParamSource, LoadsFrontendParameters) {
  const fs::path root = freshDirectory("frontend");
  writeText(root / "params.json",
            "{\"lidar_export_dir\":\"/data/export\",\"marker_ids\":[4,3,2,1],\"lidar_forward_axis\":\"+x\","
            "\"lidar_up_axis\":\"-y\",\"use_auto_lidar_roi\":true,\"x_min\":0.5,\"min_detected_markers\":2}");
  JsonParamSource source((root / "params.json").string());
  const Params params = loadParameters(source);
  EXPECT_EQ(params.lidar_export_dir, "/data/export");
  EXPECT_EQ(params.marker_ids, (std::array<int, 4>{{4, 3, 2, 1}}));
  EXPECT_EQ(params.lidar_forward_axis, "+x");
  EXPECT_EQ(params.lidar_up_axis, "-y");
  EXPECT_TRUE(params.use_auto_lidar_roi);
  EXPECT_DOUBLE_EQ(params.x_min, 0.5);
  EXPECT_DOUBLE_EQ(params.x_max, 3.0);  // unchanged ROS default
  EXPECT_EQ(params.min_detected_markers, 2);
}

TEST(JsonParamSource, RejectsUnreadableFile) {
  EXPECT_THROW(JsonParamSource("/nonexistent/fast_calib_params.json"), std::invalid_argument);
}

TEST(SdkExportInput, ReadsLivoxFramesInTimeOrder) {
  const fs::path root = writeExport("ordered");
  Params params = paramsFor(root);
  DataPreprocess data(params);
  ASSERT_EQ(data.lidar_type_, LiDARType::Solid);
  ASSERT_EQ(data.cloud_input_->size(), 3u);
  const auto& first = data.cloud_input_->points[0];
  EXPECT_FLOAT_EQ(first.x, 1.5f);
  EXPECT_FLOAT_EQ(first.y, -2.25f);
  EXPECT_FLOAT_EQ(first.z, 0.125f);
  EXPECT_FLOAT_EQ(first.intensity, 200.0f);
  EXPECT_EQ(first.ring, 3);
  EXPECT_EQ(first.scan_id, 0u);
  const auto& last = data.cloud_input_->points[2];
  EXPECT_FLOAT_EQ(last.x, -7.0f);
  EXPECT_FLOAT_EQ(last.intensity, 99.0f);
  EXPECT_EQ(last.ring, 2);
  EXPECT_EQ(last.scan_id, 1u);
}

// Historical SDK exports write the integers as bare JSON numbers.  The two timestamps differ by
// 1 ns, beyond double precision at this magnitude, so order is only right if they are read exactly.
TEST(SdkExportInput, AcceptsBareIntegerTimestampsWithoutLosingPrecision) {
  Params params = paramsFor(writeExport("bare", "3", "clouds/0.livox", true));
  DataPreprocess data(params);
  ASSERT_EQ(data.cloud_input_->size(), 3u);
  EXPECT_FLOAT_EQ(data.cloud_input_->points[0].x, 1.5f);
  EXPECT_FLOAT_EQ(data.cloud_input_->points[2].x, -7.0f);
  Params mismatch = paramsFor(writeExport("bare-count", "4", "clouds/0.livox", true));
  EXPECT_THROW(DataPreprocess bad(mismatch), std::runtime_error);
}

TEST(SdkExportInput, RejectsCountMismatchAndEscapingPaths) {
  {
    Params params = paramsFor(writeExport("count", "4"));
    EXPECT_THROW(DataPreprocess data(params), std::runtime_error);
  }
  {
    Params params = paramsFor(writeExport("escape", "3", "../outside.livox"));
    EXPECT_THROW(DataPreprocess data(params), std::runtime_error);
  }
  {
    const fs::path root = writeExport("truncated");
    auto bytes = livoxPayload({{0, 1, 2, 3, 4, 5, 6}});
    bytes.pop_back();
    writeBytes(root / "clouds/1.livox", bytes);
    Params params = paramsFor(root);
    EXPECT_THROW(DataPreprocess data(params), std::runtime_error);
  }
  {
    const fs::path root = writeExport("incomplete");
    writeText(root / "export.json", "{\"schema_version\":\"hscalib-b-export-v1\",\"complete\":0,\"clouds\":[]}");
    Params params = paramsFor(root);
    EXPECT_THROW(DataPreprocess data(params), std::runtime_error);
  }
}
