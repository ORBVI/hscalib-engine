#include "calibration_options.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <utility>
#include <string>
#include <vector>

namespace {

int failures = 0;

void Expect(bool condition, const std::string& message) {
  if (condition) return;
  ++failures;
  std::cerr << "FAIL: " << message << '\n';
}

void Touch(const std::filesystem::path& path) {
  std::ofstream output(path);
  output << "test";
}

void TestParsesBatchOptions() {
  const std::vector<std::string> arguments{
      "TSCM_Calib", "--dataset", "/tmp/dataset", "--target-cols", "12",
      "--target-rows", "9", "--square-size-mm", "40", "--max-images",
      "800", "--headless", "--cameras", "a,b,c", "--pairs", "b:c,a:b",
      "--reference", "b"};
  CalibrationOptions options;
  std::string reason;
  Expect(ParseCalibrationOptions(arguments, &options, &reason),
         "valid options must parse: " + reason);
  Expect(options.dataset_path == "/tmp/dataset", "dataset path");
  Expect(options.target_columns == 12, "target columns");
  Expect(options.target_rows == 9, "target rows");
  Expect(options.square_size_mm == 40.0, "square size");
  Expect(options.max_images == 800, "max images");
  Expect(options.headless, "headless flag");
  Expect(options.output_path == "/tmp/dataset/results/tscm_physical.yaml",
         "default output path");
  Expect(options.report_path == "/tmp/dataset/results/tscm_report.json",
         "default report path");
  Expect((options.cameras == std::vector<std::string>{"a", "b", "c"}), "camera names in order");
  Expect((options.pairs == std::vector<std::pair<std::size_t, std::size_t>>{{1, 2}, {0, 1}}),
         "pairs as indices, in the given order");
  Expect(options.reference == 1, "reference camera index");
}

void TestCameraLayout() {
  CalibrationOptions options;
  std::string reason;
  const auto parse = [&](std::vector<std::string> extra) {
    std::vector<std::string> arguments{"TSCM_Calib", "--dataset", "/tmp/d"};
    arguments.insert(arguments.end(), extra.begin(), extra.end());
    return ParseCalibrationOptions(arguments, &options, &reason);
  };
  Expect(!parse({}) && reason == "cameras_required", "cameras are required");
  Expect(!parse({"--cameras", "a,b"}) && reason == "pairs_required",
         "pairs are required with more than one camera");
  Expect(parse({"--cameras", "solo"}) && options.cameras.size() == 1 && options.reference == 0,
         "one camera needs no pairs: " + reason);
  Expect(parse({"--cameras", "a,b,c,d,e,f", "--pairs", "a:b,b:c,c:d,d:e,e:f"}) &&
             options.reference == 0 && options.pairs.size() == 5,
         "six cameras in a chain, first camera is the default reference: " + reason);
  Expect(!parse({"--cameras", "a,b,c", "--pairs", "a:b"}) &&
             reason == "pairs_do_not_connect_cameras",
         "every camera must be connected to the reference");
  Expect(!parse({"--cameras", "a,a", "--pairs", "a:a"}) && reason == "cameras_invalid",
         "duplicate camera names");
  Expect(!parse({"--cameras", "a,b", "--pairs", "a:b,b:a"}) && reason == "pairs_invalid",
         "a pair listed twice");
  Expect(!parse({"--cameras", "a,b", "--pairs", "a:x"}) && reason == "pairs_invalid",
         "pair with an unknown camera");
  Expect(!parse({"--cameras", "a,b", "--pairs", "a:b", "--reference", "x"}) &&
             reason == "reference_invalid",
         "unknown reference camera");
  Expect(!parse({"--cameras", "a,../b", "--pairs", "a:../b"}) && reason == "cameras_invalid",
         "camera names are single directory names");
  Expect(!parse({"--cameras", "a,,b", "--pairs", "a:b"}) && reason == "cameras_invalid",
         "empty camera name");
  std::string many;
  for (int i = 0; i < 17; ++i) many += (i ? "," : "") + std::to_string(i);
  Expect(!parse({"--cameras", many}) && reason == "cameras_invalid", "at most 16 cameras");
}

void TestRejectsMissingAndInvalidOptions() {
  CalibrationOptions options;
  std::string reason;
  Expect(!ParseCalibrationOptions({"TSCM_Calib", "--headless"}, &options,
                                  &reason),
         "dataset is required");
  Expect(reason == "dataset_path_required", "missing dataset reason");
  Expect(!ParseCalibrationOptions(
             {"TSCM_Calib", "--dataset", "/tmp/d", "--target-cols", "2"},
             &options, &reason),
         "invalid board size rejected");
  Expect(reason == "target_columns_invalid", "invalid target reason");
}

void TestDiscoversOnlySynchronizedRoleImages() {
  const auto root = std::filesystem::temp_directory_path() /
                    "tscm_calibration_options_test";
  std::filesystem::remove_all(root);
  for (const std::string role : {"front", "right", "rear", "left"}) {
    std::filesystem::create_directories(root / "frames" / role);
    for (int index = 0; index < 5; ++index) {
      Touch(root / "frames" / role / (std::to_string(index) + ".pgm"));
    }
  }
  Touch(root / "frames" / "front" / "front-only.pgm");
  std::filesystem::remove(root / "frames" / "left" / "3.pgm");

  CalibrationOptions options;
  options.dataset_path = root;
  options.max_images = 2;
  options.cameras = {"front", "right", "rear", "left"};
  std::vector<SynchronizedImageSet> images;
  std::string reason;
  Expect(DiscoverSynchronizedImageSets(options, &images, &reason),
         "discover synchronized images: " + reason);
  Expect(images.size() == 2, "max-images evenly reduces common frames");
  if (images.size() == 2) {
    Expect(images[0].key == "0", "first evenly selected key");
    Expect(images[1].key == "4", "last evenly selected key");
    Expect(images[0].paths[0].filename() == "0.pgm", "front path");
    Expect(images[0].paths[3].filename() == "0.pgm", "left path");
  }
  std::filesystem::remove_all(root);
}

}  // namespace

int main() {
  TestParsesBatchOptions();
  TestRejectsMissingAndInvalidOptions();
  TestCameraLayout();
  TestDiscoversOnlySynchronizedRoleImages();
  if (failures != 0) {
    std::cerr << failures << " calibration option tests failed\n";
    return 1;
  }
  std::cout << "all calibration option tests passed\n";
  return 0;
}
