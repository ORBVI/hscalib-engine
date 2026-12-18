#include "calibration_options.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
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
      "800", "--headless"};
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
  TestDiscoversOnlySynchronizedRoleImages();
  if (failures != 0) {
    std::cerr << failures << " calibration option tests failed\n";
    return 1;
  }
  std::cout << "all calibration option tests passed\n";
  return 0;
}
