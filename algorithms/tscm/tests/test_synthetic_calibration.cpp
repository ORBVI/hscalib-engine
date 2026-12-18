// SPDX-License-Identifier: MPL-2.0
// Calibration on synthetic corner observations with known truth: four cameras, one board,
// Gaussian corner noise and a few gross outliers. Tolerances are documented in DESIGN.md.
#include "synthetic_scene.hpp"

#include <cstdio>
#include <cstdlib>
#include <random>

namespace {

int failures = 0;
void Expect(bool condition, const char* what, double value) {
    std::printf("  %-52s %10.4f %s\n", what, value, condition ? "ok" : "FAIL");
    if (!condition) ++failures;
}

}  // namespace

int main() {
    using namespace tscm;
    using namespace tscm::synthetic;
    const Rig rig = StationARig();
    const BoardSpec spec;
    std::mt19937 random(20261218);
    const int pose_count = std::getenv("TSCM_TEST_POSES") ? std::atoi(std::getenv("TSCM_TEST_POSES")) : 160;
    const auto poses = BoardPoses(rig, spec, pose_count, random);
    const auto noise = [](std::mt19937& r) { return Normal(r, 0.3); };  // px, about what real detections show

    std::vector<CameraData> cameras(4);
    for (int c = 0; c < 4; ++c) {
        cameras[c].width = rig.width;
        cameras[c].height = rig.height;
    }
    int outliers = 0;
    for (std::size_t f = 0; f < poses.size(); ++f) {
        for (int c = 0; c < 4; ++c) {
            std::vector<cv::Point2d> corners;
            if (!ProjectCorners(rig, c, poses[f], spec, &corners)) continue;
            for (auto& p : corners) p += cv::Point2d(noise(random), noise(random));
            if (f % 37 == 5) {  // a mis-detected board: shift a corner block by 6 px
                for (std::size_t k = 0; k < 20; ++k) corners[k].x += 6.0;
                ++outliers;
            }
            cameras[c].views.push_back({static_cast<int>(f), corners});
        }
    }
    SolverOptions options;
    options.threads = 4;
    if (std::getenv("TSCM_TEST_VERBOSE")) options.log = [](const std::string& line) { std::printf("%s\n", line.c_str()); };
    if (const char* it = std::getenv("TSCM_TEST_ITERATIONS")) options.max_iterations = std::atoi(it);
    std::vector<MonocularResult> mono(4);
    for (int c = 0; c < 4; ++c) {
        std::string why;
        if (!CalibrateMonocular(cameras[c], spec.columns, spec.rows, spec.square_mm, options, &mono[c], &why)) {
            std::printf("monocular calibration %d failed: %s\n", c, why.c_str());
            return 1;
        }
    }
    RigResult result;
    std::string why;
    if (!CalibrateRig(cameras, mono, spec.columns, spec.rows, spec.square_mm, options, &result, &why)) {
        std::printf("rig calibration failed: %s\n", why.c_str());
        return 1;
    }
    std::printf("synthetic rig: %zu board poses, %d corrupted views, corner noise 0.3 px\n",
                poses.size(), outliers);
    for (int c = 0; c < 4; ++c) {
        const auto& t = rig.intrinsics[c];
        const auto& e = result.intrinsics[c];
        std::printf("camera %d: views %zu\n", c, result.frames[c].size());
        // f, xi, lambda and alpha are nearly interchangeable in the Triple Sphere model (to
        // first order only xi + lambda matters, and f / alpha compensate); they are reported,
        // and the projection function they define is what is checked (see DESIGN.md).
        std::printf("    parameter differences: fx %+.2f fy %+.2f xi %+.4f lambda %+.4f alpha %+.5f\n",
                    e[kFx] - t[kFx], e[kFy] - t[kFy], e[kXi] - t[kXi], e[kLambda] - t[kLambda],
                    e[kAlpha] - t[kAlpha]);
        Expect(std::abs(e[kCx] - t[kCx]) < 0.5, "cx error (px) < 0.5", e[kCx] - t[kCx]);
        Expect(std::abs(e[kCy] - t[kCy]) < 0.5, "cy error (px) < 0.5", e[kCy] - t[kCy]);
        for (double angle : {60.0, 80.0, 90.0, 100.0, 110.0})
            std::printf("    model difference up to %.0f deg: %.4f px\n", angle,
                        ModelDifferencePx(t, e, rig.width, rig.height, angle));
        const double model = ModelDifferencePx(t, e, rig.width, rig.height, 100.0);
        Expect(model < 0.35, "model difference up to 100 deg (px) < 0.35", model);
        Expect(RotationDifferenceDeg(rig.camera_rig[c], result.camera_rig[c]) < 0.05,
               "extrinsic rotation error (deg) < 0.05",
               RotationDifferenceDeg(rig.camera_rig[c], result.camera_rig[c]));
        Expect(TranslationDifferenceMm(rig.camera_rig[c], result.camera_rig[c]) < 0.5,
               "extrinsic camera centre error (mm) < 0.5",
               TranslationDifferenceMm(rig.camera_rig[c], result.camera_rig[c]));
        Expect(result.camera_mean_error_px[c] < 0.45, "mean reprojection error (px) < 0.45",
               result.camera_mean_error_px[c]);
    }
    // 0.3 px Gaussian noise per axis gives a mean distance of 0.3 * sqrt(pi / 2) = 0.376 px.
    Expect(result.mean_error_px > 0.30 && result.mean_error_px < 0.45,
           "overall mean reprojection error near 0.376 px", result.mean_error_px);
    if (failures) {
        std::printf("%d synthetic calibration checks failed\n", failures);
        return 1;
    }
    std::printf("synthetic calibration tests passed\n");
    return 0;
}
