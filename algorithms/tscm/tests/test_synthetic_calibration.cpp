// SPDX-License-Identifier: MPL-2.0
// Calibration on synthetic corner observations with known truth: rigs of two, three, four and six
// cameras (and a reference camera other than camera 0), one board, Gaussian corner noise and a
// few gross outliers. Tolerances are documented in DESIGN.md.
#include "synthetic_scene.hpp"

#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace {

int failures = 0;
void Expect(bool condition, const char* what, double value) {
    std::printf("  %-52s %10.4f %s\n", what, value, condition ? "ok" : "FAIL");
    if (!condition) ++failures;
}

struct Case {
    const char* name;
    int cameras;
    std::size_t reference;
    int poses;
};

// Ring pairs (i, i + 1); two cameras form one pair.
std::vector<std::pair<std::size_t, std::size_t>> RingPairs(int count) {
    std::vector<std::pair<std::size_t, std::size_t>> pairs;
    for (int i = 0; i < count && count > 1; ++i) {
        if (count == 2 && i == 1) break;
        pairs.emplace_back(i, (i + 1) % count);
    }
    return pairs;
}

bool Run(const Case& test) {
    using namespace tscm;
    using namespace tscm::synthetic;
    const Rig rig = TestRig(test.cameras);
    const BoardSpec spec;
    const std::size_t n = rig.intrinsics.size();
    std::mt19937 random(20261218);
    const int pose_count = std::getenv("TSCM_TEST_POSES") ? std::atoi(std::getenv("TSCM_TEST_POSES")) : test.poses;
    const auto poses = BoardPoses(rig, spec, pose_count, random);
    const auto noise = [](std::mt19937& r) { return Normal(r, 0.3); };  // px, about what real detections show

    std::vector<CameraData> cameras(n);
    for (auto& camera : cameras) {
        camera.width = rig.width;
        camera.height = rig.height;
    }
    int outliers = 0;
    for (std::size_t f = 0; f < poses.size(); ++f) {
        for (std::size_t c = 0; c < n; ++c) {
            std::vector<cv::Point2d> corners;
            if (!ProjectCorners(rig, static_cast<int>(c), poses[f], spec, &corners)) continue;
            for (auto& p : corners) {
                // Sequenced draws: argument evaluation order is unspecified (GCC and Clang differ).
                const double dx = noise(random);
                const double dy = noise(random);
                p += cv::Point2d(dx, dy);
            }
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
    std::vector<MonocularResult> mono(n);
    for (std::size_t c = 0; c < n; ++c) {
        std::string why;
        if (!CalibrateMonocular(cameras[c], spec.columns, spec.rows, spec.square_mm, options, &mono[c], &why)) {
            std::printf("%s: monocular calibration %zu failed: %s\n", test.name, c, why.c_str());
            return false;
        }
    }
    RigLayout layout;
    layout.reference = test.reference;
    layout.pairs = RingPairs(test.cameras);
    RigResult result;
    std::string why;
    if (!CalibrateRig(cameras, mono, spec.columns, spec.rows, spec.square_mm, options, layout, &result, &why)) {
        std::printf("%s: rig calibration failed: %s\n", test.name, why.c_str());
        return false;
    }
    const int before = failures;
    std::printf("%s: %zu cameras, reference camera %zu, %zu board poses, %d corrupted views, corner noise 0.3 px\n",
                test.name, n, test.reference, poses.size(), outliers);
    // Truth in the reference camera's frame: T_c_ref = T_c_rig * T_rig_ref.
    const Pose rig_reference = rig.camera_rig[test.reference].Inverse();
    Expect(RotationDifferenceDeg(Pose{}, result.camera_rig[test.reference]) < 1e-9 &&
               TranslationDifferenceMm(Pose{}, result.camera_rig[test.reference]) < 1e-9,
           "reference camera is the rig frame", 0.0);
    for (std::size_t c = 0; c < n; ++c) {
        const auto& t = rig.intrinsics[c];
        const auto& e = result.intrinsics[c];
        const Pose truth = rig.camera_rig[c] * rig_reference;
        std::printf("camera %zu: views %zu\n", c, result.frames[c].size());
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
        Expect(RotationDifferenceDeg(truth, result.camera_rig[c]) < 0.05,
               "extrinsic rotation error (deg) < 0.05", RotationDifferenceDeg(truth, result.camera_rig[c]));
        Expect(TranslationDifferenceMm(truth, result.camera_rig[c]) < 0.5,
               "extrinsic camera centre error (mm) < 0.5", TranslationDifferenceMm(truth, result.camera_rig[c]));
        Expect(result.camera_mean_error_px[c] < 0.45, "mean reprojection error (px) < 0.45",
               result.camera_mean_error_px[c]);
    }
    // 0.3 px Gaussian noise per axis gives a mean distance of 0.3 * sqrt(pi / 2) = 0.376 px.
    Expect(result.mean_error_px > 0.30 && result.mean_error_px < 0.45,
           "overall mean reprojection error near 0.376 px", result.mean_error_px);
    return failures == before;
}

}  // namespace

int main(int argc, char** argv) {
    // The four-camera case is the station A rig the earlier single-case test used (same seed
    // and pose count). An argument selects one case by name.
    const Case cases[] = {
        {"four", 4, 0, 160},
        {"two", 2, 0, 120},
        {"three_reference_1", 3, 1, 120},
        {"six", 6, 0, 200},
    };
    bool ok = true;
    for (const auto& test : cases) {
        if (argc > 1 && std::string(argv[1]) != test.name) continue;
        ok = Run(test) && ok;
    }
    if (!ok || failures) {
        std::printf("%d synthetic calibration checks failed\n", failures);
        return 1;
    }
    std::printf("synthetic calibration tests passed\n");
    return 0;
}
