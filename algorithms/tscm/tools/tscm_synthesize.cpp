// SPDX-License-Identifier: MPL-2.0
// Synthetic multi-camera data with ground truth, and a checker for calibration results.
//   tscm_synthesize render --out DIR [--cameras N (default 4)] [--frames N] [--seed S]
//       [--noise SIGMA] [--blur SIGMA] [--max-roll-deg D]  (in-plane board rotation limit; 180 = any)
//       writes DIR/frames/cam<i>/<n>.jpg, DIR/truth.yaml (camera names, intrinsics, T_camera_rig
//       with camera 0 as the rig) and DIR/truth_corners.csv (true corners of every fully visible
//       board, TSCM order). Four cameras are the station A rig; see synthetic::TestRig.
//   tscm_synthesize verify --truth DIR/truth.yaml --result tscm_physical.yaml
//       [--max-model-px X] [--max-rotation-deg X] [--max-translation-mm X]
//       [--max-incidence-deg A (default 100: the angle up to which rendered datasets have corners)]
//       [--width W --height H]  (either file may be a result YAML)
//       prints the differences and exits 1 when a tolerance is exceeded. The truth is expressed in
//       the frame of the result's reference_camera.
#include "synthetic_scene.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using namespace tscm;
using namespace tscm::synthetic;

namespace {

std::string Arg(const std::vector<std::string>& args, const std::string& name, const std::string& fallback) {
    for (std::size_t i = 0; i + 1 < args.size(); ++i)
        if (args[i] == name) return args[i + 1];
    return fallback;
}

cv::Mat PoseMatrix(const Pose& pose) {
    cv::Mat m = cv::Mat::eye(4, 4, CV_64F);
    const cv::Matx33d R = pose.R();
    const cv::Vec3d t = pose.t();
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) m.at<double>(r, c) = R(r, c);
        m.at<double>(r, 3) = t[r];
    }
    return m;
}

Pose PoseFromMatrix(const cv::Mat& m) {
    cv::Matx33d R;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) R(r, c) = m.at<double>(r, c);
    return Pose::FromRt(R, {m.at<double>(0, 3), m.at<double>(1, 3), m.at<double>(2, 3)});
}

int Render(const std::vector<std::string>& args) {
    const fs::path out = Arg(args, "--out", "");
    if (out.empty()) { std::fprintf(stderr, "--out required\n"); return 2; }
    const int frames = std::stoi(Arg(args, "--frames", "60"));
    const unsigned seed = static_cast<unsigned>(std::stoul(Arg(args, "--seed", "1")));
    RenderOptions options;
    options.noise_sigma = std::stod(Arg(args, "--noise", "2.0"));
    options.blur_sigma_px = std::stod(Arg(args, "--blur", "0.6"));
    const int count = std::stoi(Arg(args, "--cameras", "4"));
    if (count < 1 || count > 16) { std::fprintf(stderr, "--cameras must be 1..16\n"); return 2; }
    const Rig rig = TestRig(count);
    std::vector<std::string> names;
    for (int c = 0; c < count; ++c) names.push_back("cam" + std::to_string(c));
    const BoardSpec spec;
    std::mt19937 random(seed);
    const double max_roll = std::stod(Arg(args, "--max-roll-deg", "180"));
    const auto poses = BoardPoses(rig, spec, frames, random, kMaxBoardIncidenceDeg, max_roll);
    for (const auto& name : names) fs::create_directories(out / "frames" / name);

    cv::FileStorage truth((out / "truth.yaml").string(), cv::FileStorage::WRITE);
    truth << "description" << "synthetic rig; T_camera_rig maps rig (camera 0) into camera, mm";
    truth << "width" << rig.width << "height" << rig.height;
    truth << "camera_names" << names;
    for (int c = 0; c < count; ++c) {
        truth << ("cam" + std::to_string(c)) << cv::Mat(1, 9, CV_64F, const_cast<double*>(rig.intrinsics[c].data())).clone();
        truth << ("T_camera_rig" + std::to_string(c)) << PoseMatrix(rig.camera_rig[c]);
    }
    truth.release();

    std::ofstream csv(out / "truth_corners.csv");
    csv << "role,frame,index,x,y\n";
    csv.precision(10);
    std::mutex csv_mutex;
    std::atomic<int> next{0};
    auto worker = [&](unsigned thread_seed) {
        std::mt19937 local(thread_seed);
        for (int job = next++; job < frames * count; job = next++) {
            const int f = job / count, c = job % count;
            local.seed(seed * 7919u + static_cast<unsigned>(job));
            const cv::Mat image = synthetic::Render(rig, c, poses[f], spec, options, local);
            cv::imwrite((out / "frames" / names[c] / (std::to_string(f) + ".jpg")).string(), image,
                        {cv::IMWRITE_JPEG_QUALITY, 95});
            std::vector<cv::Point2d> corners;
            if (ProjectCorners(rig, c, poses[f], spec, &corners)) {
                std::lock_guard<std::mutex> guard(csv_mutex);
                for (std::size_t k = 0; k < corners.size(); ++k)
                    csv << names[c] << ',' << f << ',' << k << ',' << corners[k].x << ',' << corners[k].y << '\n';
            }
        }
    };
    std::vector<std::thread> threads;
    const unsigned workers = std::max(1u, std::thread::hardware_concurrency());
    for (unsigned t = 0; t < workers; ++t) threads.emplace_back(worker, seed + t);
    for (auto& thread : threads) thread.join();
    std::printf("rendered %d frames x %d cameras into %s\n", frames, count, out.string().c_str());
    return 0;
}

int Verify(const std::vector<std::string>& args) {
    const double max_model = std::stod(Arg(args, "--max-model-px", "0.5"));
    const double max_rotation = std::stod(Arg(args, "--max-rotation-deg", "0.1"));
    const double max_translation = std::stod(Arg(args, "--max-translation-mm", "1.0"));
    cv::FileStorage truth(Arg(args, "--truth", ""), cv::FileStorage::READ);
    cv::FileStorage result(Arg(args, "--result", ""), cv::FileStorage::READ);
    if (!truth.isOpened() || !result.isOpened()) { std::fprintf(stderr, "cannot read inputs\n"); return 2; }
    // Either file may be a truth.yaml or a tscm_physical.yaml (3x4 or 4x4 transforms).
    const int width = truth["width"].empty() ? std::stoi(Arg(args, "--width", "1280")) : static_cast<int>(truth["width"]);
    const int height = truth["height"].empty() ? std::stoi(Arg(args, "--height", "1080")) : static_cast<int>(truth["height"]);
    // Default: the incidence range covered by rendered corners. Beyond it the model is
    // extrapolated, and equally good fits of the data may differ there by more than the tolerance.
    const double max_angle = std::stod(Arg(args, "--max-incidence-deg", std::to_string(kMaxBoardIncidenceDeg)));
    bool ok = true;
    std::printf("%-6s %10s %10s %10s %10s %10s %10s %10s %12s %10s %10s\n", "camera", "dfx", "dfy",
                "dcx", "dcy", "dxi", "dlambda", "dalpha", "model_px", "rot_deg", "pos_mm");
    std::vector<std::string> names, result_names;
    truth["camera_names"] >> names;
    result["camera_role_order"] >> result_names;
    if (names.empty()) names = result_names;
    if (result_names.empty()) result_names = names;
    if (names.empty() || names != result_names) { std::fprintf(stderr, "camera names differ\n"); return 2; }
    std::string reference_name;
    result["reference_camera"] >> reference_name;
    std::size_t reference = 0;
    while (!reference_name.empty() && reference < names.size() && names[reference] != reference_name) ++reference;
    if (reference == names.size()) { std::fprintf(stderr, "unknown reference camera\n"); return 2; }
    const auto pose = [&](cv::FileStorage& file, std::size_t c, Pose* out) {
        cv::Mat T;
        file["T_camera_rig" + std::to_string(c)] >> T;
        if (T.cols != 4 || T.rows < 3) return false;
        *out = PoseFromMatrix(T);
        return true;
    };
    Pose truth_reference;
    if (!pose(truth, reference, &truth_reference)) { std::fprintf(stderr, "camera %zu missing\n", reference); return 2; }
    for (std::size_t c = 0; c < names.size(); ++c) {
        cv::Mat t, e;
        truth["cam" + std::to_string(c)] >> t;
        result["cam" + std::to_string(c)] >> e;
        Pose pt, pe;
        if (t.total() != 9 || e.total() != 9 || !pose(truth, c, &pt) || !pose(result, c, &pe)) {
            std::fprintf(stderr, "camera %zu missing\n", c);
            return 2;
        }
        // Truth in the reference camera's frame: T_c_ref = T_c_rig * T_rig_ref.
        pt = pt * truth_reference.Inverse();
        Intrinsics ti{}, ei{};
        for (int k = 0; k < 9; ++k) { ti[k] = t.at<double>(k); ei[k] = e.at<double>(k); }
        const double model = ModelDifferencePx(ti, ei, width, height, max_angle);
        const double rotation = RotationDifferenceDeg(pt, pe);
        const double translation = TranslationDifferenceMm(pt, pe);
        std::printf("%-6s %10.3f %10.3f %10.3f %10.3f %10.4f %10.4f %10.5f %12.3f %10.4f %10.3f\n",
                    names[c].c_str(), ei[kFx] - ti[kFx], ei[kFy] - ti[kFy], ei[kCx] - ti[kCx],
                    ei[kCy] - ti[kCy], ei[kXi] - ti[kXi], ei[kLambda] - ti[kLambda],
                    ei[kAlpha] - ti[kAlpha], model, rotation, translation);
        ok = ok && model <= max_model && rotation <= max_rotation && translation <= max_translation;
    }
    std::printf("%s (tolerances: model %.3f px up to %.0f deg, rotation %.3f deg, camera centre %.3f mm)\n",
                ok ? "within tolerance" : "TOLERANCE EXCEEDED", max_model, max_angle, max_rotation, max_translation);
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string> args(argv, argv + argc);
    if (args.size() >= 2 && args[1] == "render") return Render(args);
    if (args.size() >= 2 && args[1] == "verify") return Verify(args);
    std::fprintf(stderr, "usage: tscm_synthesize render --out DIR [--cameras N] [--frames N] [--seed S] [--noise SIGMA] [--blur SIGMA]\n"
                         "       tscm_synthesize verify --truth truth.yaml --result tscm_physical.yaml\n");
    return 2;
}
