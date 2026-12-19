// SPDX-License-Identifier: MPL-2.0
// Synthetic multi-fisheye rigs with known ground truth, for tests and the comparison tools.
#pragma once

#include "camera_calibration.hpp"

#include <opencv2/core.hpp>

#include <random>
#include <string>
#include <vector>

namespace tscm::synthetic {

struct Rig {
    int width = 1280;
    int height = 1080;
    std::vector<Intrinsics> intrinsics;  // per camera
    std::vector<Pose> camera_rig;        // T_camera_rig; camera 0 is the rig frame
    cv::Vec3d centre{0, 0, 0};           // body centre in the rig frame; boards are placed around it
};

// Four outward-looking cameras on a 134 mm square body, with intrinsics in the range of the
// station A lenses and a few degrees of mounting error.
Rig StationARig();

// Outward-looking cameras on a 134 mm circle at the given yaw angles (degrees; the first is 0
// and is the rig frame), intrinsics taken in turn from StationARig and a few degrees of
// mounting error on every other camera.
Rig RingRig(const std::vector<double>& yaw_deg);

// The cameras StationARig (4) or RingRig uses for `count` cameras: four is StationARig, two
// cameras are 90 degrees apart, otherwise evenly spaced.
Rig TestRig(int count);

// Portable random numbers. The standard distributions (uniform_real_distribution,
// normal_distribution) are implementation-defined, so one seed gives different scenes with
// libc++, libstdc++ and MSVC. These use only the raw std::mt19937 output, which the standard
// fixes, so every platform renders the same scenes.
double Uniform01(std::mt19937& random);              // [0, 1), 53 random bits
double Normal(std::mt19937& random, double sigma);   // zero mean, Box-Muller

// Largest incidence angle at which rendered datasets contain board corners. A calibration has no
// information about the lens beyond it, so results are compared with the truth up to this angle.
constexpr double kMaxBoardIncidenceDeg = 100.0;

struct BoardSpec {
    int columns = 11;
    int rows = 8;
    double square_mm = 50.0;
    double margin_mm = 25.0;  // white border around the squares
};

// Random board poses (T_rig_board) around the rig. Each pose is accepted when at least one
// camera sees every corner inside the image with at most `max_incidence_deg` incidence.
// `max_roll_deg` limits the in-plane rotation of the board about its normal (180: any).
std::vector<Pose> BoardPoses(const Rig& rig, const BoardSpec& board, int count,
                             std::mt19937& random, double max_incidence_deg = kMaxBoardIncidenceDeg,
                             double max_roll_deg = 180.0);

// Projects the board corners into camera `camera`; false if any corner is not visible
// (outside the valid region, the image, or beyond `max_incidence_deg`).
bool ProjectCorners(const Rig& rig, int camera, const Pose& rig_board, const BoardSpec& board,
                    std::vector<cv::Point2d>* corners, double max_incidence_deg = kMaxBoardIncidenceDeg);

struct RenderOptions {
    int supersampling = 4;        // samples per pixel axis
    double blur_sigma_px = 0.6;   // optical blur
    double noise_sigma = 2.0;     // grey levels
    double fov_limit_deg = 118.0; // image is black beyond this incidence (lens circle)
};

// Renders the board as seen by camera `camera` (8-bit grey).
cv::Mat Render(const Rig& rig, int camera, const Pose& rig_board, const BoardSpec& board,
               const RenderOptions& options, std::mt19937& random);

// Largest pixel distance between two camera models over the image area that both map to
// incidence angles up to `max_incidence_deg` (compares the functions, not the parameters).
double ModelDifferencePx(const Intrinsics& a, const Intrinsics& b, int width, int height,
                         double max_incidence_deg);

// Rotation angle (deg) and translation distance (mm) between two poses.
double RotationDifferenceDeg(const Pose& a, const Pose& b);
double TranslationDifferenceMm(const Pose& a, const Pose& b);

}  // namespace tscm::synthetic
