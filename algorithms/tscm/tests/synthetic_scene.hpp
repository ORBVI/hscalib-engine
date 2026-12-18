// SPDX-License-Identifier: MPL-2.0
// Synthetic four-fisheye rig with known ground truth, for tests and the comparison tools.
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
};

// Four outward-looking cameras on a 134 mm square body (front, right, rear, left), with
// intrinsics in the range of the station A lenses and a few degrees of mounting error.
Rig StationARig();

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
                             std::mt19937& random, double max_incidence_deg = 100.0,
                             double max_roll_deg = 180.0);

// Projects the board corners into camera `camera`; false if any corner is not visible
// (outside the valid region, the image, or beyond `max_incidence_deg`).
bool ProjectCorners(const Rig& rig, int camera, const Pose& rig_board, const BoardSpec& board,
                    std::vector<cv::Point2d>* corners, double max_incidence_deg = 100.0);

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
