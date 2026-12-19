// SPDX-License-Identifier: MPL-2.0
// Checkerboard corner detection for fisheye images, built on OpenCV's
// cv::findChessboardCornersSB (Duda & Frese, BMVC 2018; Apache-2.0). See docs/DESIGN.md
// for why this detector was chosen and how it compares with the previous one.
#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace tscm {

struct DetectorOptions {
    // cv::CALIB_CB_NORMALIZE_IMAGE | CALIB_CB_EXHAUSTIVE | CALIB_CB_ACCURACY by default; see
    // docs/DESIGN.md section 5 for the measured effect of each flag.
    int sb_flags = -1;  // -1 selects DefaultDetectorFlags()
    // Boards whose mean black-to-white edge width (cv::estimateChessboardSharpness) exceeds
    // this many pixels are rejected as blurred; OpenCV documents ~3.0 px as the limit for
    // calibration images. 0 disables the check.
    double max_sharpness_px = 3.0;
    // Boards whose grid is locally irregular (GridIrregularity() above this value) are
    // rejected: CALIB_CB_ACCURACY occasionally pulls outer-row corners of strongly distorted
    // boards several pixels off. 0 disables the check. See docs/DESIGN.md section 5.
    double max_irregularity = 0.8;
};
int DefaultDetectorFlags();

// Largest deviation of a corner from the prediction of its neighbours along its row and its
// column, relative to the local corner spacing of its neighbours. Interior corners are predicted
// as the midpoint of their two neighbours; end corners by cubic extrapolation from the next three.
// A smooth (even strongly distorted) grid gives values around 0.1; a misplaced corner gives
// its displacement in units of the corner spacing.
double GridIrregularity(const std::vector<cv::Point2d>& corners, int columns, int rows);

// Detects a checkerboard with exactly `columns` x `rows` inner corners.
// On success `corners` holds rows * columns points, row-major (corners[r * columns + c]),
// in the TSCM corner convention (docs/DESIGN.md section 5.2):
//   * pixel coordinates with the origin at the centre of the top-left pixel (OpenCV);
//   * the column direction u = corner(0,1) - corner(0,0) and the row direction
//     v = corner(1,0) - corner(0,0) satisfy u.x * v.y - u.y * v.x > 0 (image x right, y down);
//   * the board square enclosed by corners (0,0), (0,1), (1,0), (1,1) is a light square.
// With one odd and one even corner count the square colours make this order unique. The
// previous detector chose corner 0 from the image instead, so its order can be reversed.
// `sharpness_px`, when given, receives the board's edge width (also for rejected boards).
// Blurred (max_sharpness_px) and irregular (max_irregularity) boards are rejected.
bool DetectCheckerboard(const cv::Mat& image, int columns, int rows,
                        std::vector<cv::Point2d>* corners,
                        const DetectorOptions& options = {}, double* sharpness_px = nullptr);

// Reorders a rows x columns grid (row-major, any of the orientations a detector can return)
// into the TSCM convention above. Returns false when the colour test is ambiguous.
bool CanonicalizeCheckerboard(const cv::Mat& gray, int columns, int rows,
                              std::vector<cv::Point2d>* corners);

}  // namespace tscm
