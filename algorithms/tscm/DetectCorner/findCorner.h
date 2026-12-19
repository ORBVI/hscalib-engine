// SPDX-License-Identifier: MPL-2.0
// Source-compatible detector entry point for callers of the previous TSCM detector
// (e.g. live board guidance): `findCorner(gray, sigma)` returning corner points `corners.p`
// and boards `chessboard`, each board a rows x columns CV_16U matrix of indices into
// `corners.p`. Written from the callers' usage only; the detection itself is
// tscm::DetectCheckerboard (checkerboard_detector.hpp).
#pragma once

#include <opencv2/core.hpp>

#include <vector>

struct Corners {
    std::vector<cv::Point2d> p;  // corner positions (pixels, origin at the top-left pixel centre)
};

struct CornerDetection {
    Corners corners;
    // Detected boards. For the board of the configured pattern, board.at<uint16_t>(u, v) is
    // the index of the corner in row u, column v of the TSCM corner order; board.cols is the
    // configured column count. A partially visible board is reported with its visible size
    // (the longer side as columns) so that callers can tell "wrong size" from "no board".
    std::vector<cv::Mat> chessboard;
};

// Pattern searched for by findCorner(); 11 x 8 inner corners (the station A board) unless
// changed. The new detector needs the pattern size up front; the previous one did not.
void SetFindCornerPattern(int columns, int rows);

// Detection and acceptance are those of the calibration (tscm::DetectCheckerboard with default
// options, including the blur limit), so live guidance accepts exactly the boards the solver
// uses. `sigma` is accepted for source compatibility and ignored.
CornerDetection findCorner(const cv::Mat& image, int sigma);
