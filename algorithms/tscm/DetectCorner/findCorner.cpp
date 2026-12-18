// SPDX-License-Identifier: MPL-2.0
#include "findCorner.h"

#include "checkerboard_detector.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <cstdint>

namespace {

std::atomic<int> pattern_columns{11};
std::atomic<int> pattern_rows{8};

cv::Mat IndexBoard(int columns, int rows) {
    cv::Mat board(rows, columns, CV_16U);
    for (int u = 0; u < rows; ++u)
        for (int v = 0; v < columns; ++v)
            board.at<std::uint16_t>(u, v) = static_cast<std::uint16_t>(u * columns + v);
    return board;
}

}  // namespace

void SetFindCornerPattern(int columns, int rows) {
    pattern_columns = columns;
    pattern_rows = rows;
}

CornerDetection findCorner(const cv::Mat& image, int /*sigma*/) {
    CornerDetection result;
    const int columns = pattern_columns, rows = pattern_rows;
    std::vector<cv::Point2d> corners;
    if (tscm::DetectCheckerboard(image, columns, rows, &corners)) {
        result.corners.p = std::move(corners);
        result.chessboard.push_back(IndexBoard(columns, rows));
        return result;
    }
    // Not the full board: look for any visible part of it so the caller can report the
    // visible size ("wrong size"). Corner order inside a partial board is the detector's own.
    cv::Mat gray = image;
    if (image.channels() != 1) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    std::vector<cv::Point2f> found;
    cv::Mat meta;
    if (!cv::findChessboardCornersSB(gray, cv::Size(4, 3), found,
                                     tscm::DefaultDetectorFlags() | cv::CALIB_CB_LARGER, meta) ||
        meta.empty() || found.size() != meta.total())
        return result;
    // The full board was found but rejected (too blurred): report no board, like a detector
    // that does not see it, rather than a board of the right size in an unchecked order.
    if ((meta.cols == columns && meta.rows == rows) || (meta.cols == rows && meta.rows == columns))
        return result;
    int found_rows = meta.rows, found_columns = meta.cols;
    bool transpose = false;
    if (found_rows > found_columns) {
        std::swap(found_rows, found_columns);
        transpose = true;
    }
    result.corners.p.assign(found.begin(), found.end());
    cv::Mat board = IndexBoard(meta.cols, meta.rows);
    if (transpose) board = board.t();
    result.chessboard.push_back(board);
    return result;
}
