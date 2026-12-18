// SPDX-License-Identifier: MPL-2.0
// Built under this file name so that existing build scripts that compile
// DetectCorner/findCorner.cpp and DetectCorner/chessboard.cpp keep working.
#include "checkerboard_detector.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace tscm {
namespace {

cv::Mat Gray8(const cv::Mat& image) {
    cv::Mat gray;
    if (image.channels() == 3) cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    else if (image.channels() == 4) cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
    else gray = image;
    if (gray.depth() != CV_8U) {
        cv::Mat scaled;
        cv::normalize(gray, scaled, 0, 255, cv::NORM_MINMAX, CV_8U);
        gray = scaled;
    }
    return gray;
}

double SampleMean(const cv::Mat& gray, const cv::Point2d& centre) {
    // 3x3 bilinear patch; robust to single-pixel noise at the square centre.
    cv::Mat patch;
    cv::getRectSubPix(gray, cv::Size(3, 3), cv::Point2f(static_cast<float>(centre.x),
                                                          static_cast<float>(centre.y)),
                      patch, CV_32F);
    return cv::mean(patch)[0];
}

}  // namespace

double GridIrregularity(const std::vector<cv::Point2d>& corners, int columns, int rows) {
    if (columns < 3 || rows < 3 || corners.size() != static_cast<std::size_t>(columns) * rows)
        return 0;
    double worst = 0;
    std::vector<cv::Point2d> line;
    auto check_line = [&]() {
        const int n = static_cast<int>(line.size());
        for (int i = 0; i < n; ++i) {
            cv::Point2d predicted;
            double spacing;
            if (i > 0 && i < n - 1) {
                predicted = 0.5 * (line[i - 1] + line[i + 1]);
                spacing = 0.5 * cv::norm(line[i + 1] - line[i - 1]);
            } else if (n >= 4 && i == 0) {
                // The spacing comes from the neighbours only: measured to the corner under
                // test, it grows with that corner's own displacement and hides it.
                predicted = 3.0 * line[1] - 3.0 * line[2] + line[3];
                spacing = cv::norm(line[2] - line[1]);
            } else if (n >= 4) {
                predicted = 3.0 * line[n - 2] - 3.0 * line[n - 3] + line[n - 4];
                spacing = cv::norm(line[n - 2] - line[n - 3]);
            } else {
                continue;
            }
            const double deviation = cv::norm(line[i] - predicted) / std::max(spacing, 1e-6);
            worst = std::max(worst, deviation);
        }
    };
    for (int r = 0; r < rows; ++r) {
        line.assign(corners.begin() + static_cast<std::ptrdiff_t>(r) * columns,
                    corners.begin() + static_cast<std::ptrdiff_t>(r + 1) * columns);
        check_line();
    }
    for (int c = 0; c < columns; ++c) {
        line.clear();
        for (int r = 0; r < rows; ++r) line.push_back(corners[static_cast<std::size_t>(r) * columns + c]);
        check_line();
    }
    return worst;
}

int DefaultDetectorFlags() {
    return cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY;
}

bool CanonicalizeCheckerboard(const cv::Mat& image, int columns, int rows,
                              std::vector<cv::Point2d>* corners) {
    if (corners == nullptr || columns < 2 || rows < 2 ||
        corners->size() != static_cast<std::size_t>(columns) * rows)
        return false;
    const cv::Mat gray = Gray8(image);
    auto at = [&](const std::vector<cv::Point2d>& g, int r, int c) -> const cv::Point2d& {
        return g[static_cast<std::size_t>(r) * columns + c];
    };
    std::vector<cv::Point2d> grid = *corners;

    // Handedness: signed area of the outer corner polygon, positive for u x v > 0.
    const cv::Point2d q[4] = {at(grid, 0, 0), at(grid, 0, columns - 1),
                              at(grid, rows - 1, columns - 1), at(grid, rows - 1, 0)};
    double area = 0;
    for (int i = 0; i < 4; ++i) area += q[i].x * q[(i + 1) % 4].y - q[(i + 1) % 4].x * q[i].y;
    if (area < 0) {
        std::vector<cv::Point2d> flipped(grid.size());
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < columns; ++c)
                flipped[static_cast<std::size_t>(r) * columns + c] = at(grid, rows - 1 - r, c);
        grid.swap(flipped);
    }

    // Colour parity: squares with (r + c) even must be light. Summing over every square keeps
    // the decision stable under blur, vignetting and partial over-exposure.
    double score = 0, magnitude = 0;
    for (int r = 0; r + 1 < rows; ++r) {
        for (int c = 0; c + 1 < columns; ++c) {
            const cv::Point2d centre = 0.25 * (at(grid, r, c) + at(grid, r, c + 1) +
                                               at(grid, r + 1, c) + at(grid, r + 1, c + 1));
            if (centre.x < 1 || centre.y < 1 || centre.x > gray.cols - 2 || centre.y > gray.rows - 2)
                continue;
            const double value = SampleMean(gray, centre);
            score += ((r + c) % 2 == 0 ? value : -value);
            magnitude += value;
        }
    }
    if (!(magnitude > 0) || std::abs(score) < 1e-3 * magnitude) return false;
    if (score < 0) std::reverse(grid.begin(), grid.end());  // 180 degree rotation
    *corners = std::move(grid);
    return true;
}

bool DetectCheckerboard(const cv::Mat& image, int columns, int rows,
                        std::vector<cv::Point2d>* corners, const DetectorOptions& options,
                        double* sharpness_px) {
    if (corners == nullptr || image.empty() || columns < 3 || rows < 3) return false;
    corners->clear();
    const cv::Mat gray = Gray8(image);
    const int flags = options.sb_flags < 0 ? DefaultDetectorFlags() : options.sb_flags;
    std::vector<cv::Point2f> found;
    if (!cv::findChessboardCornersSB(gray, cv::Size(columns, rows), found, flags)) return false;
    if (found.size() != static_cast<std::size_t>(columns) * rows) return false;
    if (options.max_sharpness_px > 0 || sharpness_px != nullptr) {
        const double sharpness =
            cv::estimateChessboardSharpness(gray, cv::Size(columns, rows), found)[0];
        if (sharpness_px != nullptr) *sharpness_px = sharpness;
        if (options.max_sharpness_px > 0 && !(sharpness <= options.max_sharpness_px)) return false;
    }
    std::vector<cv::Point2d> grid(found.begin(), found.end());
    if (options.max_irregularity > 0 &&
        !(GridIrregularity(grid, columns, rows) <= options.max_irregularity))
        return false;
    if (!CanonicalizeCheckerboard(gray, columns, rows, &grid)) return false;
    *corners = std::move(grid);
    return true;
}

}  // namespace tscm
