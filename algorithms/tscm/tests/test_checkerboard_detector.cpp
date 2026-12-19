// SPDX-License-Identifier: MPL-2.0
// Detector on rendered fisheye images with known corners: detection, the TSCM corner order
// under arbitrary in-plane board rotation, accuracy, and the findCorner() compatibility API.
#include "DetectCorner/checkerboard_detector.hpp"
#include "DetectCorner/findCorner.h"
#include "synthetic_scene.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>

namespace {

int failures = 0;
void Expect(bool condition, const char* what, double value = 0) {
    if (condition) return;
    ++failures;
    std::fprintf(stderr, "FAIL: %s (%g)\n", what, value);
}

}  // namespace

int main() {
    using namespace tscm;
    using namespace tscm::synthetic;
    {
        // GridIrregularity on a regular 11 x 8 grid with 20 px spacing: an end corner moved
        // outward along its row by 1.5 spacings deviates by 1.5 spacings of its neighbours.
        // (Measured against its own, stretched spacing it would read 30 / 50 = 0.6.)
        std::vector<cv::Point2d> grid;
        for (int r = 0; r < 8; ++r)
            for (int c = 0; c < 11; ++c) grid.emplace_back(100 + 20 * c, 100 + 20 * r);
        Expect(GridIrregularity(grid, 11, 8) < 1e-12, "regular grid", GridIrregularity(grid, 11, 8));
        grid[0].x -= 30;
        Expect(std::abs(GridIrregularity(grid, 11, 8) - 1.5) < 1e-12, "end corner deviation in spacings",
               GridIrregularity(grid, 11, 8));
        grid[0].x += 30;
        grid[10 + 11 * 3].x += 30;  // last corner of row 3, outward
        Expect(std::abs(GridIrregularity(grid, 11, 8) - 1.5) < 1e-12, "far end corner deviation",
               GridIrregularity(grid, 11, 8));
    }
    const Rig rig = StationARig();
    const BoardSpec spec;
    std::mt19937 random(7);
    const auto poses = BoardPoses(rig, spec, 24, random, 95.0);
    RenderOptions render;
    int visible = 0, detected = 0, gross_boards = 0;
    std::vector<double> errors;
    bool compat_checked = false;
    for (const auto& pose : poses) {
        for (int c = 0; c < 4; ++c) {
            std::vector<cv::Point2d> truth;
            if (!ProjectCorners(rig, c, pose, spec, &truth, 95.0)) continue;
            ++visible;
            const cv::Mat image = Render(rig, c, pose, spec, render, random);
            std::vector<cv::Point2d> corners;
            if (!DetectCheckerboard(image, spec.columns, spec.rows, &corners)) continue;
            ++detected;
            std::vector<double> board_errors;
            for (std::size_t k = 0; k < truth.size(); ++k)
                board_errors.push_back(cv::norm(corners[k] - truth[k]));
            errors.insert(errors.end(), board_errors.begin(), board_errors.end());
            std::sort(board_errors.begin(), board_errors.end());
            // A wrong order would put most corners tens to hundreds of pixels away.
            Expect(board_errors[board_errors.size() / 2] < 1.0, "detected corners in TSCM order",
                   board_errors[board_errors.size() / 2]);
            if (board_errors.back() > 1.5) ++gross_boards;
            Expect(board_errors.back() < 5.0, "no grossly misplaced corner", board_errors.back());
            Expect(GridIrregularity(corners, spec.columns, spec.rows) < 0.8, "accepted grid is regular");

            // Any orientation a detector may return is reordered to the same convention.
            for (int variant = 0; variant < 4; ++variant) {
                std::vector<cv::Point2d> shuffled(corners.size());
                for (int r = 0; r < spec.rows; ++r)
                    for (int col = 0; col < spec.columns; ++col) {
                        const int rr = (variant & 1) ? spec.rows - 1 - r : r;
                        const int cc = (variant & 2) ? spec.columns - 1 - col : col;
                        shuffled[r * spec.columns + col] = corners[rr * spec.columns + cc];
                    }
                Expect(CanonicalizeCheckerboard(image, spec.columns, spec.rows, &shuffled),
                       "canonicalize");
                double diff = 0;
                for (std::size_t k = 0; k < corners.size(); ++k)
                    diff = std::max(diff, cv::norm(shuffled[k] - corners[k]));
                Expect(diff < 1e-9, "canonical order independent of input orientation", diff);
            }

            if (!compat_checked) {
                compat_checked = true;
                const auto found = findCorner(image, 4);
                Expect(found.chessboard.size() == 1, "findCorner finds one board");
                if (found.chessboard.size() == 1) {
                    const cv::Mat& board = found.chessboard[0];
                    Expect(board.size() == cv::Size(spec.columns, spec.rows), "findCorner board size");
                    double diff = 0;
                    for (int u = 0; u < board.rows; ++u)
                        for (int v = 0; v < board.cols; ++v)
                            diff = std::max(diff, cv::norm(found.corners.p[board.at<std::uint16_t>(u, v)] -
                                                           corners[u * spec.columns + v]));
                    Expect(diff < 1e-9, "findCorner order equals DetectCheckerboard", diff);
                }
                // A single corner displaced by 1.5 corner spacings is reported as an irregular
                // grid. The displacement is scaled to this board's spacing, so the check does
                // not depend on which board happens to be detected first.
                const auto at = [&](int r, int c) { return corners[r * spec.columns + c]; };
                const double spacing = std::max({cv::norm(at(1, 3) - at(1, 2)), cv::norm(at(1, 4) - at(1, 3)),
                                                 cv::norm(at(1, 3) - at(0, 3)), cv::norm(at(2, 3) - at(1, 3)),
                                                 cv::norm(at(0, 1) - at(0, 0)), cv::norm(at(1, 0) - at(0, 0))});
                const cv::Point2d row_dir = (at(1, 4) - at(1, 2)) / cv::norm(at(1, 4) - at(1, 2));
                std::vector<cv::Point2d> displaced = corners;
                displaced[spec.columns + 3] += 1.5 * spacing * cv::Point2d(-row_dir.y, row_dir.x);
                Expect(GridIrregularity(displaced, spec.columns, spec.rows) > 0.8,
                       "displaced corner is irregular",
                       GridIrregularity(displaced, spec.columns, spec.rows));
                const cv::Point2d outward = (at(0, 0) - at(1, 1)) / cv::norm(at(0, 0) - at(1, 1));
                displaced = corners;
                displaced[0] += 1.5 * spacing * outward;
                Expect(GridIrregularity(displaced, spec.columns, spec.rows) > 0.8,
                       "displaced end corner is irregular",
                       GridIrregularity(displaced, spec.columns, spec.rows));
                const cv::Mat blank(image.size(), CV_8U, cv::Scalar(90));
                Expect(findCorner(blank, 4).chessboard.empty(), "no board in a blank image");
            }
        }
    }
    std::sort(errors.begin(), errors.end());
    const double median = errors.empty() ? 99 : errors[errors.size() / 2];
    const double p95 = errors.empty() ? 99 : errors[errors.size() * 95 / 100];
    std::printf("detector: %d/%d fully visible boards detected; corner error median %.3f px, "
                "95%% %.3f px\n", detected, visible, median, p95);
    std::printf("detector: %d boards with a corner more than 1.5 px off\n", gross_boards);
    Expect(gross_boards * 20 <= detected, "at most 5% of boards with a corner > 1.5 px off",
           gross_boards);
    Expect(detected >= visible * 8 / 10, "detection rate >= 80% of fully visible boards", detected);
    Expect(median < 0.15, "median corner error", median);
    Expect(p95 < 0.5, "95th percentile corner error", p95);
    if (failures) {
        std::fprintf(stderr, "%d detector checks failed\n", failures);
        return 1;
    }
    std::printf("checkerboard detector tests passed\n");
    return 0;
}
