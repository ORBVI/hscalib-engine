// SPDX-License-Identifier: MPL-2.0
#include "synthetic_scene.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace tscm::synthetic {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

cv::Matx33d Rx(double a) { return {1, 0, 0, 0, std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a)}; }
cv::Matx33d Ry(double a) { return {std::cos(a), 0, std::sin(a), 0, 1, 0, -std::sin(a), 0, std::cos(a)}; }
cv::Matx33d Rz(double a) { return {std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1}; }

cv::Vec3d Normalized(const cv::Vec3d& v) { return v / cv::norm(v); }

}  // namespace

Rig StationARig() {
    Rig rig;
    // fx fy cx cy xi lambda alpha b c, in the range calibrated for the station A lenses.
    rig.intrinsics = {
        Intrinsics{{615.8, 615.7, 610.6, 501.0, -0.211, -0.062, 0.5915, 0.0, 0.0}},
        Intrinsics{{612.3, 612.4, 662.5, 537.5, -0.206, -0.073, 0.5906, 0.0, 0.0}},
        Intrinsics{{628.1, 628.1, 661.1, 521.9, -0.196, -0.067, 0.5950, 0.0, 0.0}},
        Intrinsics{{619.7, 619.6, 616.8, 557.3, -0.198, -0.070, 0.5934, 0.0, 0.0}},
    };
    const cv::Vec3d positions[4] = {{0, 0, 0}, {66.8, 2.6, -66.8}, {-0.4, 6.9, -133.8}, {-66.6, 4.3, -66.6}};
    const double tilt[4][3] = {{0, 0, 0}, {2.6, -0.2, 3.9}, {4.8, 0.3, -1.3}, {-3.0, 0.6, 3.0}};
    for (int i = 0; i < 4; ++i) {
        const cv::Matx33d R_rig_camera = Ry(i * 90.0 * kDeg) * Rx(tilt[i][0] * kDeg) *
                                         Ry(tilt[i][1] * kDeg) * Rz(tilt[i][2] * kDeg);
        const Pose rig_camera = Pose::FromRt(R_rig_camera, i == 0 ? cv::Vec3d(0, 0, 0) : positions[i]);
        rig.camera_rig.push_back(i == 0 ? Pose{} : rig_camera.Inverse());
    }
    rig.centre = cv::Vec3d(0, 4, -67);
    return rig;
}

Rig RingRig(const std::vector<double>& yaw_deg) {
    const Rig station = StationARig();
    Rig rig;
    constexpr double radius = 67.0;
    rig.centre = cv::Vec3d(0, 0, -radius);
    for (std::size_t i = 0; i < yaw_deg.size(); ++i) {
        rig.intrinsics.push_back(station.intrinsics[i % station.intrinsics.size()]);
        if (i == 0) {
            rig.camera_rig.push_back(Pose{});
            continue;
        }
        const double yaw = yaw_deg[i] * kDeg;
        const double k = static_cast<double>(i);
        const cv::Matx33d R_rig_camera = Ry(yaw) * Rx(3.0 * std::sin(1.7 * k) * kDeg) *
                                         Ry(0.5 * std::cos(2.3 * k) * kDeg) *
                                         Rz(3.0 * std::cos(1.1 * k) * kDeg);
        const cv::Vec3d position = rig.centre + radius * cv::Vec3d(std::sin(yaw), 0.04 * k, std::cos(yaw));
        rig.camera_rig.push_back(Pose::FromRt(R_rig_camera, position).Inverse());
    }
    return rig;
}

Rig TestRig(int count) {
    if (count == 4) return StationARig();
    std::vector<double> yaws;
    for (int i = 0; i < count; ++i) yaws.push_back(count == 2 ? 90.0 * i : 360.0 * i / count);
    return RingRig(yaws);
}

bool ProjectCorners(const Rig& rig, int camera, const Pose& rig_board, const BoardSpec& board,
                    std::vector<cv::Point2d>* corners, double max_incidence_deg) {
    const Pose camera_board = rig.camera_rig[camera] * rig_board;
    const double min_cos = std::cos(max_incidence_deg * kDeg);
    corners->clear();
    for (const auto& point : BoardPoints(board.columns, board.rows, board.square_mm)) {
        const cv::Point3d p = camera_board.Apply(point);
        const double n = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        if (!(n > 0) || p.z / n < min_cos) return false;
        std::array<double, 2> uv{};
        if (!Project(rig.intrinsics[camera], {{p.x, p.y, p.z}}, &uv)) return false;
        if (uv[0] < 8 || uv[1] < 8 || uv[0] > rig.width - 9 || uv[1] > rig.height - 9) return false;
        corners->emplace_back(uv[0], uv[1]);
    }
    return true;
}

double Uniform01(std::mt19937& random) {
    const double high = static_cast<double>(random() >> 5);  // 27 bits
    const double low = static_cast<double>(random() >> 6);   // 26 bits
    return (high * 67108864.0 + low) / 9007199254740992.0;
}

double Normal(std::mt19937& random, double sigma) {
    const double u1 = 1.0 - Uniform01(random);  // (0, 1]
    const double u2 = Uniform01(random);
    return sigma * std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * kPi * u2);
}

std::vector<Pose> BoardPoses(const Rig& rig, const BoardSpec& board, int count,
                             std::mt19937& random, double max_incidence_deg, double max_roll_deg) {
    const auto unit = [](std::mt19937& r) { return Uniform01(r); };
    const cv::Vec3d centre = rig.centre;
    const cv::Vec3d half((board.columns - 1) * board.square_mm / 2,
                         (board.rows - 1) * board.square_mm / 2, 0);
    std::vector<Pose> poses;
    std::vector<cv::Point2d> corners;
    while (static_cast<int>(poses.size()) < count) {
        const double azimuth = 2 * kPi * unit(random);
        const double elevation = (-30 + 60 * unit(random)) * kDeg;
        const double distance = 550 + 900 * unit(random);
        const cv::Vec3d dir(std::sin(azimuth) * std::cos(elevation), -std::sin(elevation),
                            std::cos(azimuth) * std::cos(elevation));
        const cv::Vec3d bz = Normalized(dir);
        const cv::Vec3d bx = Normalized(cv::Vec3d(0, 1, 0).cross(bz));
        const cv::Vec3d by = bz.cross(bx);
        const cv::Matx33d face(bx[0], by[0], bz[0], bx[1], by[1], bz[1], bx[2], by[2], bz[2]);
        // One draw per statement: the operands of * (like function arguments) are evaluated in
        // an unspecified order, and GCC and Clang differ, which gave Linux other scenes.
        const double tilt_x = (-40 + 80 * unit(random)) * kDeg;
        const double tilt_y = (-40 + 80 * unit(random)) * kDeg;
        const double roll = (2 * unit(random) - 1) * max_roll_deg * kDeg;
        const cv::Matx33d R = face * Rx(tilt_x) * Ry(tilt_y) * Rz(roll);
        const cv::Vec3d t = centre + distance * dir - R * half;
        const Pose rig_board = Pose::FromRt(R, t);
        bool visible = false;
        for (int c = 0; c < static_cast<int>(rig.intrinsics.size()) && !visible; ++c)
            visible = ProjectCorners(rig, c, rig_board, board, &corners, max_incidence_deg);
        if (visible) poses.push_back(rig_board);
    }
    return poses;
}

cv::Mat Render(const Rig& rig, int camera, const Pose& rig_board, const BoardSpec& board,
               const RenderOptions& options, std::mt19937& random) {
    const Intrinsics& K = rig.intrinsics[camera];
    const Pose board_camera = (rig.camera_rig[camera] * rig_board).Inverse();
    const cv::Matx33d R = board_camera.R();
    const cv::Vec3d o = board_camera.t();
    const double s = board.square_mm;
    const double min_cos = std::cos(options.fov_limit_deg * kDeg);
    const double x0 = -s - board.margin_mm, x1 = board.columns * s + board.margin_mm;
    const double y0 = -s - board.margin_mm, y1 = board.rows * s + board.margin_mm;

    // Value at a sub-pixel position; `on_board` tells whether the ray hits the board area.
    auto shade = [&](double u, double v, bool* on_board) -> double {
        *on_board = false;
        std::array<double, 3> b{};
        if (!Unproject(K, {{u, v}}, &b) || b[2] < min_cos) return 8.0;
        const double environment = 105.0 + 35.0 * b[1] - 15.0 * b[0];
        const cv::Vec3d d = R * cv::Vec3d(b[0], b[1], b[2]);
        if (std::abs(d[2]) < 1e-12) return environment;
        const double lambda = -o[2] / d[2];
        if (lambda <= 0) return environment;
        const double X = o[0] + lambda * d[0], Y = o[1] + lambda * d[1];
        if (X < x0 || X > x1 || Y < y0 || Y > y1) return environment;
        *on_board = true;
        if (X < -s || X > board.columns * s || Y < -s || Y > board.rows * s) return 215.0;
        const int j = static_cast<int>(std::floor(X / s)) + 1;
        const int i = static_cast<int>(std::floor(Y / s)) + 1;
        return (i + j) % 2 == 0 ? 215.0 : 30.0;
    };

    cv::Mat image(rig.height, rig.width, CV_64F);
    cv::Mat board_mask(rig.height, rig.width, CV_8U, cv::Scalar(0));
    for (int v = 0; v < rig.height; ++v)
        for (int u = 0; u < rig.width; ++u) {
            bool hit = false;
            image.at<double>(v, u) = shade(u, v, &hit);
            board_mask.at<uchar>(v, u) = hit ? 255 : 0;
        }
    // Supersample where the board (and its edges) can be: area integration of the pixel.
    cv::dilate(board_mask, board_mask, cv::Mat::ones(5, 5, CV_8U));
    const int n = std::max(1, options.supersampling);
    for (int v = 0; v < rig.height; ++v)
        for (int u = 0; u < rig.width; ++u) {
            if (!board_mask.at<uchar>(v, u)) continue;
            double sum = 0;
            bool hit = false;
            for (int a = 0; a < n; ++a)
                for (int c = 0; c < n; ++c)
                    sum += shade(u - 0.5 + (c + 0.5) / n, v - 0.5 + (a + 0.5) / n, &hit);
            image.at<double>(v, u) = sum / (n * n);
        }
    if (options.blur_sigma_px > 0)
        cv::GaussianBlur(image, image, cv::Size(0, 0), options.blur_sigma_px);
    if (options.noise_sigma > 0) {
        for (int v = 0; v < image.rows; ++v)
            for (int u = 0; u < image.cols; ++u)
                image.at<double>(v, u) += Normal(random, options.noise_sigma);
    }
    cv::Mat out;
    image.convertTo(out, CV_8U);
    return out;
}

double ModelDifferencePx(const Intrinsics& a, const Intrinsics& b, int width, int height,
                         double max_incidence_deg) {
    const double min_cos = std::cos(max_incidence_deg * kDeg);
    double worst = 0;
    for (int v = 0; v < height; v += 8)
        for (int u = 0; u < width; u += 8) {
            std::array<double, 3> ray{};
            if (!Unproject(a, {{double(u), double(v)}}, &ray) || ray[2] < min_cos) continue;
            std::array<double, 2> uv{};
            if (!Project(b, ray, &uv)) return std::numeric_limits<double>::infinity();
            worst = std::max(worst, std::hypot(uv[0] - u, uv[1] - v));
        }
    return worst;
}

double RotationDifferenceDeg(const Pose& a, const Pose& b) {
    const cv::Matx33d d = a.R().t() * b.R();
    const double c = std::clamp((d(0, 0) + d(1, 1) + d(2, 2) - 1) / 2, -1.0, 1.0);
    return std::acos(c) / kDeg;
}

double TranslationDifferenceMm(const Pose& a, const Pose& b) {
    // Distance between the camera centres described by two camera_rig poses.
    const cv::Vec3d ca = -(a.R().t() * a.t()), cb = -(b.R().t() * b.t());
    return cv::norm(ca - cb);
}

}  // namespace tscm::synthetic
