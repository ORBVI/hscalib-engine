// SPDX-License-Identifier: MPL-2.0
#include "camera_calibration.hpp"

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <sstream>

namespace tscm {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

void Log(const SolverOptions& options, const std::string& message) {
    if (options.log) options.log(message);
}

bool Fail(std::string* reason, const std::string& text) {
    if (reason != nullptr) *reason = text;
    return false;
}

double Median(std::vector<double> values) {
    if (values.empty()) return kInf;
    const auto middle = values.begin() + values.size() / 2;
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

template <typename T>
void TransformPoint(const T* pose, const T* point, T* result) {
    ceres::AngleAxisRotatePoint(pose, point, result);
    result[0] += pose[3];
    result[1] += pose[4];
    result[2] += pose[5];
}

template <typename T>
void FullIntrinsics(const T* estimated, T* full) {
    for (int i = 0; i < kEstimatedIntrinsics; ++i) full[i] = estimated[i];
    full[kB] = T(0);
    full[kC] = T(0);
}

// Residual of equation (15) for one corner: pi(T_camera_board * x_k, i) - u_nk.
struct BoardCornerResidual {
    BoardCornerResidual(const cv::Point2d& observed, const cv::Point3d& point)
        : u(observed.x), v(observed.y), x(point.x), y(point.y), z(point.z) {}

    template <typename T>
    bool operator()(const T* intrinsics, const T* camera_board, T* residual) const {
        const T board[3] = {T(x), T(y), T(z)};
        T camera[3];
        TransformPoint(camera_board, board, camera);
        T full[kIntrinsicCount];
        FullIntrinsics(intrinsics, full);
        T pixel[2];
        if (!Project(full, camera, pixel)) return false;
        residual[0] = pixel[0] - T(u);
        residual[1] = pixel[1] - T(v);
        return true;
    }

    static ceres::CostFunction* Create(const cv::Point2d& observed, const cv::Point3d& point) {
        return new ceres::AutoDiffCostFunction<BoardCornerResidual, 2, kEstimatedIntrinsics, 6>(
            new BoardCornerResidual(observed, point));
    }
    double u, v, x, y, z;
};

// Same residual for a camera of the rig: T_camera_board = T_camera_rig * T_rig_board.
struct RigCornerResidual {
    RigCornerResidual(const cv::Point2d& observed, const cv::Point3d& point)
        : u(observed.x), v(observed.y), x(point.x), y(point.y), z(point.z) {}

    template <typename T>
    bool operator()(const T* intrinsics, const T* camera_rig, const T* rig_board,
                    T* residual) const {
        const T board[3] = {T(x), T(y), T(z)};
        T rig[3], camera[3];
        TransformPoint(rig_board, board, rig);
        TransformPoint(camera_rig, rig, camera);
        T full[kIntrinsicCount];
        FullIntrinsics(intrinsics, full);
        T pixel[2];
        if (!Project(full, camera, pixel)) return false;
        residual[0] = pixel[0] - T(u);
        residual[1] = pixel[1] - T(v);
        return true;
    }

    static ceres::CostFunction* Create(const cv::Point2d& observed, const cv::Point3d& point) {
        return new ceres::AutoDiffCostFunction<RigCornerResidual, 2, kEstimatedIntrinsics, 6, 6>(
            new RigCornerResidual(observed, point));
    }
    double u, v, x, y, z;
};

// Pose-only residual with fixed intrinsics (used to refine the DLT pose).
struct PoseResidual {
    PoseResidual(const Intrinsics& i, const cv::Point2d& observed, const cv::Point3d& point)
        : intrinsics(i), u(observed.x), v(observed.y), x(point.x), y(point.y), z(point.z) {}

    template <typename T>
    bool operator()(const T* camera_board, T* residual) const {
        const T board[3] = {T(x), T(y), T(z)};
        T camera[3];
        TransformPoint(camera_board, board, camera);
        T full[kIntrinsicCount];
        for (int i = 0; i < kIntrinsicCount; ++i) full[i] = T(intrinsics[i]);
        T pixel[2];
        if (!Project(full, camera, pixel)) return false;
        residual[0] = pixel[0] - T(u);
        residual[1] = pixel[1] - T(v);
        return true;
    }
    Intrinsics intrinsics;
    double u, v, x, y, z;
};

std::array<double, kEstimatedIntrinsics> Estimated(const Intrinsics& full) {
    std::array<double, kEstimatedIntrinsics> values{};
    std::copy(full.begin(), full.begin() + kEstimatedIntrinsics, values.begin());
    return values;
}

Intrinsics Full(const std::array<double, kEstimatedIntrinsics>& estimated) {
    Intrinsics values{};
    std::copy(estimated.begin(), estimated.end(), values.begin());
    return values;
}

void BoundIntrinsics(ceres::Problem* problem, double* block, int width, int height) {
    const double size = std::max(width, height);
    problem->SetParameterLowerBound(block, kFx, 0.05 * size);
    problem->SetParameterLowerBound(block, kFy, 0.05 * size);
    problem->SetParameterUpperBound(block, kFx, 10.0 * size);
    problem->SetParameterUpperBound(block, kFy, 10.0 * size);
    problem->SetParameterLowerBound(block, kCx, 0.0);
    problem->SetParameterUpperBound(block, kCx, width - 1.0);
    problem->SetParameterLowerBound(block, kCy, 0.0);
    problem->SetParameterUpperBound(block, kCy, height - 1.0);
    for (int index : {kXi, kLambda}) {
        problem->SetParameterLowerBound(block, index, -0.95);
        problem->SetParameterUpperBound(block, index, 0.95);
    }
    problem->SetParameterLowerBound(block, kAlpha, 0.02);
    problem->SetParameterUpperBound(block, kAlpha, 0.98);
}

ceres::Solver::Options CeresOptions(const SolverOptions& options) {
    ceres::Solver::Options solver;
    solver.linear_solver_type = ceres::DENSE_SCHUR;
    solver.max_num_iterations = options.max_iterations;
    solver.num_threads = std::max(1, options.threads);
    solver.function_tolerance = 1e-10;
    solver.parameter_tolerance = 1e-10;
    solver.gradient_tolerance = 1e-12;
    solver.logging_type = ceres::SILENT;
    return solver;
}

bool ViewProjects(const Intrinsics& intrinsics, const Pose& camera_board,
                  const std::vector<cv::Point3d>& board) {
    const cv::Matx33d R = camera_board.R();
    const cv::Vec3d t = camera_board.t();
    for (const auto& point : board) {
        const cv::Vec3d p = R * cv::Vec3d(point.x, point.y, point.z) + t;
        const std::array<double, 3> xyz{{p[0], p[1], p[2]}};
        std::array<double, 2> uv{};
        if (!Project(intrinsics, xyz, &uv)) return false;
    }
    return true;
}

// One straight board line seen through the unified model with mirror parameter 1 (Mei &
// Rives 2007, section on initialisation): with the principal point known, a lifted image
// point (u, v, f/2 - rho^2/(2f)) lies on the plane through the centre that contains the line,
// n . (u, v, f/2 - rho^2/(2f)) = 0. That is linear in s = (nx, ny, nz*f, nz/f), and
// f = sqrt(s3 / s4).
bool FocalFromLine(const std::vector<cv::Point2d>& points, double cx, double cy, double scale,
                   double* focal) {
    const int n = static_cast<int>(points.size());
    if (n < 4) return false;
    Eigen::MatrixXd A(n, 4);
    for (int i = 0; i < n; ++i) {
        const double u = (points[i].x - cx) / scale;
        const double v = (points[i].y - cy) / scale;
        A.row(i) << u, v, 0.5, -0.5 * (u * u + v * v);
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
    const Eigen::Vector4d s = svd.matrixV().col(3);
    const Eigen::Vector4d sv = svd.singularValues();
    if (!(sv(3) < 0.1 * sv(2))) return false;          // not a clean conic fit
    const double product = s(2) * s(3);
    const double nz2 = product / (s(0) * s(0) + s(1) * s(1) + product);
    if (!(product > 0) || !(nz2 > 0.01)) return false;  // radial line: focal unobservable
    *focal = scale * std::sqrt(s(2) / s(3));
    return std::isfinite(*focal);
}

}  // namespace

cv::Matx33d Pose::R() const {
    double r[9];
    ceres::AngleAxisToRotationMatrix(rotation(), ceres::RowMajorAdapter3x3(r));
    return cv::Matx33d(r);
}

cv::Vec3d Pose::t() const { return {data[3], data[4], data[5]}; }

Pose Pose::FromRt(const cv::Matx33d& R, const cv::Vec3d& t) {
    Pose pose;
    double r[9];
    for (int i = 0; i < 9; ++i) r[i] = R.val[i];
    ceres::RotationMatrixToAngleAxis(ceres::RowMajorAdapter3x3<const double>(r), pose.data.data());
    pose.data[3] = t[0];
    pose.data[4] = t[1];
    pose.data[5] = t[2];
    return pose;
}

Pose Pose::Inverse() const {
    const cv::Matx33d Rt = R().t();
    return FromRt(Rt, -(Rt * t()));
}

Pose Pose::operator*(const Pose& other) const {
    return FromRt(R() * other.R(), R() * other.t() + t());
}

cv::Point3d Pose::Apply(const cv::Point3d& point) const {
    const cv::Vec3d p = R() * cv::Vec3d(point.x, point.y, point.z) + t();
    return {p[0], p[1], p[2]};
}

std::vector<cv::Point3d> BoardPoints(int columns, int rows, double square_size_mm) {
    std::vector<cv::Point3d> points;
    points.reserve(static_cast<std::size_t>(columns) * rows);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < columns; ++c)
            points.emplace_back(c * square_size_mm, r * square_size_mm, 0.0);
    return points;
}

double ViewError(const Intrinsics& intrinsics, const Pose& camera_board,
                 const std::vector<cv::Point3d>& board, const std::vector<cv::Point2d>& corners) {
    if (board.size() != corners.size() || board.empty()) return kInf;
    const cv::Matx33d R = camera_board.R();
    const cv::Vec3d t = camera_board.t();
    double sum = 0;
    for (std::size_t k = 0; k < board.size(); ++k) {
        const cv::Vec3d p = R * cv::Vec3d(board[k].x, board[k].y, board[k].z) + t;
        const std::array<double, 3> xyz{{p[0], p[1], p[2]}};
        std::array<double, 2> uv{};
        if (!Project(intrinsics, xyz, &uv)) return kInf;
        sum += std::hypot(uv[0] - corners[k].x, uv[1] - corners[k].y);
    }
    return sum / static_cast<double>(board.size());
}

bool EstimateBoardPose(const Intrinsics& intrinsics, const std::vector<cv::Point2d>& corners,
                       const std::vector<cv::Point3d>& board, Pose* camera_board,
                       double* mean_error_px) {
    if (camera_board == nullptr || corners.size() != board.size() || board.size() < 6)
        return false;
    // Bearing vectors (closed-form unprojection, equations (9)-(13)).
    std::vector<Eigen::Vector3d> bearings;
    std::vector<Eigen::Vector2d> plane;
    for (std::size_t k = 0; k < corners.size(); ++k) {
        std::array<double, 3> b{};
        if (!Unproject(intrinsics, {{corners[k].x, corners[k].y}}, &b)) continue;
        bearings.emplace_back(b[0], b[1], b[2]);
        plane.emplace_back(board[k].x, board[k].y);
    }
    if (bearings.size() < 6) return false;
    // Hartley normalisation of the board coordinates.
    Eigen::Vector2d centroid = Eigen::Vector2d::Zero();
    for (const auto& q : plane) centroid += q;
    centroid /= static_cast<double>(plane.size());
    double spread = 0;
    for (const auto& q : plane) spread += (q - centroid).norm();
    spread /= static_cast<double>(plane.size());
    if (!(spread > 0)) return false;
    const double s = std::sqrt(2.0) / spread;
    Eigen::Matrix3d N;
    N << s, 0, -s * centroid.x(), 0, s, -s * centroid.y(), 0, 0, 1;
    // DLT for the plane-to-bearing homography H ~ [r1 r2 t]: b x (H q) = 0.
    Eigen::MatrixXd A(3 * bearings.size(), 9);
    A.setZero();
    for (std::size_t k = 0; k < bearings.size(); ++k) {
        const Eigen::Vector3d q = N * Eigen::Vector3d(plane[k].x(), plane[k].y(), 1.0);
        const Eigen::Vector3d& b = bearings[k];
        const auto r = static_cast<Eigen::Index>(3 * k);
        A.block<1, 3>(r, 3) = -b.z() * q.transpose();
        A.block<1, 3>(r, 6) = b.y() * q.transpose();
        A.block<1, 3>(r + 1, 0) = b.z() * q.transpose();
        A.block<1, 3>(r + 1, 6) = -b.x() * q.transpose();
        A.block<1, 3>(r + 2, 0) = -b.y() * q.transpose();
        A.block<1, 3>(r + 2, 3) = b.x() * q.transpose();
    }
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
    const Eigen::VectorXd h = svd.matrixV().col(8);
    Eigen::Matrix3d H;
    H << h(0), h(1), h(2), h(3), h(4), h(5), h(6), h(7), h(8);
    H = H * N;
    double positive = 0;
    for (std::size_t k = 0; k < bearings.size(); ++k)
        positive += bearings[k].dot(H * Eigen::Vector3d(plane[k].x(), plane[k].y(), 1.0));
    if (positive < 0) H = -H;
    const double norm = 0.5 * (H.col(0).norm() + H.col(1).norm());
    if (!(norm > 0)) return false;
    H /= norm;
    Eigen::Matrix3d R0;
    R0.col(0) = H.col(0);
    R0.col(1) = H.col(1);
    R0.col(2) = H.col(0).cross(H.col(1));
    Eigen::JacobiSVD<Eigen::Matrix3d> rsvd(R0, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d R = rsvd.matrixU() * rsvd.matrixV().transpose();
    if (R.determinant() < 0) {
        Eigen::Matrix3d U = rsvd.matrixU();
        U.col(2) *= -1;
        R = U * rsvd.matrixV().transpose();
    }
    cv::Matx33d Rcv;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) Rcv(r, c) = R(r, c);
    Pose pose = Pose::FromRt(Rcv, {H(0, 2), H(1, 2), H(2, 2)});
    if (!ViewProjects(intrinsics, pose, board)) return false;

    // Robust refinement of the six pose parameters.
    ceres::Problem problem;
    for (std::size_t k = 0; k < board.size(); ++k) {
        problem.AddResidualBlock(
            new ceres::AutoDiffCostFunction<PoseResidual, 2, 6>(
                new PoseResidual(intrinsics, corners[k], board[k])),
            new ceres::HuberLoss(1.0), pose.data.data());
    }
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_QR;
    options.max_num_iterations = 50;
    options.logging_type = ceres::SILENT;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    const double error = ViewError(intrinsics, pose, board, corners);
    if (!std::isfinite(error)) return false;
    *camera_board = pose;
    if (mean_error_px != nullptr) *mean_error_px = error;
    return true;
}

bool InitializeIntrinsics(const CameraData& camera, int columns, int rows,
                          double square_size_mm, Intrinsics* intrinsics) {
    if (intrinsics == nullptr || camera.views.empty() || camera.width <= 0) return false;
    const double cx = (camera.width - 1) / 2.0;
    const double cy = (camera.height - 1) / 2.0;
    const double scale = 0.5 * std::max(camera.width, camera.height);
    std::vector<double> focals;
    for (const auto& view : camera.views) {
        for (int r = 0; r < rows; ++r) {
            std::vector<cv::Point2d> line(view.corners.begin() + r * columns,
                                          view.corners.begin() + (r + 1) * columns);
            double f = 0;
            if (FocalFromLine(line, cx, cy, scale, &f)) focals.push_back(f);
        }
        for (int c = 0; c < columns; ++c) {
            std::vector<cv::Point2d> line;
            for (int r = 0; r < rows; ++r) line.push_back(view.corners[r * columns + c]);
            double f = 0;
            if (FocalFromLine(line, cx, cy, scale, &f)) focals.push_back(f);
        }
    }
    focals.erase(std::remove_if(focals.begin(), focals.end(),
                                [&](double f) { return f < 0.05 * scale || f > 20 * scale; }),
                 focals.end());
    if (focals.empty()) return false;
    std::sort(focals.begin(), focals.end());
    // Each line gives one estimate; score a spread of them on whole views, as Mei & Rives do
    // when choosing among line hypotheses, and keep the one that explains the board best.
    const auto board = BoardPoints(columns, rows, square_size_mm);
    const std::size_t step = std::max<std::size_t>(1, camera.views.size() / 15);
    double best_score = kInf;
    Intrinsics best{};
    for (int q = 1; q < 20; ++q) {
        const double f = focals[focals.size() * q / 20];
        const Intrinsics candidate{{f, f, cx, cy, 0.0, 0.0, 0.5, 0.0, 0.0}};
        std::vector<double> errors;
        for (std::size_t v = 0; v < camera.views.size(); v += step) {
            Pose pose;
            double error = kInf;
            if (EstimateBoardPose(candidate, camera.views[v].corners, board, &pose, &error))
                errors.push_back(error);
            else
                errors.push_back(1e6);
        }
        const double score = Median(errors);
        if (score < best_score) {
            best_score = score;
            best = candidate;
        }
    }
    if (!std::isfinite(best_score)) return false;
    *intrinsics = best;
    return true;
}

bool CalibrateMonocular(const CameraData& camera, int columns, int rows, double square_size_mm,
                        const SolverOptions& options, MonocularResult* result,
                        std::string* reason) {
    if (result == nullptr) return Fail(reason, "monocular_result_null");
    const auto board = BoardPoints(columns, rows, square_size_mm);
    Intrinsics initial{};
    if (!InitializeIntrinsics(camera, columns, rows, square_size_mm, &initial))
        return Fail(reason, "intrinsic_initialization_failed");
    {
        std::ostringstream text;
        text << "[initialize] focal:" << initial[kFx] << ", cx:" << initial[kCx]
             << ", cy:" << initial[kCy] << ", xi:0, lambda:0, alpha:0.5";
        Log(options, text.str());
    }
    std::vector<int> index;  // views in the problem
    std::vector<Pose> poses;
    for (std::size_t v = 0; v < camera.views.size(); ++v) {
        Pose pose;
        if (EstimateBoardPose(initial, camera.views[v].corners, board, &pose)) {
            index.push_back(static_cast<int>(v));
            poses.push_back(pose);
        }
    }
    if (index.size() < 3) return Fail(reason, "too_few_views_with_initial_pose");

    auto intrinsics = Estimated(initial);
    std::vector<double> errors;
    for (int round = 0; round <= options.outlier_rounds; ++round) {
        ceres::Problem problem;
        for (std::size_t v = 0; v < index.size(); ++v) {
            const auto& corners = camera.views[index[v]].corners;
            for (std::size_t k = 0; k < board.size(); ++k)
                problem.AddResidualBlock(BoardCornerResidual::Create(corners[k], board[k]),
                                         new ceres::HuberLoss(options.huber_px),
                                         intrinsics.data(), poses[v].data.data());
        }
        BoundIntrinsics(&problem, intrinsics.data(), camera.width, camera.height);
        ceres::Solver::Summary summary;
        ceres::Solve(CeresOptions(options), &problem, &summary);
        {
            std::ostringstream text;
            text << "Ceres Solver Report: Iterations: " << summary.iterations.size() - 1
                 << ", Initial cost: " << summary.initial_cost << ", Final cost: "
                 << summary.final_cost << ", Termination: "
                 << ceres::TerminationTypeToString(summary.termination_type);
            Log(options, text.str());
        }
        if (summary.termination_type == ceres::FAILURE)
            return Fail(reason, "monocular_optimization_failed: " + summary.message);
        const Intrinsics full = Full(intrinsics);
        errors.assign(index.size(), kInf);
        for (std::size_t v = 0; v < index.size(); ++v)
            errors[v] = ViewError(full, poses[v], board, camera.views[index[v]].corners);
        const double limit = std::max(options.outlier_ratio * Median(errors),
                                      options.outlier_floor_px);
        std::vector<int> kept_index;
        std::vector<Pose> kept_poses;
        for (std::size_t v = 0; v < index.size(); ++v) {
            if (errors[v] <= limit) {
                kept_index.push_back(index[v]);
                kept_poses.push_back(poses[v]);
            }
        }
        if (kept_index.size() == index.size()) break;
        if (kept_index.size() < 3) return Fail(reason, "too_few_consistent_views");
        {
            std::ostringstream text;
            text << "dropped " << index.size() - kept_index.size() << " of " << index.size()
                 << " views above " << limit << " px";
            Log(options, text.str());
        }
        index.swap(kept_index);
        poses.swap(kept_poses);
        if (round == options.outlier_rounds) {
            // Last round removed views; recompute the statistics without solving again.
            errors.clear();
            for (std::size_t v = 0; v < index.size(); ++v)
                errors.push_back(ViewError(full, poses[v], board, camera.views[index[v]].corners));
        }
    }

    result->intrinsics = Full(intrinsics);
    result->frames.clear();
    for (int v : index) result->frames.push_back(camera.views[v].frame);
    result->camera_board = poses;
    result->view_errors = errors;
    double sum = 0;
    for (double e : errors) sum += e;
    result->mean_error_px = sum / static_cast<double>(errors.size());
    {
        const auto& i = result->intrinsics;
        std::ostringstream text;
        text << "fx:" << i[kFx] << ", fy:" << i[kFy] << ", cx:" << i[kCx] << ", cy:" << i[kCy]
             << ", xi:" << i[kXi] << ", lambda:" << i[kLambda] << ", alpha:" << i[kAlpha]
             << ", b:0, c:0; views:" << index.size() << ", mean error: "
             << result->mean_error_px;
        Log(options, text.str());
    }
    return true;
}

bool CalibrateRig(const std::vector<CameraData>& cameras,
                  const std::vector<MonocularResult>& monocular, int columns, int rows,
                  double square_size_mm, const SolverOptions& options, const RigLayout& layout,
                  RigResult* result, std::string* reason) {
    const std::size_t n = cameras.size();
    const std::size_t reference = layout.reference;
    if (result == nullptr || n == 0 || monocular.size() != n || reference >= n)
        return Fail(reason, "rig_input_invalid");
    for (const auto& [a, b] : layout.pairs)
        if (a >= n || b >= n || a == b) return Fail(reason, "rig_input_invalid");
    const auto board = BoardPoints(columns, rows, square_size_mm);

    // Per camera: frame -> (view index in CameraData, monocular pose, monocular error).
    struct Entry { int view; Pose pose; double error; };
    std::vector<std::map<int, Entry>> seen(n);
    for (std::size_t i = 0; i < n; ++i) {
        std::map<int, int> view_of_frame;
        for (std::size_t v = 0; v < cameras[i].views.size(); ++v)
            view_of_frame[cameras[i].views[v].frame] = static_cast<int>(v);
        for (std::size_t k = 0; k < monocular[i].frames.size(); ++k) {
            const int frame = monocular[i].frames[k];
            seen[i][frame] = {view_of_frame.at(frame), monocular[i].camera_board[k],
                              monocular[i].view_errors[k]};
        }
    }
    auto common = [&](std::size_t a, std::size_t b) {
        std::vector<int> frames;
        for (const auto& item : seen[a])
            if (seen[b].count(item.first)) frames.push_back(item.first);
        return frames;
    };

    // Initial extrinsics, chaining from the reference camera through cameras with common frames.
    std::vector<Pose> camera_rig(n);
    std::vector<bool> ready(n, false);
    ready[reference] = true;
    for (bool progress = true; progress;) {
        progress = false;
        for (std::size_t b = 0; b < n; ++b) {
            if (ready[b]) continue;
            // Prefer the first listed pair joining b to a placed camera, else any placed camera.
            std::size_t anchor = n;
            std::vector<int> frames;
            for (const auto& [first, second] : layout.pairs) {
                if (first != b && second != b) continue;
                const std::size_t other = first == b ? second : first;
                if (ready[other] && !(frames = common(other, b)).empty()) {
                    anchor = other;
                    break;
                }
            }
            if (anchor == n) {
                frames.clear();
                for (std::size_t a = 0; a < n; ++a) {
                    if (!ready[a]) continue;
                    auto candidate = common(a, b);
                    if (candidate.size() > frames.size()) {
                        frames = candidate;
                        anchor = a;
                    }
                }
            }
            if (anchor == n || frames.empty()) continue;
            double best = kInf;
            Pose chosen;
            for (int f : frames) {
                // T_b_rig = T_b_board * T_board_a * T_a_rig
                const Pose candidate = seen[b].at(f).pose * seen[anchor].at(f).pose.Inverse() *
                                       camera_rig[anchor];
                std::vector<double> errors;
                for (int g : frames) {
                    const Pose predicted = candidate * camera_rig[anchor].Inverse() *
                                           seen[anchor].at(g).pose;
                    errors.push_back(ViewError(monocular[b].intrinsics, predicted, board,
                                               cameras[b].views[seen[b].at(g).view].corners));
                }
                const double score = Median(errors);
                if (score < best) {
                    best = score;
                    chosen = candidate;
                }
            }
            if (!std::isfinite(best)) continue;
            camera_rig[b] = chosen;
            ready[b] = true;
            progress = true;
            std::ostringstream text;
            text << "camera_" << b << ": " << frames.size() << " candidate poses from frames "
                 << "shared with camera_" << anchor << ", median error " << best << " px";
            Log(options, text.str());
        }
    }
    for (std::size_t i = 0; i < n; ++i)
        if (!ready[i]) return Fail(reason, "rig_initialization_failed_for_camera_" + std::to_string(i));

    // Initial rig-to-board pose for every frame, from the camera that fits it best.
    std::map<int, Pose> rig_board;
    {
        std::map<int, double> best_error;
        for (std::size_t i = 0; i < n; ++i) {
            for (const auto& item : seen[i]) {
                auto it = best_error.find(item.first);
                if (it != best_error.end() && it->second <= item.second.error) continue;
                best_error[item.first] = item.second.error;
                rig_board[item.first] = camera_rig[i].Inverse() * item.second.pose;
            }
        }
    }

    std::vector<std::array<double, kEstimatedIntrinsics>> intrinsics(n);
    for (std::size_t i = 0; i < n; ++i) intrinsics[i] = Estimated(monocular[i].intrinsics);
    // Observations in the joint problem; a view whose initial projection fails is left out.
    std::vector<std::vector<int>> frames(n);
    for (std::size_t i = 0; i < n; ++i) {
        for (const auto& item : seen[i]) {
            const Pose predicted = camera_rig[i] * rig_board[item.first];
            if (ViewProjects(monocular[i].intrinsics, predicted, board))
                frames[i].push_back(item.first);
        }
    }

    std::vector<std::vector<double>> view_errors(n);
    for (int round = 0; round <= options.outlier_rounds; ++round) {
        ceres::Problem problem;
        for (std::size_t i = 0; i < n; ++i) {
            for (int frame : frames[i]) {
                const auto& corners = cameras[i].views[seen[i].at(frame).view].corners;
                for (std::size_t k = 0; k < board.size(); ++k) {
                    if (i == reference) {
                        problem.AddResidualBlock(
                            BoardCornerResidual::Create(corners[k], board[k]),
                            new ceres::HuberLoss(options.huber_px), intrinsics[i].data(),
                            rig_board[frame].data.data());
                    } else {
                        problem.AddResidualBlock(
                            RigCornerResidual::Create(corners[k], board[k]),
                            new ceres::HuberLoss(options.huber_px), intrinsics[i].data(),
                            camera_rig[i].data.data(), rig_board[frame].data.data());
                    }
                }
            }
            if (problem.HasParameterBlock(intrinsics[i].data()))
                BoundIntrinsics(&problem, intrinsics[i].data(), cameras[i].width, cameras[i].height);
        }
        ceres::Solver::Summary summary;
        ceres::Solve(CeresOptions(options), &problem, &summary);
        {
            std::ostringstream text;
            text << "Ceres Solver Report: Iterations: " << summary.iterations.size() - 1
                 << ", Initial cost: " << summary.initial_cost << ", Final cost: "
                 << summary.final_cost << ", Termination: "
                 << ceres::TerminationTypeToString(summary.termination_type);
            Log(options, text.str());
        }
        if (summary.termination_type == ceres::FAILURE)
            return Fail(reason, "joint_optimization_failed: " + summary.message);

        bool removed = false;
        for (std::size_t i = 0; i < n; ++i) {
            const Intrinsics full = Full(intrinsics[i]);
            view_errors[i].clear();
            for (int frame : frames[i])
                view_errors[i].push_back(ViewError(full, camera_rig[i] * rig_board[frame], board,
                                                   cameras[i].views[seen[i].at(frame).view].corners));
            if (round == options.outlier_rounds) continue;
            const double limit = std::max(options.outlier_ratio * Median(view_errors[i]),
                                          options.outlier_floor_px);
            std::vector<int> kept;
            for (std::size_t v = 0; v < frames[i].size(); ++v)
                if (view_errors[i][v] <= limit) kept.push_back(frames[i][v]);
            if (kept.size() != frames[i].size()) {
                std::ostringstream text;
                text << "camera_" << i << ": dropped " << frames[i].size() - kept.size()
                     << " views above " << limit << " px";
                Log(options, text.str());
                frames[i].swap(kept);
                removed = true;
            }
        }
        if (!removed) break;
        for (std::size_t i = 0; i < n; ++i)
            if (frames[i].size() < 3)
                return Fail(reason, "too_few_consistent_views_for_camera_" + std::to_string(i));
    }

    result->intrinsics.assign(n, Intrinsics{});
    result->camera_rig = camera_rig;
    result->frames = frames;
    result->camera_mean_error_px.assign(n, 0);
    double total = 0;
    std::size_t total_views = 0;
    for (std::size_t i = 0; i < n; ++i) {
        result->intrinsics[i] = Full(intrinsics[i]);
        double sum = 0;
        for (double e : view_errors[i]) sum += e;
        // Every view has the same number of corners, so the mean over views is the mean over
        // corners.
        result->camera_mean_error_px[i] = sum / static_cast<double>(view_errors[i].size());
        total += sum;
        total_views += view_errors[i].size();
    }
    result->camera_rig[reference] = Pose{};
    result->mean_error_px = total / static_cast<double>(total_views);
    return true;
}

}  // namespace tscm
