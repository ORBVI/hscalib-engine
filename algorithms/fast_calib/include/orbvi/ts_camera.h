#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

#include <Eigen/Core>
#include <ceres/jet.h>

namespace orbvi {
namespace detail {

template <typename T>
inline bool tsFinite(const T& value) {
  using std::isfinite;
  return isfinite(value);
}

template <typename T, int N>
inline bool tsFinite(const ceres::Jet<T, N>& value) {
  if (!tsFinite(value.a)) return false;
  for (int i = 0; i < N; ++i) {
    if (!tsFinite(value.v[i])) return false;
  }
  return true;
}

}  // namespace detail

// Triple-sphere fisheye model. Intrinsics are
// [fx, fy, cx, cy, xi, lamda, alpha, b, c], including the two skew terms.
class TSCamera {
 public:
  std::array<double, 9> intrinsics{{1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0}};
  double max_incidence_deg = 100.0;

  TSCamera() = default;
  explicit TSCamera(const std::array<double, 9>& values, double max_deg = 100.0)
      : intrinsics(values), max_incidence_deg(max_deg) {
    if (!validParameters()) throw std::invalid_argument("Invalid triple-sphere camera parameters");
  }

  bool validParameters() const {
    for (double value : intrinsics) {
      if (!std::isfinite(value)) return false;
    }
    if (!(intrinsics[0] > 0.0 && intrinsics[1] > 0.0 &&
          intrinsics[6] > 0.0 && intrinsics[6] < 1.0 &&
          std::isfinite(max_incidence_deg) && max_incidence_deg > 0.0 &&
          max_incidence_deg <= 180.0)) return false;
    const double determinant = intrinsics[0] * intrinsics[1] - intrinsics[7] * intrinsics[8];
    return std::isfinite(determinant) &&
           std::abs(determinant) > 1e-12 * intrinsics[0] * intrinsics[1];
  }

  // On failure pixel is unchanged. Branches inspect only model validity; all
  // arithmetic in the accepted domain supports Ceres automatic differentiation.
  template <typename T>
  bool project(const T* point, T* pixel) const {
    if (!point || !pixel || !validParameters()) return false;
    for (int i = 0; i < 3; ++i) {
      if (!detail::tsFinite(point[i])) return false;
    }
    using std::sqrt;
    const T xy2 = point[0] * point[0] + point[1] * point[1];
    const T d1 = sqrt(xy2 + point[2] * point[2]);
    if (!detail::tsFinite(d1) || !(d1 > T(0))) return false;
    constexpr double kPi = 3.14159265358979323846;
    if (point[2] / d1 < T(std::cos(max_incidence_deg * kPi / 180.0) - 1e-12)) return false;

    const T z2 = point[2] + T(intrinsics[4]) * d1;
    const T d2 = sqrt(xy2 + z2 * z2);
    if (!detail::tsFinite(d2) || !(d2 > T(0)) ||
        !(d1 + T(intrinsics[4]) * point[2] > T(0))) return false;
    const T z3 = z2 + T(intrinsics[5]) * d2;
    const T d3 = sqrt(xy2 + z3 * z3);
    if (!detail::tsFinite(d3) || !(d3 > T(0)) ||
        !(d2 + T(intrinsics[5]) * z2 > T(0))) return false;

    const double k = intrinsics[6] / (1.0 - intrinsics[6]);
    const double w1 = k <= 1.0 ? k : 1.0 / k;
    // Select the invertible branch of the final sphere mapping.
    if (!(z3 > -T(w1) * d3)) return false;
    const T denominator = z3 + T(k) * d3;
    if (!detail::tsFinite(denominator) || !(denominator > T(0))) return false;
    const T mx = point[0] / denominator;
    const T my = point[1] / denominator;
    const T u = T(intrinsics[0]) * mx + T(intrinsics[7]) * my + T(intrinsics[2]);
    const T v = T(intrinsics[8]) * mx + T(intrinsics[1]) * my + T(intrinsics[3]);
    if (!detail::tsFinite(u) || !detail::tsFinite(v)) return false;
    pixel[0] = u;
    pixel[1] = v;
    return true;
  }

  bool project(const Eigen::Vector3d& point, Eigen::Vector2d& pixel) const {
    return project(point.data(), pixel.data());
  }

  // Return a unit bearing, including bearings behind the camera when permitted
  // by the configured incidence limit and the model's invertible domain.
  bool unproject(const Eigen::Vector2d& pixel, Eigen::Vector3d& bearing) const {
    if (!validParameters() || !pixel.allFinite()) return false;
    const double x = pixel.x() - intrinsics[2];
    const double y = pixel.y() - intrinsics[3];
    const double determinant = intrinsics[0] * intrinsics[1] - intrinsics[7] * intrinsics[8];
    const double mx = (intrinsics[1] * x - intrinsics[7] * y) / determinant;
    const double my = (-intrinsics[8] * x + intrinsics[0] * y) / determinant;
    const double k = intrinsics[6] / (1.0 - intrinsics[6]);
    const double r2 = mx * mx + my * my;
    const double radicand_g = 1.0 + (1.0 - k * k) * r2;
    if (!std::isfinite(radicand_g) || radicand_g <= 0.0) return false;
    const double g = (k + std::sqrt(radicand_g)) / (r2 + 1.0);
    const double gk = g - k;
    const double la = intrinsics[5];
    const double xi = intrinsics[4];
    const double radicand_y = (gk * gk - 1.0) * la * la + 1.0;
    if (!std::isfinite(radicand_y) || radicand_y <= 0.0) return false;
    const double sphere_y = la * gk + std::sqrt(radicand_y);
    const double mz = sphere_y * gk;
    const double radicand_mu = xi * xi * ((mz - la) * (mz - la) - 1.0) + 1.0;
    if (!std::isfinite(radicand_mu) || radicand_mu <= 0.0) return false;
    const double mu = xi * (mz - la) + std::sqrt(radicand_mu);
    Eigen::Vector3d result(mu * sphere_y * g * mx, mu * sphere_y * g * my,
                           mu * (mz - la) - xi);
    const double norm = result.norm();
    if (!result.allFinite() || !std::isfinite(norm) || norm <= 0.0) return false;
    result /= norm;
    Eigen::Vector2d check;
    if (!project(result, check)) return false;
    bearing = result;
    return true;
  }
};

}  // namespace orbvi
