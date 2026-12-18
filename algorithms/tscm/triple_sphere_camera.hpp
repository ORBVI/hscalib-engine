// SPDX-License-Identifier: MPL-2.0
// Triple Sphere Camera Model (TSCM) from Xie, Wang, Liu, "OmniVidar: Omnidirectional Depth
// Estimation from Multi-Fisheye Images", CVPR 2023, section 3.1, equations (1)-(14).
// Clean-room implementation written from the paper; see docs/DESIGN.md.
#pragma once

#include <array>
#include <cmath>

namespace tscm {

// Layout of the nine intrinsic values that the result types and tscm_physical.yaml carry:
// the seven parameters of the paper followed by two optional skew terms b and c,
//   u = fx * mx + b * my + cx,   v = c * mx + fy * my + cy.
// The calibration keeps b = c = 0 (the paper's model); they are honoured when projecting so
// that a nine-value vector always means the same camera.
enum IntrinsicIndex { kFx = 0, kFy, kCx, kCy, kXi, kLambda, kAlpha, kB, kC };
constexpr int kIntrinsicCount = 9;
constexpr int kEstimatedIntrinsics = 7;  // fx fy cx cy xi lambda alpha
using Intrinsics = std::array<double, kIntrinsicCount>;

namespace detail {
template <typename T> inline T Sqrt(const T& value) { using std::sqrt; return sqrt(value); }
}  // namespace detail

// w1 of equation (8): the half-angle limit of the final unified (pinhole + unit sphere) step.
inline double FinalSphereLimit(double alpha) {
    const double k = alpha / (1.0 - alpha);
    return alpha <= 0.5 ? k : 1.0 / k;
}

// Projection, equations (1)-(5). `intrinsics` holds nine values (see IntrinsicIndex).
// Returns false outside the model's invertible domain (z3 > -w1 * d3, the exact form of the
// valid region) or for degenerate input. Branches only test validity, so the function is
// usable with ceres::Jet for automatic differentiation.
template <typename T>
bool Project(const T* intrinsics, const T* point, T* pixel) {
    const T& x = point[0];
    const T& y = point[1];
    const T& z = point[2];
    const T xi = intrinsics[kXi];
    const T lambda = intrinsics[kLambda];
    const T alpha = intrinsics[kAlpha];
    if (!(alpha > T(0)) || !(alpha < T(1))) return false;
    const T r2 = x * x + y * y;
    const T d1 = detail::Sqrt(r2 + z * z);                       // (3)
    if (!(d1 > T(0))) return false;
    const T z2 = z + xi * d1;
    const T d2 = detail::Sqrt(r2 + z2 * z2);                     // (4)
    if (!(d2 > T(0))) return false;
    const T z3 = z2 + lambda * d2;
    const T d3 = detail::Sqrt(r2 + z3 * z3);                     // (5)
    if (!(d3 > T(0))) return false;
    const T k = alpha / (T(1) - alpha);
    const T w1 = alpha <= T(0.5) ? k : T(1) / k;                 // (8)
    if (!(z3 > -w1 * d3)) return false;
    const T zeta = z3 + k * d3;                                  // (2)
    if (!(zeta > T(0))) return false;
    const T mx = x / zeta;
    const T my = y / zeta;
    pixel[0] = intrinsics[kFx] * mx + intrinsics[kB] * my + intrinsics[kCx];  // (1)
    pixel[1] = intrinsics[kC] * mx + intrinsics[kFy] * my + intrinsics[kCy];
    return true;
}

inline bool Project(const Intrinsics& intrinsics, const std::array<double, 3>& point,
                    std::array<double, 2>* pixel) {
    return Project(intrinsics.data(), point.data(), pixel->data());
}

// Valid region exactly as printed in equations (6)-(8): z > -w2 * d1. The paper derives w2
// treating the two sphere shifts as one shift (xi + lambda); it is an approximation of the
// exact domain used by Project() (tests/test_triple_sphere_camera.cpp measures the gap).
inline bool InPaperValidRegion(const Intrinsics& i, const std::array<double, 3>& p) {
    const double d1 = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
    const double w1 = FinalSphereLimit(i[kAlpha]);
    const double s = i[kXi] + i[kLambda];
    const double w2 = (s + w1) / std::sqrt(1.0 + s * s + 2.0 * w1 * s);  // (7)
    return p[2] > -w2 * d1;                                            // (6)
}

// Closed-form unprojection, equations (9)-(13), returning a unit bearing.
// Note on (14): with zeta = alpha / (1 - alpha) the formula inverts (1)-(5) for every alpha;
// the printed alternative (1 - alpha) / alpha for alpha > 0.5 does not (see the tests), so the
// projection's own k = alpha / (1 - alpha) is used here.
inline bool Unproject(const Intrinsics& i, const std::array<double, 2>& pixel,
                      std::array<double, 3>* bearing) {
    const double det = i[kFx] * i[kFy] - i[kB] * i[kC];
    if (!(std::abs(det) > 0) || !(i[kAlpha] > 0) || !(i[kAlpha] < 1)) return false;
    const double du = pixel[0] - i[kCx];
    const double dv = pixel[1] - i[kCy];
    const double x = (i[kFy] * du - i[kB] * dv) / det;   // normalized coordinate
    const double y = (-i[kC] * du + i[kFx] * dv) / det;
    const double k = i[kAlpha] / (1.0 - i[kAlpha]);
    const double r2 = x * x + y * y;
    const double g_radicand = 1.0 + (1.0 - k * k) * r2;
    if (!(g_radicand >= 0)) return false;
    const double gamma = (k + std::sqrt(g_radicand)) / (r2 + 1.0);          // (13)
    const double gk = gamma - k;
    const double lambda = i[kLambda];
    const double eta_radicand = lambda * lambda * gk * gk - lambda * lambda + 1.0;
    if (!(eta_radicand >= 0)) return false;
    const double eta = lambda * gk + std::sqrt(eta_radicand);                // (12)
    const double mz = eta * gk - lambda;                                     // (11)
    const double xi = i[kXi];
    const double mu_radicand = xi * xi * mz * mz - xi * xi + 1.0;
    if (!(mu_radicand >= 0)) return false;
    const double mu = xi * mz + std::sqrt(mu_radicand);                      // (10)
    std::array<double, 3> b{{mu * eta * gamma * x, mu * eta * gamma * y, mu * mz - xi}};  // (9)
    const double n = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    if (!(n > 0) || !std::isfinite(n)) return false;
    for (auto& v : b) v /= n;
    *bearing = b;
    return true;
}

// Incidence angle (radians from the optical axis) of the exact valid-region boundary along a
// meridian, found by bisection on Project(). Used for documentation and tests.
inline double MaxIncidenceAngle(const Intrinsics& i) {
    double lo = 0.0, hi = 3.14159265358979323846;
    for (int it = 0; it < 80; ++it) {
        const double mid = 0.5 * (lo + hi);
        std::array<double, 3> p{{std::sin(mid), 0.0, std::cos(mid)}};
        std::array<double, 2> uv{};
        (Project(i, p, &uv) ? lo : hi) = mid;
    }
    return lo;
}

}  // namespace tscm
