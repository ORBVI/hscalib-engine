// SPDX-License-Identifier: MPL-2.0
// Triple Sphere model: round trip over the whole valid field of view, valid-region boundary,
// analytic (automatic) Jacobians against central differences.
#include "triple_sphere_camera.hpp"

#include <ceres/jet.h>

#include <cmath>
#include <cstdio>
#include <iostream>
#include <vector>

namespace {

int failures = 0;
void Expect(bool condition, const char* what, double value = 0) {
    if (condition) return;
    ++failures;
    std::fprintf(stderr, "FAIL: %s (%g)\n", what, value);
}

constexpr double kPi = 3.14159265358979323846;

std::vector<tscm::Intrinsics> Models() {
    return {
        // station A-like lens, alpha > 0.5
        {{615.8, 615.7, 610.6, 501.0, -0.211, -0.062, 0.5915, 0.0, 0.0}},
        // alpha < 0.5 and positive sphere shifts
        {{350.0, 352.0, 640.0, 512.0, 0.35, 0.20, 0.42, 0.0, 0.0}},
        // strong alpha, opposite shifts, with skew terms
        {{480.0, 470.0, 630.0, 545.0, -0.45, 0.30, 0.71, 1.5, -0.8}},
        // the unified model (xi = lambda = 0, alpha = 0.5)
        {{500.0, 500.0, 639.5, 539.5, 0.0, 0.0, 0.5, 0.0, 0.0}},
    };
}

std::array<double, 3> Direction(double theta, double phi) {
    return {{std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta)}};
}

// Unprojection with equation (14) as printed (zeta = (1 - alpha) / alpha for alpha > 0.5).
bool UnprojectPrintedEq14(const tscm::Intrinsics& i, double u, double v, std::array<double, 3>* out) {
    const double x = (u - i[tscm::kCx]) / i[tscm::kFx], y = (v - i[tscm::kCy]) / i[tscm::kFy];
    const double a = i[tscm::kAlpha];
    const double zeta = a <= 0.5 ? a / (1 - a) : (1 - a) / a;
    const double r2 = x * x + y * y;
    const double gamma = (zeta + std::sqrt(1 + (1 - zeta * zeta) * r2)) / (r2 + 1);
    const double l = i[tscm::kLambda], xi = i[tscm::kXi];
    const double eta = l * (gamma - zeta) + std::sqrt(l * l * (gamma - zeta) * (gamma - zeta) - l * l + 1);
    const double mz = eta * (gamma - zeta) - l;
    const double mu = xi * mz + std::sqrt(xi * xi * mz * mz - xi * xi + 1);
    std::array<double, 3> b{{mu * eta * gamma * x, mu * eta * gamma * y, mu * mz - xi}};
    const double n = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    for (auto& c : b) c /= n;
    *out = b;
    return std::isfinite(n);
}

void TestRoundTrip() {
    for (const auto& K : Models()) {
        const double limit = tscm::MaxIncidenceAngle(K);
        double worst_angle = 0, worst_pixel = 0;
        int samples = 0;
        for (double theta = 0; theta < limit - 1e-6; theta += limit / 400) {
            for (double phi = -kPi; phi < kPi; phi += kPi / 90) {
                const auto d = Direction(theta, phi);
                std::array<double, 2> uv{};
                if (!tscm::Project(K, d, &uv)) {
                    Expect(false, "projection inside the valid region failed", theta);
                    continue;
                }
                std::array<double, 3> back{};
                Expect(tscm::Unproject(K, uv, &back), "unprojection of a projected point failed", theta);
                const double dot = d[0] * back[0] + d[1] * back[1] + d[2] * back[2];
                worst_angle = std::max(worst_angle, std::acos(std::min(1.0, dot)));
                std::array<double, 2> again{};
                tscm::Project(K, back, &again);
                worst_pixel = std::max(worst_pixel, std::hypot(again[0] - uv[0], again[1] - uv[1]));
                ++samples;
            }
        }
        std::printf("round trip: alpha=%.3f valid field of view %.2f deg, %d directions, "
                    "max angle error %.2e rad, max pixel error %.2e px\n",
                    K[tscm::kAlpha], 2 * limit * 180 / kPi, samples, worst_angle, worst_pixel);
        Expect(worst_angle < 1e-7, "round trip angle error", worst_angle);
        Expect(worst_pixel < 1e-6, "round trip pixel error", worst_pixel);
    }
}

void TestBoundary() {
    for (const auto& K : Models()) {
        const double limit = tscm::MaxIncidenceAngle(K);
        const double k = K[tscm::kAlpha] / (1 - K[tscm::kAlpha]);
        const double w1 = tscm::FinalSphereLimit(K[tscm::kAlpha]);
        if (limit > kPi - 1e-6) continue;  // whole sphere valid (alpha <= 0.5, weak shifts)
        for (double phi = -kPi; phi < kPi; phi += kPi / 8) {
            std::array<double, 2> uv{};
            Expect(tscm::Project(K, Direction(limit - 1e-6, phi), &uv), "just inside projects", limit);
            Expect(!tscm::Project(K, Direction(limit + 1e-6, phi), &uv), "just outside rejected", limit);
            // On the boundary the final sphere point satisfies z3 = -w1 * d3 (equation (8)).
            const auto d = Direction(limit, phi);
            const double d1 = 1.0, z2 = d[2] + K[tscm::kXi] * d1;
            const double d2 = std::sqrt(d[0] * d[0] + d[1] * d[1] + z2 * z2);
            const double z3 = z2 + K[tscm::kLambda] * d2;
            const double d3 = std::sqrt(d[0] * d[0] + d[1] * d[1] + z3 * z3);
            Expect(std::abs(z3 / d3 + w1) < 1e-6, "boundary is z3 = -w1 d3", z3 / d3 + w1);
        }
        // Paper's region (6)-(7) versus the exact domain: report and bound the difference.
        double paper = 0;
        for (double theta = 0; theta < kPi; theta += 1e-4)
            if (tscm::InPaperValidRegion(K, Direction(theta, 0.3))) paper = theta;
        std::printf("valid region: alpha=%.3f k=%.3f exact half-angle %.3f deg, eq. (6)-(8) %.3f deg\n",
                    K[tscm::kAlpha], k, limit * 180 / kPi, paper * 180 / kPi);
        Expect(std::abs(paper - limit) * 180 / kPi < 6.0, "paper region close to exact", paper - limit);
    }
}

void TestPrintedEquation14() {
    // For alpha > 0.5 the printed choice of zeta in (14) does not invert (1)-(5); the
    // implementation uses alpha / (1 - alpha), which does (see TestRoundTrip).
    const auto K = Models()[0];
    std::array<double, 2> uv{};
    const auto d = Direction(1.2, 0.4);
    tscm::Project(K, d, &uv);
    std::array<double, 3> back{};
    UnprojectPrintedEq14(K, uv[0], uv[1], &back);
    const double angle = std::acos(std::min(1.0, d[0] * back[0] + d[1] * back[1] + d[2] * back[2]));
    std::printf("equation (14) as printed, alpha=%.3f: round trip error %.3f deg\n",
                K[tscm::kAlpha], angle * 180 / kPi);
    Expect(angle > 1e-3, "printed equation (14) differs for alpha > 0.5", angle);
}

void TestJacobians() {
    using Jet = ceres::Jet<double, 12>;  // 9 intrinsics + 3 point coordinates
    double worst = 0;
    for (const auto& K : Models()) {
        const double limit = tscm::MaxIncidenceAngle(K);
        for (double theta = 0.05; theta < limit - 0.02; theta += limit / 13) {
            for (double phi = -3.0; phi < 3.0; phi += 0.7) {
                auto d = Direction(theta, phi);
                for (auto& c : d) c *= 1500.0;  // a point at 1.5 m
                Jet ji[9], jp[3], jo[2];
                for (int k = 0; k < 9; ++k) ji[k] = Jet(K[k], k);
                for (int k = 0; k < 3; ++k) jp[k] = Jet(d[k], 9 + k);
                Expect(tscm::Project(ji, jp, jo), "jet projection", theta);
                for (int p = 0; p < 12; ++p) {
                    tscm::Intrinsics Kp = K, Km = K;
                    auto dp = d, dm = d;
                    const double h = p < 9 ? 1e-6 * std::max(1.0, std::abs(K[p])) : 1e-4;
                    if (p < 9) { Kp[p] += h; Km[p] -= h; } else { dp[p - 9] += h; dm[p - 9] -= h; }
                    std::array<double, 2> a{}, b{};
                    tscm::Project(Kp, dp, &a);
                    tscm::Project(Km, dm, &b);
                    for (int r = 0; r < 2; ++r) {
                        const double numeric = (a[r] - b[r]) / (2 * h);
                        const double analytic = jo[r].v[p];
                        const double error = std::abs(numeric - analytic) / std::max(1.0, std::abs(analytic));
                        worst = std::max(worst, error);
                    }
                }
            }
        }
    }
    std::printf("jacobian: max relative difference to central differences %.2e\n", worst);
    Expect(worst < 1e-5, "jacobian matches central differences", worst);
}

}  // namespace

int main() {
    TestRoundTrip();
    TestBoundary();
    TestPrintedEquation14();
    TestJacobians();
    if (failures) {
        std::fprintf(stderr, "%d triple sphere checks failed\n", failures);
        return 1;
    }
    std::printf("triple sphere camera model tests passed\n");
    return 0;
}
