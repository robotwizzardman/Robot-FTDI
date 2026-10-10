#include "magnetometer_calibration.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

namespace {
std::array<std::array<float, 3>, 20000> points{};

void checkEllipsoid(glm::dvec3 center, glm::dvec3 axes, double noise = 0.0, bool hemisphere = false) {
    constexpr std::size_t count = 20000;
    for (std::size_t i = 0; i < count; ++i) {
        const double z = 1.0 - (hemisphere ? 1.0 : 2.0) * (i + 0.5) / count;
        const double phi = i * 2.399963229728653;
        const double r = std::sqrt(1.0 - z*z);
        const glm::dvec3 direction(r * std::cos(phi), r * std::sin(phi), z);
        for (int j = 0; j < 3; ++j)
            points[i][j] = static_cast<float>(center[j] + axes[j] *
                (direction[j] + noise * std::sin(i * (0.731 + j))));
    }
    const auto fit = magnetometer::fitAxisAlignedEllipsoid(points.data(), count);
    assert(fit);
    for (int j = 0; j < 3; ++j) {
        const double tolerance = axes[j] * (noise ? 0.005 : 0.0001);
        assert(std::abs(fit->center[j] - center[j]) < tolerance);
        assert(std::abs(fit->semiAxes[j] - axes[j]) < tolerance);
    }
}
}

int main() {
    using magnetometer::fitAxisAlignedEllipsoid;
    checkEllipsoid({0, 0, 0}, {1, 1, 1});
    checkEllipsoid({20, -30, 10}, {50, 80, 35});
    checkEllipsoid({100, -200, 50}, {5, 12, 8}); // Origin outside: negative quadratic coefficients.
    checkEllipsoid({0.0002, -0.0001, 0.0003}, {0.001, 0.003, 0.002});
    checkEllipsoid({20000, -30000, 10000}, {50000, 80000, 35000});
    checkEllipsoid({20, -30, 10}, {50, 80, 35}, 0.01);
    checkEllipsoid({20, -30, 10}, {50, 80, 35}, 0.0, true);
    checkEllipsoid({1, 0, 0}, {1, 1, 1}); // Surface through original origin is valid after centering.
    assert(!fitAxisAlignedEllipsoid(nullptr, 20));
    assert(!fitAxisAlignedEllipsoid(points.data(), 5));
    for (auto& point : points) point = {{1, 2, 3}};
    assert(!fitAxisAlignedEllipsoid(points.data(), points.size()));
    for (std::size_t i = 0; i < points.size(); ++i)
        points[i] = {{float(std::cos(i)), float(std::sin(i)), 1.0f}};
    assert(!fitAxisAlignedEllipsoid(points.data(), points.size()));
    // BVLS must enforce positive axes even where unconstrained LS fits a hyperboloid.
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double t = 2.0 * i / points.size() - 1.0;
        points[i] = {{float(std::cosh(t)*std::cos(i)), float(std::cosh(t)*std::sin(i)), float(std::sinh(t))}};
    }
    const auto constrained = fitAxisAlignedEllipsoid(points.data(), points.size());
    assert(constrained && constrained->boundLimited);
    assert(constrained->semiAxes.x > 0 && constrained->semiAxes.y > 0 && constrained->semiAxes.z > 0);
    points[0][0] = std::numeric_limits<float>::quiet_NaN();
    assert(!fitAxisAlignedEllipsoid(points.data(), points.size()));
    std::cout << "Ellipsoid BVLS: exact/noisy fits, hemisphere, scales, translated origin, constrained shape, invalid inputs OK\n";
}
