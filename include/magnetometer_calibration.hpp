#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <glm/vec3.hpp>

namespace magnetometer {

struct AxisAlignedEllipsoid {
    glm::dvec3 center{0.0};
    glm::dvec3 semiAxes{0.0};
    double radialRms = 0.0;
    bool boundLimited = false;
};

struct FitOptions {
    // Bounds apply to coefficients in centered, uniformly RMS-scaled coordinates,
    // not directly to physical offsets/radii. Positive quadratics force an ellipsoid.
    std::array<double, 6> lower{{0.05, 0.05, 0.05, -10.0, -10.0, -10.0}};
    std::array<double, 6> upper{{20.0, 20.0, 20.0, 10.0, 10.0, 10.0}};
};
struct FitDiagnostics {
    const char* error = nullptr;
    std::array<double, 6> coefficients{};
    unsigned iterations = 0;
};

// Unweighted BVLS: A*u*u + B*v*v + C*w*w + D*u + E*v + F*w = 1,
// where (u,v,w) = (point - sampleMean) / RMS distance from sampleMean.
// Returns (x0,y0,z0) and positive (a,b,c) for
// ((x-x0)/a)^2 + ((y-y0)/b)^2 + ((z-z0)/c)^2 = 1.
// Axes are aligned with the sensor axes; no rotation or outlier rejection.
// Only the first count samples are used; the input is not modified.
// nullopt: invalid input, rank deficiency or solver failure. A bound-limited
// solution is returned explicitly flagged; this is not proof of physical accuracy.
std::optional<AxisAlignedEllipsoid> fitAxisAlignedEllipsoid(
    const std::array<float, 3>* points, std::size_t count,
    const FitOptions& options = {}, FitDiagnostics* diagnostics = nullptr);

}
