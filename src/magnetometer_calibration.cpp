#include "magnetometer_calibration.hpp"
#include "bvls.hpp"
#include <cmath>

namespace magnetometer {
std::optional<AxisAlignedEllipsoid> fitAxisAlignedEllipsoid(
    const std::array<float, 3>* points, std::size_t count,
    const FitOptions& options, FitDiagnostics* diagnostics)
{
    if (diagnostics) *diagnostics = {};
    auto fail = [&](const char* reason) -> std::optional<AxisAlignedEllipsoid> {
        if (diagnostics) diagnostics->error = reason;
        return std::nullopt;
    };
    if (!points || count < 6) return fail("za malo punktow (minimum 6)");
    for (int j = 0; j < 6; ++j)
        if (!std::isfinite(options.lower[j]) || !std::isfinite(options.upper[j])
            || options.lower[j] > options.upper[j] || (j < 3 && options.lower[j] <= 0))
            return fail("niepoprawne granice BVLS");
    glm::dvec3 origin(0.0);
    for (std::size_t i = 0; i < count; ++i) for (int j = 0; j < 3; ++j) {
        if (!std::isfinite(points[i][j])) return fail("pomiar NaN/Inf");
        origin[j] += points[i][j];
    }
    origin /= static_cast<double>(count);
    double scale = 0;
    for (std::size_t i = 0; i < count; ++i) for (int j = 0; j < 3; ++j) {
        const double delta = points[i][j] - origin[j];
        scale += delta*delta;
    }
    scale = std::sqrt(scale/static_cast<double>(count));
    if (!std::isfinite(scale) || scale <= 0) return fail("brak rozrzutu punktow");

    // Compress the entire unweighted LS objective to R*x = Q^T*b with streaming
    // QR. The discarded squared residual is constant in x. BVLS can then operate
    // on six rows without allocating a sample-count-sized matrix.
    std::array<std::array<double, 7>, 6> upper{};
    for (std::size_t i = 0; i < count; ++i) {
        const double x = (points[i][0]-origin.x)/scale;
        const double y = (points[i][1]-origin.y)/scale;
        const double z = (points[i][2]-origin.z)/scale;
        std::array<double, 7> row{{x*x, y*y, z*z, x, y, z, 1.0}};
        for (int j = 0; j < 6; ++j) {
            const double length = std::hypot(upper[j][j], row[j]);
            if (length == 0) continue;
            const double c = upper[j][j]/length, s = row[j]/length;
            upper[j][j] = length;
            for (int k = j+1; k < 7; ++k) {
                const double old = upper[j][k];
                upper[j][k] = c*old + s*row[k];
                row[k] = -s*old + c*row[k];
            }
        }
    }
    std::array<std::array<double, 6>, 6> a{};
    std::array<double, 6> b{};
    const double rankTolerance = 1e-10 * std::sqrt(static_cast<double>(count));
    for (int j = 0; j < 6; ++j) {
        if (upper[j][j] <= rankTolerance) return fail("niewystarczajacy rozrzut 3D (uklad osobliwy)");
        b[j] = upper[j][6];
        for (int k = 0; k < 6; ++k) a[j][k] = upper[j][k];
    }
    const auto solution = numeric::bvls(a, b, options.lower, options.upper);
    if (diagnostics) {
        diagnostics->coefficients = solution.x;
        diagnostics->iterations = solution.iterations;
    }
    if (solution.status != numeric::BvlsStatus::Converged)
        return fail(solution.status == numeric::BvlsStatus::IterationLimit
            ? "BVLS: limit iteracji" : "BVLS: blad numeryczny");
    const auto& coefficient = solution.x;
    AxisAlignedEllipsoid result;
    glm::dvec3 center(0.0);
    double level = 1;
    for (int j = 0; j < 3; ++j) {
        center[j] = -coefficient[j+3]/(2*coefficient[j]);
        level += coefficient[j]*center[j]*center[j];
    }
    result.center = origin + scale*center;
    for (int j = 0; j < 3; ++j) {
        result.semiAxes[j] = scale*std::sqrt(level/coefficient[j]);
        if (!std::isfinite(result.center[j]) || !std::isfinite(result.semiAxes[j]) || result.semiAxes[j] <= 0)
            return fail("niepoprawne parametry elipsoidy");
    }
    for (int j = 0; j < 6; ++j) {
        const double tolerance = 1e-8 * std::max(1.0, std::abs(coefficient[j]));
        result.boundLimited |= std::abs(coefficient[j]-options.lower[j]) <= tolerance
            || std::abs(coefficient[j]-options.upper[j]) <= tolerance;
    }
    double squaredError = 0;
    for (std::size_t i = 0; i < count; ++i) {
        double radius2 = 0;
        for (int j = 0; j < 3; ++j) {
            const double v = (points[i][j]-result.center[j])/result.semiAxes[j];
            radius2 += v*v;
        }
        const double residual = std::sqrt(radius2)-1;
        squaredError += residual*residual;
    }
    result.radialRms = std::sqrt(squaredError/static_cast<double>(count));
    return result;
}
}
