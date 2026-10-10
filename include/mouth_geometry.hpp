#pragma once

#include <algorithm>
#include <cmath>

namespace mouth_geometry
{
constexpr double crank = 12.5;
constexpr double coupler = 35.0;
constexpr double half_spacing = 22.0;
constexpr double pi = 3.14159265358979323846;
constexpr double servo_limit = pi / 4.0;

inline double neutralX()
{
    return std::sqrt(coupler * coupler - (half_spacing - crank) * (half_spacing - crank));
}

// Coordinates are in mm. Servo pivots: (0, +/-half_spacing).
// Zero servo angles point towards each other; the working assembly is on x >= 0.
inline bool reachable(double x, double y)
{
    if (!std::isfinite(x) || !std::isfinite(y) || x < 0.0) return false;
    for (int sign : {-1, 1})
    {
        const double dy = y - sign * half_spacing;
        const double distance = std::hypot(x, dy);
        if (distance < std::abs(coupler - crank) || distance > coupler + crank) return false;
        const double alpha = std::atan2(dy, x);
        const double beta = std::acos(std::clamp((crank * crank + distance * distance - coupler * coupler) /
            (2.0 * crank * distance), -1.0, 1.0));
        const double zero = -sign * pi / 2.0;
        bool possible = false;
        for (double angle : {alpha - beta, alpha + beta})
            possible |= std::abs(std::remainder(angle - zero, 2.0 * pi)) <= servo_limit + 1e-9;
        if (!possible) return false;
    }
    return true;
}

// First boundary along a ray from the neutral position. This keeps dragging
// within the connected working region, including its curved inner boundaries.
inline double rayLimit(double angle)
{
    const double dx = std::cos(angle), dy = std::sin(angle);
    double low = 0.0, high = 0.0;
    for (high = 0.125; high <= 2.0 * (crank + coupler); high += 0.125)
    {
        if (!reachable(neutralX() + high * dx, high * dy)) break;
        low = high;
    }
    for (int i = 0; i < 32; ++i)
    {
        const double mid = (low + high) * 0.5;
        if (reachable(neutralX() + mid * dx, mid * dy)) low = mid;
        else high = mid;
    }
    return low;
}

inline void constrain(float& x, float& y)
{
    if (!std::isfinite(x) || !std::isfinite(y)) { x = static_cast<float>(neutralX()); y = 0; }
    const double dx = x - neutralX();
    const double radius = std::hypot(dx, static_cast<double>(y));
    if (radius < 1e-8) return;
    const double angle = std::atan2(y, dx);
    const double limit = rayLimit(angle) * (1.0 - 1e-6);
    if (radius > limit)
    {
        x = static_cast<float>(neutralX() + std::cos(angle) * limit);
        y = static_cast<float>(std::sin(angle) * limit);
    }
}
}
