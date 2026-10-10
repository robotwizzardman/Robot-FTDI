#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include "magnetometer_calibration.hpp"

// Set to 1 to restore the previous gyro integration and complementary correction.
#ifndef ROBOT_ORIENTATION_USE_GYRO
#define ROBOT_ORIENTATION_USE_GYRO 0
#endif

namespace imu {
constexpr bool useGyro = ROBOT_ORIENTATION_USE_GYRO != 0;
constexpr double pi = 3.14159265358979323846;

inline bool finite(const glm::dvec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline std::optional<double> heading(const glm::dvec3& mag, double roll, double pitch) {
    if (!finite(mag) || !std::isfinite(roll) || !std::isfinite(pitch)) return std::nullopt;
    const double x = mag.x*std::cos(pitch) + mag.y*std::sin(roll)*std::sin(pitch)
        + mag.z*std::cos(roll)*std::sin(pitch);
    const double y = mag.y*std::cos(roll) - mag.z*std::sin(roll);
    // After ellipsoid correction the nominal magnetic norm is one.
    if (x*x + y*y < 1e-6 * glm::dot(mag, mag) || glm::dot(mag, mag) < 1e-12)
        return std::nullopt;
    return std::atan2(-y, x);
}

inline glm::dvec3 eulerDegrees(const glm::dquat& q) {
    const glm::dmat3 r = glm::mat3_cast(q);
    const double pitch = std::asin(std::clamp(-r[0][2], -1.0, 1.0));
    if (std::abs(std::cos(pitch)) < 1e-8)
        return glm::dvec3(0, pitch, std::atan2(-r[1][0], r[1][1])) * (180.0/pi);
    return glm::dvec3(std::atan2(r[1][2], r[2][2]), pitch,
        std::atan2(r[0][1], r[0][0])) * (180.0/pi);
}

inline glm::dvec3 relativeDegrees(const glm::dquat& parent, const glm::dquat& child) {
    return eulerDegrees(glm::normalize(glm::conjugate(parent) * child));
}

class OrientationFilter {
public:
    const char* error() const { return error_; }
    void reset() { initialized_ = false; q_ = glm::dquat(1, 0, 0, 0); }
    const glm::dquat& quaternion() const { return q_; }

    // Already aligned robot axes. Acceleration in g, gyro in deg/s,
    // magnetic input in the same units as the CSV fitted by LS.
    bool update(const glm::dvec3& accel, const glm::dvec3& gyro,
                const glm::dvec3& magnetic, const magnetometer::AxisAlignedEllipsoid& fit, double dt) {
        error_ = nullptr;
        if (!finite(accel) || (useGyro && !finite(gyro)) || !finite(magnetic) || !finite(fit.center)
            || !finite(fit.semiAxes) || fit.semiAxes.x <= 0 || fit.semiAxes.y <= 0 || fit.semiAxes.z <= 0
            || !std::isfinite(dt) || dt < 0) return fail("niepoprawne dane lub parametry");
        const glm::dvec3 mag = (magnetic - fit.center) / fit.semiAxes;
        const double aNorm = glm::length(accel), mNorm = glm::length(mag);
        if (!std::isfinite(mNorm))
            return fail("niepoprawna dlugosc wektora magnetometru");
        if (aNorm < 0.1 || aNorm > 2.1) return fail("akcelerometr poza zakresem 0.1-2.1 g");
        const double roll = std::atan2(accel.y, accel.z);
        const double pitch = std::atan2(-accel.x, std::hypot(accel.y, accel.z));
        const auto yaw = heading(mag, roll, pitch);
        if (!yaw) return fail("za mala pozioma skladowa pola magnetycznego");
        if constexpr (!useGyro) {
            // Absolute attitude from gravity and calibrated magnetic heading.
            // No gyro integration or complementary correction in this mode.
            q_ = glm::normalize(glm::dquat(glm::dvec3(roll, pitch, *yaw)));
            initialized_ = true;
            return true;
        }
        const bool gravityReliable = aNorm > 0.8 && aNorm < 1.2;
        if (!initialized_ || dt > 0.25) {
            if (!gravityReliable) return fail("start orientacji wymaga przyspieszenia 0.8-1.2 g");
            q_ = glm::normalize(glm::dquat(glm::dvec3(roll, pitch, *yaw)));
            initialized_ = true;
            return true;
        }
        const glm::dvec3 omega = gyro * (pi/180.0);
        const double speed = glm::length(omega);
        if (speed > 1e-12) q_ = glm::normalize(q_ * glm::angleAxis(speed * dt, omega / speed));
        if (gravityReliable) {
            const glm::dquat observation(glm::dvec3(roll, pitch, *yaw));
            // alpha=0.98 at a nominal 33 ms, independent of actual sample interval.
            const double gain = 1.0 - std::exp(std::log(0.98) * dt / 0.033);
            q_ = glm::normalize(glm::slerp(q_, observation, gain));
        }
        return true;
    }
private:
    bool fail(const char* message) { error_ = message; return false; }
    const char* error_ = nullptr;
    bool initialized_ = false;
    glm::dquat q_{1, 0, 0, 0};
};
}
