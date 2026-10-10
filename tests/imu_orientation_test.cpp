#include "imu_orientation.hpp"
#include "magnetometer_calibration_store.hpp"
#include "shared_state.hpp"
#include <cassert>
#include <iostream>
#include <limits>

namespace {
double error(const glm::dquat& a, const glm::dquat& b) {
    return 1.0 - std::abs(glm::dot(a, b));
}
glm::dquat pose(double roll, double pitch, double yaw) {
    return glm::dquat(glm::dvec3(roll, pitch, yaw) * (imu::pi/180));
}
const glm::dvec3 gravity(0, 0, 1), field(0.6, 0, 0.8);
const magnetometer::AxisAlignedEllipsoid fit{{100, -200, 300}, {400, 600, 500}};
glm::dvec3 magFor(const glm::dquat& q) {
    return fit.center + fit.semiAxes * (glm::conjugate(q) * field);
}
}

int main(int argc, char** argv) {
    assert(argc == 2);
    for (double roll : {-60., -30., 0., 30., 60.})
        for (double pitch : {-60., -30., 0., 30., 60.})
            for (double yaw : {-179., -90., 0., 45., 90., 179.}) {
                imu::OrientationFilter filter;
                const auto expected = pose(roll, pitch, yaw);
                assert(filter.update(glm::conjugate(expected)*gravity, glm::dvec3(0), magFor(expected), fit, 0));
                assert(error(filter.quaternion(), expected) < 1e-12);
            }
    for (double amplitude : {0.2, 0.5, 1.5, 9.040280}) {
        imu::OrientationFilter amplitudeFilter;
        const auto expected = pose(25, -20, 70);
        const auto magnetic = fit.center + amplitude * (magFor(expected) - fit.center);
        for (int step = 0; step < 3; ++step) {
            assert(amplitudeFilter.update(glm::conjugate(expected)*gravity,
                glm::dvec3(0), magnetic, fit, .033));
            assert(error(amplitudeFilter.quaternion(), expected) < 1e-12);
        }
    }
    imu::OrientationFilter filter;
    auto q = pose(25, -20, 179);
    assert(filter.update(glm::conjugate(q)*gravity, glm::dvec3(0), magFor(q), fit, 0));
    const glm::dvec3 omega(10, -15, 100);
    for (int i = 0; i < 200; ++i) {
        const double dt = i % 2 ? 0.025 : 0.041;
        q = glm::normalize(q * glm::angleAxis(glm::length(omega)*imu::pi/180*dt, glm::normalize(omega)));
        assert(filter.update(glm::conjugate(q)*gravity, omega, magFor(q), fit, dt));
        assert(error(filter.quaternion(), q) < 1e-10);
    }
    filter.reset(); q = pose(0, 0, 179);
    assert(filter.update(gravity, glm::dvec3(0), magFor(q), fit, 0));
    assert(filter.update(gravity, glm::dvec3(0), magFor(pose(0, 0, -179)), fit, 0.033));
    assert(std::abs(imu::eulerDegrees(filter.quaternion()).z - (imu::useGyro ? 179.04 : -179.0)) < 1e-8);
    const auto parent = pose(30, 20, 120), local = pose(10, -15, 25);
    const glm::dvec3 relative = imu::relativeDegrees(parent, parent*local);
    assert(glm::length(relative - glm::dvec3(10,-15,25)) < 1e-8);
    assert(!filter.update(glm::dvec3(0), glm::dvec3(0), magFor(q), fit, .033));
    assert(!filter.update(gravity, glm::dvec3(0), fit.center, fit, .033));
    assert(!filter.update(gravity, glm::dvec3(0), fit.center + fit.semiAxes*glm::dvec3(0,0,1), fit, .033));
    assert(!filter.update(gravity, glm::dvec3(0), magFor(q), fit, -1));
    assert(filter.update(gravity, glm::dvec3(0), magFor(pose(0,0,70)), fit, 1));
    assert(std::abs(imu::eulerDegrees(filter.quaternion()).z - 70) < 1e-8);
    if constexpr (!imu::useGyro) {
        const auto expected = pose(25, -20, 70);
        for (int i = 0; i < 1000; ++i) {
            assert(filter.update(glm::conjugate(expected)*gravity,
                glm::dvec3(100, -6.9, 50), magFor(expected), fit, .078));
            assert(error(filter.quaternion(), expected) < 1e-12);
        }
        assert(filter.update(glm::conjugate(expected)*gravity,
            glm::dvec3(std::numeric_limits<double>::quiet_NaN()), magFor(expected), fit, .078));
        assert(error(filter.quaternion(), expected) < 1e-12);
    }
    ImuModule module; module.neck_orientation = true;
    const std::uint8_t bytes[] = {1,0,2,0,0,128};
    assert((decodeImuVector(module, bytes) == std::array<std::int32_t,3>{{32768,2,1}}));
    static magnetometer::Plot plot;
    plot.count = magnetometer::capacity;
    for (unsigned i = 0; i < plot.count; ++i) plot.points[i] = {{float(i), 2, 3}};
    assert(magnetometer::saveCalibration(argv[1], plot, fit));
    const auto loaded = magnetometer::loadCalibration(argv[1], plot);
    assert(loaded && loaded->center == fit.center && loaded->semiAxes == fit.semiAxes);
    plot.count = 7500;
    assert(magnetometer::saveCalibration(argv[1], plot, fit));
    assert(magnetometer::loadCalibration(argv[1], plot));
    plot.points[10][0] += 1;
    assert(!magnetometer::loadCalibration(argv[1], plot));
    std::cout << "Orientation: initial yaw, tilted gyro, wrap, relative rotation, invalid data, restart, calibration persistence OK\n";
}
