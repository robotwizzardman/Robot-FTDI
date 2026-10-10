#include "magnetometer_moving_average.hpp"
#include <cassert>
#include <cmath>
#include <limits>
int main() {
    imu::MagnetometerMovingAverage filter;
    for (int i = 1; i <= 100; ++i) {
        const auto result = filter.update(glm::dvec3(i, 2*i, -i));
        const double expected = i <= 33 ? (i+1)/2.0 : i-16.0;
        assert(std::abs(result.x-expected) < 1e-12);
        assert(std::abs(result.y-2*expected) < 1e-12);
        assert(std::abs(result.z+expected) < 1e-12);
    }
    filter.reset();
    assert(filter.update(glm::dvec3(99)).x == 99);
    filter.update(glm::dvec3(std::numeric_limits<double>::quiet_NaN()));
    assert(filter.update(glm::dvec3(1)).x == 50);
    assert(filter.update(glm::dvec3(6), 2).x == 6);
    assert(filter.update(glm::dvec3(10), 2).x == 8);
    assert(filter.update(glm::dvec3(20), 2).x == 15);
    assert(filter.update(glm::dvec3(42), 1).x == 42);
    assert(filter.update(glm::dvec3(7), 0).x == 7);
    assert(filter.update(glm::dvec3(4), 1001).x == 4);
    for (int i = 0; i < 1200; ++i)
        assert(filter.update(glm::dvec3(4), 1000).x == 4);
}
