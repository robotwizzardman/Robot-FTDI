#pragma once
#include <array>
#include <algorithm>
#include <cstddef>
#include <cmath>
#include <glm/glm.hpp>

namespace imu {
class MagnetometerMovingAverage {
public:
    static constexpr int maxWindowSize = 1000;
    void reset() {
        next_ = count_ = 0;
        sum_ = glm::dvec3(0.0);
    }
    glm::dvec3 update(const glm::dvec3& sample, int requestedWindow = 33) {
        const auto window = static_cast<std::size_t>(std::clamp(requestedWindow, 1, maxWindowSize));
        if (window != windowSize_) {
            reset();
            windowSize_ = window;
        }
        if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.z))
            return sample;
        if (count_ == windowSize_) sum_ -= samples_[next_];
        else ++count_;
        samples_[next_] = sample;
        sum_ += sample;
        next_ = (next_ + 1) % windowSize_;
        // Startup uses only received samples, never zero-padding.
        return sum_ / static_cast<double>(count_);
    }
private:
    std::array<glm::dvec3, maxWindowSize> samples_{};
    std::size_t windowSize_ = 33;
    glm::dvec3 sum_{0.0};
    std::size_t next_ = 0, count_ = 0;
};
}
