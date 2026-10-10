#pragma once
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <locale>
#include "magnetometer_data.hpp"
#include "magnetometer_calibration.hpp"

namespace magnetometer {
inline std::uint64_t fingerprint(const Plot& plot) {
    std::uint64_t hash = 14695981039346656037ull;
    for (unsigned i = 0; i < plot.count; ++i) for (float value : plot.points[i]) {
        std::uint32_t bits;
        static_assert(sizeof(bits) == sizeof(value), "32-bit float required");
        std::memcpy(&bits, &value, sizeof(bits));
        for (int j = 0; j < 4; ++j) { hash ^= (bits >> (j*8)) & 255; hash *= 1099511628211ull; }
    }
    return hash;
}
inline bool saveCalibration(const char* path, const Plot& plot, const AxisAlignedEllipsoid& fit) {
    std::ofstream file(path, std::ios::trunc);
    file.imbue(std::locale::classic());
    file << "robot_axes_v2 " << plot.count << ' ' << fingerprint(plot) << '\n' << std::setprecision(17);
    for (int i = 0; i < 3; ++i) file << fit.center[i] << ' ' << fit.semiAxes[i] << '\n';
    file << fit.radialRms << ' ' << fit.boundLimited << '\n';
    file.flush();
    return bool(file);
}
inline std::optional<AxisAlignedEllipsoid> loadCalibration(const char* path, const Plot& plot) {
    std::ifstream file(path);
    file.imbue(std::locale::classic());
    std::string version;
    unsigned count;
    std::uint64_t hash;
    if (!(file >> version >> count >> hash) || (version != "robot_axes_v1" && version != "robot_axes_v2") || count < 6 || count > capacity
        || plot.count != count || hash != fingerprint(plot)) return std::nullopt;
    AxisAlignedEllipsoid fit;
    for (int i = 0; i < 3; ++i)
        if (!(file >> fit.center[i] >> fit.semiAxes[i]) || !std::isfinite(fit.center[i])
            || !std::isfinite(fit.semiAxes[i]) || fit.semiAxes[i] <= 0) return std::nullopt;
    if (version == "robot_axes_v2" && (!(file >> fit.radialRms >> fit.boundLimited)
        || !std::isfinite(fit.radialRms) || fit.radialRms < 0)) return std::nullopt;
    return fit;
}
}
