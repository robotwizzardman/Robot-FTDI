#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>

namespace magnetometer {
constexpr unsigned capacity = 20000;
using Point = std::array<float, 3>;
struct Plot {
    std::array<Point, capacity> points{};
    std::array<bool, capacity> recent{};
    unsigned count = 0;
    std::array<double, 3> mean{};
    std::array<double, 3> radius{{1, 1, 1}};
};
class Data {
public:
    Plot plot;
    std::array<double, 3> sum{};
    std::string error;
    bool usable = false;
    static constexpr const char* header = "index,mx,my,mz\n";
    static constexpr unsigned rowBytes = 39;

    bool load(const char* path) {
        if (!close()) return false;
        usable = false;
        path_ = path;
        std::error_code errorCode;
        const bool exists = std::filesystem::exists(path_, errorCode);
        if (errorCode) return fail("Nie mozna sprawdzic CSV");
        if (!exists) return clear();
        std::ifstream input(path_, std::ios::binary);
        std::string line;
        if (!std::getline(input, line) || line != "index,mx,my,mz") return fail("Niepoprawny naglowek CSV");
        plot.count = 0; plot.recent.fill(false); sum = {}; dirty_.fill(false);
        while (plot.count < capacity && std::getline(input, line)) {
            unsigned index = 0; Point point{}; int consumed = 0;
            if (input.eof() || line.size() != rowBytes - 1 ||
                std::sscanf(line.c_str(), "%u,%f,%f,%f%n", &index, &point[0], &point[1], &point[2], &consumed) != 4 ||
                consumed != int(line.size()) || index != plot.count) return fail("Niepoprawny rekord CSV");
            char canonical[rowBytes + 1];
            if (!format(index, point, canonical) || std::memcmp(canonical, line.data(), rowBytes - 1))
                return fail("Niepoprawna szerokosc rekordu CSV");
            plot.points[plot.count++] = point;
            for (int axis = 0; axis < 3; ++axis) sum[axis] += point[axis];
        }
        if (input.bad()) return fail("Blad odczytu CSV");
        usable = true; error.clear(); statistics(); return true;
    }
    bool clear() {
        // Explicit clear discards pending samples as well as the file contents.
        usable = false;
        std::ofstream output(path_, std::ios::binary | std::ios::trunc);
        output << header; output.flush();
        if (!output) return fail("Nie mozna wyczyscic CSV");
        plot = {}; sum = {}; dirty_.fill(false); usable = true; error.clear(); return true;
    }
    bool write(unsigned index, const Point& point) {
        if (!usable || index > plot.count || index >= capacity) return fail("Indeks poza zapisanymi rekordami");
        char row[rowBytes + 1];
        if (!format(index, point, row)) return fail("Pomiar poza zakresem CSV");
        Point rounded{};
        unsigned parsed;
        std::sscanf(row, "%u,%f,%f,%f", &parsed, &rounded[0], &rounded[1], &rounded[2]);
        for (int axis = 0; axis < 3; ++axis) {
            if (index < plot.count) sum[axis] -= plot.points[index][axis];
            sum[axis] += rounded[axis];
        }
        plot.points[index] = rounded;
        plot.recent[index] = true;
        dirty_[index] = true;
        if (index == plot.count) ++plot.count;
        return true;
    }
    bool close() {
        if (std::none_of(dirty_.begin(), dirty_.end(), [](bool v) { return v; })) return true;
        std::fstream file(path_, std::ios::binary | std::ios::in | std::ios::out);
        if (!file) return fail("Nie mozna otworzyc CSV do zapisu");
        for (unsigned i = 0; i < plot.count;) {
            if (!dirty_[i]) { ++i; continue; }
            file.seekp(std::streamoff(std::strlen(header)) + std::streamoff(i) * rowBytes);
            do {
                char row[rowBytes + 1];
                if (!format(i, plot.points[i], row)) return fail("Pomiar poza zakresem CSV");
                file.write(row, rowBytes);
                ++i;
            } while (i < plot.count && dirty_[i]);
        }
        file.flush(); bool ok = bool(file); file.close(); ok = ok && !file.fail();
        // Keep dirty flags on failure so the next close can retry.
        if (!ok) return fail("Blad zapisu CSV");
        dirty_.fill(false); error.clear();
        return true;
    }
    void statistics() {
        for (int axis = 0; axis < 3; ++axis) plot.mean[axis] = plot.count ? sum[axis] / plot.count : 0;
        plot.radius = {};
        for (unsigned i = 0; i < plot.count; ++i)
            for (int plane = 0; plane < 3; ++plane) {
                const double x = plot.points[i][plane] - plot.mean[plane];
                const double y = plot.points[i][(plane + 1) % 3] - plot.mean[(plane + 1) % 3];
                plot.radius[plane] = std::max(plot.radius[plane], x*x + y*y);
            }
        for (double& radius : plot.radius) radius = std::max(0.0001, std::sqrt(radius));
    }
private:
    static bool format(unsigned index, const Point& point, char* row) {
        long scaled[3];
        for (int axis = 0; axis < 3; ++axis) {
            if (!std::isfinite(point[axis]) || std::abs(double(point[axis])) > 9999.9999) return false;
            scaled[axis] = std::lround(double(point[axis]) * 10000);
            if (std::abs(scaled[axis]) > 99999999) return false;
        }
        return std::snprintf(row, rowBytes + 1, "%05u,%c%04ld.%04ld,%c%04ld.%04ld,%c%04ld.%04ld\n", index,
            scaled[0] < 0 ? '-' : '+', std::abs(scaled[0])/10000, std::abs(scaled[0])%10000,
            scaled[1] < 0 ? '-' : '+', std::abs(scaled[1])/10000, std::abs(scaled[1])%10000,
            scaled[2] < 0 ? '-' : '+', std::abs(scaled[2])/10000, std::abs(scaled[2])%10000) == rowBytes;
    }
    bool fail(const char* message) { error = path_ + ": " + message; return false; }
    std::string path_;
    std::array<bool, capacity> dirty_{};
};
}
