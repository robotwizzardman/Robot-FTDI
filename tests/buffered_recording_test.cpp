#include "magnetometer_data.hpp"
#include "imu_debug_writer.hpp"
#include <iostream>
#include <stdexcept>
#include <iterator>

static void check(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}
static std::string read(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>()};
}
int main() {
    try {
        std::filesystem::create_directories("build/buffered_recording_test");
        const char* path = "build/buffered_recording_test/mag.csv";
        magnetometer::Data data;
        check(data.load(path), "load"); check(data.clear(), "clear");
        const auto empty = read(path);
        check(data.write(0, {1,2,3}) && data.write(1, {4,5,6}), "RAM append");
        check(read(path) == empty, "append touched disk before close");
        check(!data.write(3, {0,0,0}), "allowed hole");
        check(data.close(), "flush");
        const auto saved = read(path);
        check(saved.size() == empty.size()+2*magnetometer::Data::rowBytes, "fixed rows");
        check(data.write(0, {-7,8,9}), "overwrite RAM");
        check(read(path) == saved, "overwrite touched disk before close");
        check(data.close(), "overwrite flush");
        magnetometer::Data loaded;
        check(loaded.load(path), "reload");
        check(loaded.plot.count == 2 && loaded.plot.points[0][0] == -7 && loaded.plot.points[1][0] == 4, "overwrite lost old row");
        for (unsigned i=2;i<magnetometer::capacity;++i) check(data.write(i, {1,2,3}), "fill");
        check(data.close(), "full flush");
        check(loaded.load(path) && loaded.plot.count==magnetometer::capacity, "full reload");

        const char* log="build/buffered_recording_test/debug.csv";
        { std::ofstream truncate(log); }
        {
            ImuDebugWriter writer(log);
            for (unsigned i=0;i<300;++i) {
                ImuDebugWriter::Record r; r.sensor=i%3; r.cycle=i; r.session=123; r.valid=true;
                check(writer.push(r), "enqueue");
            }
            writer.stop();
            check(!writer.failed() && !writer.dropped(), "writer failure");
        }
        const auto first=read(log);
        check(std::count(first.begin(),first.end(),'\n')==301, "shutdown lost rows");
        {
            ImuDebugWriter writer(log); ImuDebugWriter::Record r;
            check(writer.push(r), "append enqueue"); writer.stop();
            check(!writer.failed(), "append failure");
        }
        const auto appended=read(log);
        check(std::count(appended.begin(),appended.end(),'\n')==302, "duplicate header");
        {
            ImuDebugWriter writer("build/buffered_recording_test/no_directory/debug.csv");
            ImuDebugWriter::Record r; writer.push(r); writer.stop();
            check(writer.failed(), "missing write error");
        }
        const char* timing="build/buffered_recording_test/timing.csv";
        { std::ofstream truncate(timing); }
        {
            ImuDebugWriter writer(timing, true);
            ImuDebugWriter::Record r;
            r.session=123; r.cycle=7; r.dt=1.25; r.bytes={36,34,12,0};
            std::snprintf(r.error.data(),r.error.size(),"SPI_Read");
            check(writer.push(r), "timing enqueue"); writer.stop();
            check(!writer.failed(), "timing write");
        }
        const auto timingText=read(timing);
        check(timingText.find("duration_ms")!=std::string::npos &&
            timingText.find("SPI_Read,36,34,12,0,1.25")!=std::string::npos, "timing format");
        std::cout<<"buffered recording tests passed\n";
    } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
