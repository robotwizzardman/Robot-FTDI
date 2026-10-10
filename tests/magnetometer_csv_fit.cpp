#include "magnetometer_calibration.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    static std::array<std::array<float,3>,20000> points{};
    int failures=0;
    for (int file=1;file<argc;++file) {
        std::ifstream input(argv[file]);
        if (!input) return 2;
        std::string line; std::getline(input,line);
        std::size_t count=0;
        while(count<points.size() && std::getline(input,line)) {
            for(char& c:line) if(c==',')c=' ';
            std::istringstream row(line); unsigned index;
            if(!(row>>index>>points[count][0]>>points[count][1]>>points[count][2])) return 3;
            ++count;
        }
        magnetometer::FitDiagnostics info;
        const auto fit=magnetometer::fitAxisAlignedEllipsoid(points.data(),count,{},&info);
        std::cout<<argv[file]<<" N="<<count;
        if(!fit){++failures;std::cout<<" FAILED: "<<info.error<<'\n';continue;}
        std::cout<<" center="<<fit->center.x<<','<<fit->center.y<<','<<fit->center.z
            <<" axes="<<fit->semiAxes.x<<','<<fit->semiAxes.y<<','<<fit->semiAxes.z
            <<" RMS="<<fit->radialRms<<" bound="<<fit->boundLimited<<" iterations="<<info.iterations<<'\n';
    }
    return failures?1:0;
}
