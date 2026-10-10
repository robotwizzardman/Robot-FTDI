
#include "magnetometer_kalman.hpp"
#include <cassert>
#include <iostream>
int main() {
    imu::MagnetometerKalman f;
    assert(f.update({4,5,6},10) == glm::dvec3(4,5,6));
    double inputEnergy=0, outputEnergy=0;
    for (int i=0;i<2000;++i) {
        const double noise=i%2 ? 1 : -1;
        const auto y=f.update(glm::dvec3(4,5,6)+glm::dvec3(noise),10);
        if(i>100) { inputEnergy+=noise*noise; outputEnergy+=(y.x-4)*(y.x-4); }
    }
    assert(outputEnergy < inputEnergy*0.01);
    assert(f.update({20,30,40},1)==glm::dvec3(20,30,40));
    f.reset();
    assert(f.update({0,0,0},10)==glm::dvec3(0));
    for(int i=0;i<1000;++i) f.update({0,0,0},10);
    assert(std::abs(f.update({1,2,3},10).x-0.1)<1e-10);
    for(int i=0;i<1000;++i) f.update({1,2,3},10);
    assert(glm::length(f.update({1,2,3},10)-glm::dvec3(1,2,3))<1e-10);
    f.reset();
    assert(f.update({7,8,9},10)==glm::dvec3(7,8,9));
    std::cout << "Kalman: noise attenuation, bypass, steady gain, convergence and reset OK\n";
}
