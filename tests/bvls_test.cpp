#include "bvls.hpp"
#include <cassert>
#include <iostream>
#include <random>

int main() {
    const std::array<std::array<double, 2>, 2> a{{{{1,1}}, {{0,1}}}};
    const std::array<double, 2> b{{3,0}}, lower{{0,0}}, upper{{1,1}};
    const auto coupled = numeric::bvls(a,b,lower,upper);
    assert(coupled.status == numeric::BvlsStatus::Converged);
    assert(std::abs(coupled.x[0]-1)<1e-9 && std::abs(coupled.x[1]-1)<1e-9);
    const auto fixed = numeric::bvls(a,b,std::array<double,2>{{0,.5}},std::array<double,2>{{1,.5}});
    assert(fixed.status == numeric::BvlsStatus::Converged && fixed.x[1] == .5);
    const auto invalid = numeric::bvls(a,b,upper,lower);
    assert(invalid.status == numeric::BvlsStatus::InvalidInput);
    assert(numeric::bvls(a,b,lower,upper,0).status == numeric::BvlsStatus::IterationLimit);
    std::mt19937 rng(4321);
    std::normal_distribution<double> normal;
    for (int run=0; run<500; ++run) {
        std::array<std::array<double,6>,10> matrix{};
        std::array<double,10> rhs{};
        std::array<double,6> lo{}, hi{};
        for (int i=0;i<10;++i) {
            rhs[i] = normal(rng)*5;
            for (double& x:matrix[i]) x=normal(rng);
        }
        for (int j=0;j<6;++j) {lo[j] = normal(rng); hi[j]=lo[j]+std::abs(normal(rng));}
        if (run%7==0) hi[0]=lo[0];
        const auto fit = numeric::bvls(matrix,rhs,lo,hi);
        assert(fit.status == numeric::BvlsStatus::Converged);
        for (int j=0;j<6;++j) {
            assert(fit.x[j]>=lo[j] && fit.x[j]<=hi[j]);
            double gradient=0;
            for (int i=0;i<10;++i) {
                double residual=-rhs[i];
                for (int k=0;k<6;++k) residual+=matrix[i][k]*fit.x[k];
                gradient+=matrix[i][j]*residual;
            }
            if (lo[j]==hi[j]) continue;
            if (std::abs(fit.x[j]-lo[j])<1e-9) assert(gradient>=-1e-6);
            else if (std::abs(fit.x[j]-hi[j])<1e-9) assert(gradient<=1e-6);
            else assert(std::abs(gradient)<1e-6);
        }
    }
    std::cout << "BVLS: coupled bounds, fixed bounds, invalid bounds, iteration limit, 500 randomized KKT checks OK\n";
}
