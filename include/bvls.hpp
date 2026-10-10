#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace numeric {
enum class BvlsStatus { Converged, InvalidInput, IterationLimit, NumericalFailure };
template<std::size_t N> struct BvlsResult {
    std::array<double, N> x{};
    BvlsStatus status = BvlsStatus::InvalidInput;
    unsigned iterations = 0;
};

// Cold-start bounded-variable LS, active-set algorithm of Stark & Parker (1995),
// section 2: https://www.stat.berkeley.edu/~stark/Preprints/bvls.pdf
// Independently implemented with fixed storage and freshly computed QR for each
// free set. Finite bounds (including equal bounds) and M >= N are supported.
template<std::size_t M, std::size_t N>
BvlsResult<N> bvls(const std::array<std::array<double, N>, M>& a,
                   const std::array<double, M>& b,
                   const std::array<double, N>& lower,
                   const std::array<double, N>& upper,
                   unsigned maxIterations = 1000, double tolerance = 1e-10)
{
    static_assert(M >= N && N > 0, "BVLS requires M >= N > 0");
    BvlsResult<N> result;
    if (!std::isfinite(tolerance) || tolerance <= 0) return result;
    std::array<int, N> state{}; // -1 lower, +1 upper, 0 free, 2 fixed
    double aNorm2 = 0, bNorm2 = 0;
    for (std::size_t i = 0; i < M; ++i) {
        if (!std::isfinite(b[i])) return result;
        bNorm2 += b[i]*b[i];
        for (double value : a[i]) {
            if (!std::isfinite(value)) return result;
            aNorm2 += value*value;
        }
    }
    if (!std::isfinite(aNorm2) || !std::isfinite(bNorm2)) return result;
    for (std::size_t j = 0; j < N; ++j) {
        if (!std::isfinite(lower[j]) || !std::isfinite(upper[j]) || lower[j] > upper[j]) return result;
        result.x[j] = lower[j];
        state[j] = lower[j] == upper[j] ? 2 : -1;
    }
    std::array<bool, N> blocked{};
    std::array<std::size_t, N> order{};
    std::size_t freeCount = 0;
    const double rankTolerance = 1e-12 * std::sqrt(aNorm2);

    auto solveFree = [&](std::array<double, N>& candidate) {
        std::array<std::array<double, N + 1>, N> qr{};
        for (std::size_t i = 0; i < M; ++i) {
            std::array<double, N + 1> row{};
            row[freeCount] = b[i];
            for (std::size_t j = 0; j < N; ++j)
                if (state[j] != 0) row[freeCount] -= a[i][j]*result.x[j];
            for (std::size_t j = 0; j < freeCount; ++j) row[j] = a[i][order[j]];
            for (std::size_t j = 0; j < freeCount; ++j) {
                const double length = std::hypot(qr[j][j], row[j]);
                if (length == 0) continue;
                const double c = qr[j][j]/length, s = row[j]/length;
                qr[j][j] = length;
                for (std::size_t k = j + 1; k <= freeCount; ++k) {
                    const double old = qr[j][k];
                    qr[j][k] = c*old + s*row[k];
                    row[k] = -s*old + c*row[k];
                }
            }
        }
        candidate = result.x;
        for (std::size_t reverse = freeCount; reverse > 0; --reverse) {
            const std::size_t j = reverse - 1;
            if (qr[j][j] <= rankTolerance) return false;
            double rhs = qr[j][freeCount];
            for (std::size_t k = j + 1; k < freeCount; ++k) rhs -= qr[j][k]*candidate[order[k]];
            candidate[order[j]] = rhs/qr[j][j];
            if (!std::isfinite(candidate[order[j]])) return false;
        }
        return true;
    };

    while (result.iterations < maxIterations) {
        std::array<double, N> w{};
        double residual2 = 0;
        for (std::size_t i = 0; i < M; ++i) {
            double residual = b[i];
            for (std::size_t j = 0; j < N; ++j) residual -= a[i][j]*result.x[j];
            residual2 += residual*residual;
            for (std::size_t j = 0; j < N; ++j) w[j] += a[i][j]*residual;
        }
        const double threshold = tolerance * std::max(1.0, std::sqrt(aNorm2)*(std::sqrt(bNorm2) + std::sqrt(residual2)));
        std::size_t release = N;
        double worst = threshold, violation = 0;
        for (std::size_t j = 0; j < N; ++j) {
            const double v = state[j] == -1 ? w[j] : state[j] == 1 ? -w[j] : state[j] == 0 ? std::abs(w[j]) : 0;
            violation = std::max(violation, v);
            if ((state[j] == -1 || state[j] == 1) && !blocked[j] && v > worst) { worst = v; release = j; }
        }
        if (violation <= threshold) { result.status = BvlsStatus::Converged; return result; }
        if (release == N) { result.status = BvlsStatus::NumericalFailure; return result; }
        const int oldState = state[release];
        state[release] = 0;
        order[freeCount++] = release; // Recently released column last, as in the paper.
        bool first = true;
        while (true) {
            if (++result.iterations > maxIterations) { result.status = BvlsStatus::IterationLimit; return result; }
            std::array<double, N> candidate{};
            if (!solveFree(candidate) || (first &&
                ((oldState == -1 && candidate[release] <= lower[release]) ||
                 (oldState == 1 && candidate[release] >= upper[release])))) {
                if (!first) { result.status = BvlsStatus::NumericalFailure; return result; }
                state[release] = oldState; --freeCount; blocked[release] = true;
                break;
            }
            first = false;
            double step = 1.0;
            std::size_t hit = N;
            int hitState = 0;
            for (std::size_t k = 0; k < freeCount; ++k) {
                const auto j = order[k];
                const double delta = candidate[j] - result.x[j];
                if (candidate[j] < lower[j] || candidate[j] > upper[j]) {
                    const int side = candidate[j] < lower[j] ? -1 : 1;
                    const double bound = side == -1 ? lower[j] : upper[j];
                    const double alpha = (bound - result.x[j])/delta;
                    if (alpha <= step) { step = std::clamp(alpha, 0.0, 1.0); hit = j; hitState = side; }
                }
            }
            for (std::size_t k = 0; k < freeCount; ++k) {
                const auto j = order[k];
                result.x[j] = std::clamp(result.x[j] + step*(candidate[j] - result.x[j]), lower[j], upper[j]);
            }
            blocked = {};
            if (hit == N) break;
            state[hit] = hitState;
            result.x[hit] = hitState == -1 ? lower[hit] : upper[hit];
            std::size_t remaining = 0;
            for (std::size_t k = 0; k < freeCount; ++k) {
                const auto j = order[k];
                if (result.x[j] <= lower[j]) state[j] = -1;
                else if (result.x[j] >= upper[j]) state[j] = 1;
                if (state[j] == 0) order[remaining++] = j;
            }
            freeCount = remaining;
        }
    }
    result.status = BvlsStatus::IterationLimit;
    return result;
}
}
