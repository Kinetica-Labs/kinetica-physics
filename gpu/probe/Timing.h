#pragma once
// Наименьшее время из repeats прогонов, мкс: помеха время только прибавляет.

#include <chrono>
#include <functional>

namespace kp::gpu {

inline double fastest(int repeats, const std::function<void()>& run) {
    double best = 1e300;
    for (int r = 0; r < repeats; ++r) {
        const auto start = std::chrono::steady_clock::now();
        run();
        const double micro = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
        best = micro < best ? micro : best;
    }
    return best;
}

} // namespace kp::gpu
