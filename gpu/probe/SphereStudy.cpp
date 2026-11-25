// gpu-spheres — массовый режим M1: N шаров падают решёткой в ящик и ложатся кучей. Печатает мс на кадр (кадр 1/60 с,
// подшагов и проходов — по SphereSystem::Settings), шагов мира в секунду, переполнения ячеек, нечисла, наибольшее
// перекрытие. Аргументы: число шаров [кадров [подшагов [проходов [ω [масштаб масс [усреднять 0/1 [слоёв решётки]]]]]]];
// без числа слоёв решётка — куб, с ним — широкий слой на полу шириной под это число слоёв.

#include "SphereSystem.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv) {
    const int count = argc > 1 ? std::atoi(argv[1]) : 1000000, frames = argc > 2 ? std::atoi(argv[2]) : 300;
    kp::gpu::SphereSystem::Settings settings;
    if (argc > 3) settings.substeps = std::atoi(argv[3]);
    if (argc > 4) settings.iterations = std::atoi(argv[4]);
    if (argc > 5) settings.omega = float(std::atof(argv[5]));
    if (argc > 6) settings.stacking = float(std::atof(argv[6]));
    if (argc > 7) settings.average = std::atoi(argv[7]);
    const int layers = argc > 8 ? std::atoi(argv[8]) : int(std::ceil(std::cbrt(double(count))));
    const int side = int(std::ceil(std::sqrt(double(count) / layers)));
    const float pitch = 0.11f, half = pitch * float(side) / 2 + 0.5f;
    std::vector<float> positions;
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const float jitter = 0.001f * float((i * 7919) % 11 - 5);
        positions.insert(positions.end(), {pitch * float(x - side / 2) + jitter, 0.1f + pitch * float(y), pitch * float(z - side / 2) - jitter});
    }
    settings.boxLow[0] = settings.boxLow[2] = -half, settings.boxHigh[0] = settings.boxHigh[2] = half;
    settings.boxHigh[1] = 0.2f + pitch * float(count / (side * side) + 2);
    try {
        kp::gpu::SphereSystem spheres(positions, settings);
        double worst = 0, total = 0;
        for (int frame = 1; frame <= frames; ++frame) {
            const auto start = std::chrono::steady_clock::now();
            spheres.step(1.0f / 60), spheres.finish();
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            total += ms, worst = ms > worst ? ms : worst;
            if (frame % 60 != 0) continue;
            int deep = 0, broken = 0;
            const float depth = spheres.deepestOverlap(0.005f, deep, broken);
            std::printf("подшагов %d × проходов %d, шаров %d, кадр %d: %.2f мс, среднее %.2f мс (%.0f кадров/с), худший %.2f; перекрытие наибольшее %.1f мм, "
                        "больше 5 мм у %d шаров, нечисел %d\n", settings.substeps, settings.iterations, count, frame, ms, total / frame, 1000 * frame / total,
                        worst, 1000 * depth, deep, broken);
        }
    } catch (const std::exception& error) {
        std::printf("отказ: %s\n", error.what());
        return 2;
    }
}
