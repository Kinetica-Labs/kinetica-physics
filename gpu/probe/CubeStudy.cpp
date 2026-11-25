// gpu-cubes — массовый режим M2: весь кадр на карте во float (CubeSystem). Каждые 60 кадров печатает мс на кадр, кадров в
// секунду, наибольшее перекрытие, число пар, нечисла и среднюю скорость кубов. Сцены:
//   по умолчанию — N кубов с ребром 10 см падают решёткой в ящик и ложатся кучей;
//   BENCH=сторона — трёхмерная пирамида кубов с ребром 40 см, как у сравнения с Box3D (validation/engines/common.h).
// KP_STAGES=1 — ещё время стадий кадра (с ожиданием карты после каждой: кадр от этого дольше).
// Аргументы: число кубов [кадров [подшагов [слоёв решётки [частота контакта, Гц]]]]; без числа слоёв решётка — куб.

#include "CubeSystem.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <vector>

extern const char kKernelsFloatPtx[];

using kp::gpu::CubeSystem;

namespace {

struct Scene {
    std::vector<float> positions;
    CubeSystem::Settings settings;
};

Scene rain(int count, int layers) {
    Scene scene;
    const int side = int(std::ceil(std::sqrt(double(count) / layers)));
    const float pitch = 0.13f, half = pitch * float(side) / 2 + 0.5f;
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const float jitter = 0.001f * float((i * 7919) % 11 - 5);
        scene.positions.insert(scene.positions.end(), {pitch * float(x - side / 2) + jitter, 0.06f + pitch * float(y), pitch * float(z - side / 2) - jitter});
    }
    CubeSystem::Settings& s = scene.settings;
    s.boxLow[0] = s.boxLow[2] = -half, s.boxHigh[0] = s.boxHigh[2] = half, s.boxHigh[1] = 0.2f + pitch * float(count / (side * side) + 2);
    return scene;
}

// Пирамида pyramid3d: каждый куб лежит на четырёх нижних, в основании side × side.
Scene pyramid(int side) {
    Scene scene;
    const float edge = 0.4f, reach = std::max(5.0f, edge * float(side) / 2 + 1);
    for (int level = 0; level < side; ++level)
        for (int i = 0; i < side - level; ++i)
            for (int k = 0; k < side - level; ++k) {
                const float middle = float(side - level - 1) / 2;
                scene.positions.insert(scene.positions.end(), {edge * (float(i) - middle), edge / 2 + edge * float(level), edge * (float(k) - middle)});
            }
    CubeSystem::Settings& s = scene.settings;
    s.halfExtent = edge / 2, s.boxLow[0] = s.boxLow[2] = -reach, s.boxHigh[0] = s.boxHigh[2] = reach, s.boxHigh[1] = edge * float(side) + 1;
    return scene;
}

// Регистры и локальная память на нить у главных ядер: от них зависит, сколько варпов прячут задержки памяти.
void printResources() {
    const kp::gpu::Device device(kKernelsFloatPtx);
    for (const char* name : {"cubeSolvePairs", "cubeManifolds", "cubePairWrite", "cubeClaim"}) {
        const kp::gpu::Function kernel = device.function(name);
        std::printf("  %-17s регистров %3d, локальной памяти %5d байт на нить\n", name, device.registers(kernel), device.localBytes(kernel));
    }
}

} // namespace

int main(int argc, char** argv) {
    const int count = argc > 1 ? std::atoi(argv[1]) : 100000, frames = argc > 2 ? std::atoi(argv[2]) : 300;
    const char* bench = std::getenv("BENCH");
    Scene scene = bench ? pyramid(std::atoi(bench)) : rain(count, argc > 4 ? std::atoi(argv[4]) : int(std::ceil(std::cbrt(double(count)))));
    CubeSystem::Settings& s = scene.settings;
    if (argc > 3) s.substeps = std::atoi(argv[3]);
    if (argc > 5) s.contactHertz = float(std::atof(argv[5]));
    const std::vector<float>& positions = scene.positions;
    try {
        CubeSystem cubes(positions, s);
        double total = 0, worst = 0, stages[4] = {};
        const bool staged = std::getenv("KP_STAGES") != nullptr;
        if (staged) printResources();
        auto last = std::chrono::steady_clock::now();
        const auto after = [&](CubeSystem::Stage stage) {
            cubes.finish();
            const auto now = std::chrono::steady_clock::now();
            stages[int(stage)] += std::chrono::duration<double, std::milli>(now - last).count(), last = now;
        };
        for (int frame = 1; frame <= frames; ++frame) {
            const auto start = std::chrono::steady_clock::now();
            last = start;
            cubes.step(1.0f / 60, staged ? std::function<void(CubeSystem::Stage)>(after) : nullptr), cubes.finish();
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
            total += ms, worst = std::max(worst, ms);
            if (frame % 60 != 0) continue;
            const CubeSystem::Report r = cubes.report();
            std::printf("%s кубов %zu, подшагов %d, кадр %d: %.2f мс, среднее %.2f мс (%.1f кадров/с), худший %.2f; перекрытие наибольшее %.2f мм, пар %d (с точками %d, цветов %d, без поиска %.0f %%)%s, "
                        "нечисел %d, средняя скорость %.3f м/с\n", bench ? "пирамида," : "дождь,", positions.size() / 3, s.substeps, frame, ms, total / frame, 1000 * frame / total, worst, 1000 * r.deepest,
                        r.pairs, r.touching, r.colors, 100.0 * r.reused / (60.0 * std::max(r.pairs, 1)), r.pairs > r.capacity ? " (БОЛЬШЕ ЁМКОСТИ)" : "", r.broken, r.meanSpeed);
            if (staged)
                std::printf("  стадии, мс на кадр: пары %.2f, точки %.2f, раскраска %.2f, решатель %.2f\n", stages[0] / frame, stages[1] / frame, stages[2] / frame,
                            stages[3] / frame);
        }
        return 0;
    } catch (const std::exception& error) {
        std::printf("отказ: %s\n", error.what());
        return 2;
    }
}
