// gpu-cubes — массовый режим M2: весь кадр на карте во float (CubeSystem). Каждые 60 кадров печатает мс на кадр, кадров в
// секунду, наибольшее перекрытие, число пар, нечисла и среднюю скорость кубов. Сцены:
//   по умолчанию — N кубов с ребром 10 см падают решёткой в ящик и ложатся кучей;
//   BENCH=сторона — трёхмерная пирамида кубов с ребром 40 см, как у сравнения с Box3D (validation/engines/common.h).
// KP_STAGES=1 — ещё время стадий кадра (с ожиданием карты после каждой: кадр от этого дольше).
// Абляции — что выключить у полной сборки: KP_NO_CARRY=1 (тёплый старт между кадрами), KP_NO_WARM=1 (тёплый старт на
// подшагах), KP_NO_RELAX=1 (расслабление), KP_RECYCLE_MM (0 — площадка всегда ищется), KP_SPECULATIVE_MM (запас точек).
// В конце — строка JSON со всеми числами; KP_LABEL — её подпись. У пирамиды ещё наибольший уход куба от начальной позиции.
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
    std::vector<CubeSystem::Box> boxes;
    CubeSystem::Settings settings;
    size_t cubes = 0;
};

CubeSystem::Box boxOf(float hx, float hy, float hz, float x, float y, float z, float density) {
    CubeSystem::Box box;
    box.half[0] = hx, box.half[1] = hy, box.half[2] = hz, box.position[0] = x, box.position[1] = y, box.position[2] = z, box.density = density;
    return box;
}

// Дождь: кубы с ребром 10 см решёткой падают в ящик — пол и четыре стенки толщиной 0,5 м.
Scene rain(int count, int layers) {
    Scene scene;
    const int side = int(std::ceil(std::sqrt(double(count) / layers)));
    const float pitch = 0.13f, half = pitch * float(side) / 2 + 0.5f, height = 0.2f + pitch * float(count / (side * side) + 2), wall = 0.25f;
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const float jitter = 0.001f * float((i * 7919) % 11 - 5);
        scene.boxes.push_back(boxOf(0.05f, 0.05f, 0.05f, pitch * float(x - side / 2) + jitter, 0.06f + pitch * float(y), pitch * float(z - side / 2) - jitter, 1000));
    }
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(half + 2 * wall, wall, half + 2 * wall, 0, -wall, 0, 0));
    for (const float sign : {-1.0f, 1.0f})
        scene.boxes.push_back(boxOf(wall, height / 2, half, sign * (half + wall), height / 2, 0, 0)), scene.boxes.push_back(boxOf(half, height / 2, wall, 0, height / 2, sign * (half + wall), 0));
    return scene;
}

// Пирамида pyramid3d сравнения с Box3D (validation/engines/common.h): кубы с ребром 40 см, каждый лежит на четырёх нижних,
// трение 0,5 — как у Box3D в сравнении.
Scene pyramid(int side) {
    Scene scene;
    const float edge = 0.4f, reach = std::max(5.0f, edge * float(side) / 2 + 1);
    for (int level = 0; level < side; ++level)
        for (int i = 0; i < side - level; ++i)
            for (int k = 0; k < side - level; ++k) {
                const float middle = float(side - level - 1) / 2;
                scene.boxes.push_back(boxOf(edge / 2, edge / 2, edge / 2, edge * (float(i) - middle), edge / 2 + edge * float(level), edge * (float(k) - middle), 1000));
            }
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(reach, 0.5f, reach, 0, -0.5f, 0, 0));
    for (CubeSystem::Box& box : scene.boxes) box.friction = 0.5f;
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

// Ключи абляций из окружения.
void applyKeys(CubeSystem::Settings& s) {
    s.carryImpulses = !std::getenv("KP_NO_CARRY"), s.warmStart = !std::getenv("KP_NO_WARM"), s.relax = !std::getenv("KP_NO_RELAX");
    if (const char* mm = std::getenv("KP_RECYCLE_MM")) s.recycleDistance = float(std::atof(mm)) / 1000;
    if (const char* mm = std::getenv("KP_SPECULATIVE_MM")) s.speculative = float(std::atof(mm)) / 1000;
}

// Наибольший уход подвижного бруска от начальной позиции, м.
double driftOf(const std::vector<CubeSystem::Box>& boxes, const std::vector<CubeSystem::State>& now) {
    double most = 0;
    for (size_t k = 0; k < boxes.size(); ++k) {
        if (boxes[k].density == 0) continue;
        const double x = now[k].position[0] - boxes[k].position[0], y = now[k].position[1] - boxes[k].position[1], z = now[k].position[2] - boxes[k].position[2];
        most = std::max(most, std::sqrt(x * x + y * y + z * z));
    }
    return most;
}

struct Run {
    double total = 0, worst = 0, stages[4] = {}, drift = 0;
    CubeSystem::Report last{};
};

void printLine(const char* scene, size_t cubes, int substeps, int frame, double ms, const Run& run, bool staged) {
    const CubeSystem::Report& r = run.last;
    std::printf("%s кубов %zu, подшагов %d, кадр %d: %.2f мс, среднее %.2f мс (%.1f кадров/с), худший %.2f; перекрытие наибольшее %.2f мм, пар %d (с "
                "точками %d, цветов %d, без поиска %.0f %%)%s, нечисел %d, средняя скорость %.3f м/с, уход наибольший %.2f мм\n", scene, cubes, substeps,
                frame, ms, run.total / frame, 1000 * frame / run.total, run.worst, 1000 * r.deepest, r.pairs, r.touching, r.colors,
                100.0 * r.reused / (60.0 * std::max(r.pairs, 1)), r.pairs > r.capacity ? " (БОЛЬШЕ ЁМКОСТИ)" : "", r.broken, r.meanSpeed, 1000 * run.drift);
    if (staged)
        std::printf("  стадии, мс на кадр: пары %.2f, точки %.2f, раскраска %.2f, решатель %.2f\n", run.stages[0] / frame, run.stages[1] / frame,
                    run.stages[2] / frame, run.stages[3] / frame);
}

void printJson(const char* scene, size_t cubes, const CubeSystem::Settings& s, int frames, const Run& run) {
    const char* label = std::getenv("KP_LABEL");
    const CubeSystem::Report& r = run.last;
    std::printf("{\"scene\":\"%s\",\"cubes\":%zu,\"label\":\"%s\",\"substeps\":%d,\"hertz\":%g,\"frames\":%d,\"frame_ms\":%.3f,\"stages_ms\":[%.3f,%.3f,%.3f,%.3f],"
                "\"overlap_mm\":%.3f,\"speed\":%.4f,\"drift_mm\":%.3f,\"reused\":%.3f,\"colors\":%d,\"broken\":%d}\n", scene, cubes, label ? label : "",
                s.substeps, s.contactHertz, frames, run.total / frames, run.stages[0] / frames, run.stages[1] / frames, run.stages[2] / frames,
                run.stages[3] / frames, 1000 * r.deepest, r.meanSpeed, 1000 * run.drift, r.reused / (60.0 * std::max(r.pairs, 1)), r.colors, r.broken);
}

int simulate(const Scene& scene, int frames, bool bench) {
    CubeSystem cubes(scene.boxes, scene.settings);
    Run run;
    const bool staged = std::getenv("KP_STAGES") != nullptr;
    if (staged) printResources();
    auto last = std::chrono::steady_clock::now();
    const auto after = [&](CubeSystem::Stage stage) {
        cubes.finish();
        const auto now = std::chrono::steady_clock::now();
        run.stages[int(stage)] += std::chrono::duration<double, std::milli>(now - last).count(), last = now;
    };
    for (int frame = 1; frame <= frames; ++frame) {
        const auto start = std::chrono::steady_clock::now();
        last = start;
        cubes.step(1.0f / 60, staged ? std::function<void(CubeSystem::Stage)>(after) : nullptr), cubes.finish();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        run.total += ms, run.worst = std::max(run.worst, ms);
        if (frame % 60 != 0) continue;
        run.last = cubes.report();
        if (bench) run.drift = driftOf(scene.boxes, cubes.states());
        printLine(bench ? "пирамида," : "дождь,", scene.cubes, scene.settings.substeps, frame, ms, run, staged);
    }
    printJson(bench ? "pyramid" : "rain", scene.cubes, scene.settings, frames, run);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const int count = argc > 1 ? std::atoi(argv[1]) : 100000, frames = argc > 2 ? std::atoi(argv[2]) : 300;
    const char* bench = std::getenv("BENCH");
    Scene scene = bench ? pyramid(std::atoi(bench)) : rain(count, argc > 4 ? std::atoi(argv[4]) : int(std::ceil(std::cbrt(double(count)))));
    CubeSystem::Settings& s = scene.settings;
    if (argc > 3) s.substeps = std::atoi(argv[3]);
    if (argc > 5) s.contactHertz = float(std::atof(argv[5]));
    applyKeys(s);
    try {
        return simulate(scene, frames, bench != nullptr);
    } catch (const std::exception& error) {
        std::printf("отказ: %s\n", error.what());
        return 2;
    }
}
