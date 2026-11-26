// gpu-cubes — массовый режим M2: весь кадр на карте во float (CubeSystem). Каждые 60 кадров печатает мс на кадр, кадров в
// секунду, наибольшее перекрытие, число пар, нечисла и среднюю скорость кубов. Сцены:
//   по умолчанию — N кубов с ребром 10 см падают решёткой в ящик и ложатся кучей;
//   BENCH=сторона — трёхмерная пирамида кубов с ребром 40 см, как у сравнения с Box3D (validation/engines/common.h);
//   KP_SCENE=column — одна колонна из N кубов дождя на полу: падает ли она без соседей.
// KP_JITTER_MM — размах начального сдвига кубов дождя и колонны вбок (по умолчанию 5 мм). KP_SERIES=1 — строка JSON на
// каждом отчёте (ряд по времени), KP_REPORT_EVERY — отчёт раз в столько кадров (по умолчанию 60).
// KP_STAGES=1 — ещё время стадий кадра (с ожиданием карты после каждой: кадр от этого дольше).
// Абляции — что выключить у полной сборки: KP_NO_CARRY=1 (тёплый старт между кадрами), KP_NO_WARM=1 (тёплый старт на
// подшагах), KP_NO_RELAX=1 (расслабление), KP_RECYCLE_MM (0 — площадка всегда ищется), KP_SPECULATIVE_MM (запас точек).
// KP_PAIRS_PER_BODY — ёмкость списка пар на тело (память карты: у миллиона кубов в покое пар около одной на куб).
// KP_ISLANDS — пар в малом острове, решаемом в общей памяти (по умолчанию 32; 0 — весь решатель проходами по карте);
// KP_ISLAND_COLORS=0 — острова по цветам общей раскраски (ответ бит в бит с проходами по карте).
// KP_DESCENT=1 — AVBD в малых островах (H134), KP_DESCENT_ITERATIONS (4), KP_LOAD_SLACK (м; по умолчанию выключена).
// KP_HASH=1 — в конце хэш состояния всех тел (FNV-1a по байтам позы и скоростей): одинаков ли ответ бит в бит.
// В конце — строка JSON со всеми числами; KP_LABEL — её подпись. У пирамиды ещё наибольший уход куба от начальной позиции.
// Аргументы: число кубов [кадров [подшагов [слоёв решётки [частота контакта, Гц]]]]; без числа слоёв решётка — куб.

#include "CubeSystem.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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

// Сдвиг куба i вбок, м: от −jitter до jitter, повторяемо.
float jitterOf(int i) {
    const char* mm = std::getenv("KP_JITTER_MM");
    return (mm ? float(std::atof(mm)) : 5.0f) / 5000 * float((i * 7919) % 11 - 5);
}

// Дождь: кубы с ребром 10 см решёткой падают в ящик — пол и четыре стенки толщиной 0,5 м.
Scene rain(int count, int layers) {
    Scene scene;
    const int side = int(std::ceil(std::sqrt(double(count) / layers)));
    const float pitch = 0.13f, half = pitch * float(side) / 2 + 0.5f, height = 0.2f + pitch * float(count / (side * side) + 2), wall = 0.25f;
    for (int i = 0; i < count; ++i) {
        const int x = i % side, z = i / side % side, y = i / (side * side);
        const float jitter = jitterOf(i);
        scene.boxes.push_back(boxOf(0.05f, 0.05f, 0.05f, pitch * float(x - side / 2) + jitter, 0.06f + pitch * float(y), pitch * float(z - side / 2) - jitter, 1000));
    }
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(half + 2 * wall, wall, half + 2 * wall, 0, -wall, 0, 0));
    for (const float sign : {-1.0f, 1.0f})
        scene.boxes.push_back(boxOf(wall, height / 2, half, sign * (half + wall), height / 2, 0, 0)), scene.boxes.push_back(boxOf(half, height / 2, wall, 0, height / 2, sign * (half + wall), 0));
    return scene;
}

// Колонна дождя без соседей: count кубов с ребром 10 см через 3 см друг над другом, со сдвигами вбок, как у дождя.
Scene column(int count) {
    Scene scene;
    for (int i = 0; i < count; ++i) scene.boxes.push_back(boxOf(0.05f, 0.05f, 0.05f, jitterOf(i), 0.06f + 0.13f * float(i), -jitterOf(i), 1000));
    scene.cubes = scene.boxes.size();
    scene.boxes.push_back(boxOf(2, 0.25f, 2, 0, -0.25f, 0, 0));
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
    if (const char* pairs = std::getenv("KP_PAIRS_PER_BODY")) s.pairsPerBody = std::atoi(pairs);
    if (const char* islands = std::getenv("KP_ISLANDS")) s.islandPairs = std::atoi(islands);
    if (const char* colors = std::getenv("KP_ISLAND_COLORS")) s.islandColors = std::atoi(colors) != 0;
    s.descent = std::getenv("KP_DESCENT") && std::atoi(std::getenv("KP_DESCENT")) != 0;
    if (const char* n = std::getenv("KP_DESCENT_ITERATIONS")) s.descentIterations = std::atoi(n);
    if (const char* slack = std::getenv("KP_LOAD_SLACK")) s.descentLoadSlack = float(std::atof(slack));
}

// Уход подвижных брусков вбок от начальной позиции, как у табло сравнения (common.h): наибольший, м, и сколько брусков ушло
// больше чем на половину ребра — упали.
struct Drift {
    double most = 0;
    int fallen = 0;
};

Drift driftOf(const std::vector<CubeSystem::Box>& boxes, const std::vector<CubeSystem::State>& now) {
    Drift drift;
    for (size_t k = 0; k < boxes.size(); ++k) {
        if (boxes[k].density == 0) continue;
        const double away = std::hypot(now[k].position[0] - boxes[k].position[0], now[k].position[2] - boxes[k].position[2]);
        drift.most = std::max(drift.most, away), drift.fallen += away > boxes[k].half[0];
    }
    return drift;
}

struct Run {
    double total = 0, worst = 0, stages[4] = {};
    Drift drift;
    int every = 60; // кадров между отчётами
    CubeSystem::Report last{};
};

void printLine(const char* scene, size_t cubes, int substeps, int frame, double ms, const Run& run, bool staged) {
    const CubeSystem::Report& r = run.last;
    std::printf("%s кубов %zu, подшагов %d, кадр %d: %.2f мс, среднее %.2f мс (%.1f кадров/с), худший %.2f; перекрытие наибольшее %.2f мм (точек глубже 5 мм — %.0f за кадр), пар %d (с "
                "точками %d, цветов %d, без поиска %.0f %%)%s, нечисел %d, средняя скорость %.3f м/с, уход наибольший %.2f мм\n", scene, cubes, substeps,
                frame, ms, run.total / frame, 1000 * frame / run.total, run.worst, 1000 * r.deepest, double(r.deepPoints) / run.every, r.pairs, r.touching, r.colors,
                100.0 * r.reused / (double(run.every) * std::max(r.pairs, 1)), r.pairs > r.capacity ? " (БОЛЬШЕ ЁМКОСТИ)" : "", r.broken, r.meanSpeed, 1000 * run.drift.most);
    if (staged)
        std::printf("  стадии, мс на кадр: пары %.2f, точки %.2f, раскраска %.2f, решатель %.2f\n", run.stages[0] / frame, run.stages[1] / frame,
                    run.stages[2] / frame, run.stages[3] / frame);
}

// Строка JSON со всеми числами отчёта; frame — кадр отчёта (ряд по времени), стадии — средние с начала.
void printJson(const char* scene, size_t cubes, const CubeSystem::Settings& s, int frame, const Run& run) {
    const char* label = std::getenv("KP_LABEL");
    const CubeSystem::Report& r = run.last;
    std::printf("{\"scene\":\"%s\",\"cubes\":%zu,\"label\":\"%s\",\"substeps\":%d,\"hertz\":%g,\"frame\":%d,\"frame_ms\":%.3f,\"stages_ms\":[%.3f,%.3f,%.3f,%.3f],"
                "\"overlap_mm\":%.3f,\"deep_points\":%.1f,\"speed\":%.4f,\"drift_mm\":%.3f,\"fallen\":%d,\"pairs\":%d,\"touching\":%d,\"reused\":%.3f,"
                "\"colors\":%d,\"broken\":%d,\"capacity\":%d,\"overflow_frames\":%d,\"peak_pairs\":%d}\n", scene, cubes, label ? label : "", s.substeps,
                s.contactHertz, frame, run.total / frame, run.stages[0] / frame, run.stages[1] / frame, run.stages[2] / frame, run.stages[3] / frame,
                1000 * r.deepest, double(r.deepPoints) / run.every, r.meanSpeed, 1000 * run.drift.most, run.drift.fallen, r.pairs, r.touching,
                r.reused / (double(run.every) * std::max(r.pairs, 1)), r.colors, r.broken, r.capacity, r.overflowFrames, r.peakPairs);
}

// Сколько пар в цветах раскраски: наименьший, средний по счёту и наибольший цвет; столько нитей получает запуск решателя.
void printColors(const CubeSystem::Report& r, int substeps) {
    std::vector<int> sizes = r.colorSizes;
    std::sort(sizes.begin(), sizes.end());
    if (sizes.empty()) return;
    std::printf("  цвета: %zu, пар в цвете — наименьшее %d, медиана %d, наибольшее %d; запусков решателя за кадр %d\n", sizes.size(), sizes.front(),
                sizes[sizes.size() / 2], sizes.back(), int(sizes.size()) * 3 * substeps);
    std::vector<int> islands = r.islandPairs;
    std::sort(islands.begin(), islands.end());
    if (islands.empty()) return;
    long long all = 0, upTo[4] = {}; // пар в островах до 32, 256, 4 096 пар и всех
    const int limits[4] = {32, 256, 4096, 1 << 30};
    for (int n : islands)
        for (int k = 0; k < 4; ++k) upTo[k] += n <= limits[k] ? n : 0;
    all = upTo[3];
    std::printf("  острова: %zu, пар в острове — медиана %d, наибольшее %d; доля пар в островах до 32 пар %.3f, до 256 %.3f, до 4096 %.3f\n",
                islands.size(), islands[islands.size() / 2], islands.back(), double(upTo[0]) / all, double(upTo[1]) / all, double(upTo[2]) / all);
}

// FNV-1a по байтам состояния всех тел.
unsigned long long stateHash(const std::vector<CubeSystem::State>& states) {
    unsigned long long hash = 1469598103934665603ull;
    const auto* bytes = reinterpret_cast<const unsigned char*>(states.data());
    for (size_t k = 0; k < states.size() * sizeof(CubeSystem::State); ++k) hash = (hash ^ bytes[k]) * 1099511628211ull;
    return hash;
}

int simulate(const Scene& scene, const char* name, int frames) {
    CubeSystem cubes(scene.boxes, scene.settings);
    Run run;
    const bool staged = std::getenv("KP_STAGES") != nullptr, series = std::getenv("KP_SERIES") != nullptr;
    if (const char* every = std::getenv("KP_REPORT_EVERY")) run.every = std::max(1, std::atoi(every));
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
        if (frame % run.every != 0) continue;
        run.last = cubes.report(), run.drift = driftOf(scene.boxes, cubes.states());
        if (series) printJson(name, scene.cubes, scene.settings, frame, run);
        else printLine(name, scene.cubes, scene.settings.substeps, frame, ms, run, staged);
        if (staged) printColors(run.last, scene.settings.substeps);
    }
    if (!series) printJson(name, scene.cubes, scene.settings, frames, run);
    if (std::getenv("KP_HASH")) std::printf("хэш состояния: %016llx (малых островов %d)\n", stateHash(cubes.states()), run.last.smallIslands);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const int count = argc > 1 ? std::atoi(argv[1]) : 100000, frames = argc > 2 ? std::atoi(argv[2]) : 300;
    const char* bench = std::getenv("BENCH");
    const char* kind = std::getenv("KP_SCENE");
    const bool single = kind && std::strcmp(kind, "column") == 0;
    Scene scene = bench ? pyramid(std::atoi(bench)) : single ? column(count) : rain(count, argc > 4 ? std::atoi(argv[4]) : int(std::ceil(std::cbrt(double(count)))));
    const char* name = bench ? "pyramid" : single ? "column" : "rain";
    CubeSystem::Settings& s = scene.settings;
    if (argc > 3) s.substeps = std::atoi(argv[3]);
    if (argc > 5) s.contactHertz = float(std::atof(argv[5]));
    applyKeys(s);
    try {
        return simulate(scene, name, frames);
    } catch (const std::exception& error) {
        std::printf("отказ: %s\n", error.what());
        return 2;
    }
}
