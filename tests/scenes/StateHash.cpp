// Отпечаток состояния: хеш положений, ориентаций и импульсов всех тел через секунду стандартных сцен и сцен с точным
// решением. Перестановка кода, которая не должна менять физику, обязана оставить каждый отпечаток прежним бит в бит.
//
//   state-hash exact|realtime [эталон]   — печатает отпечатки; с эталоном — ошибка, если они другие

#include "WorldHash.hpp"
#include "scenes/ExactScenes.hpp"
#include "scenes/StandardScenes.hpp"
#include "scenes/StepChoice.hpp"
#include "threads/WorkerPool.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>

using namespace kp;

namespace {

constexpr int kFrames = 60; // секунда каждой сцены

// control — управление сценой по времени (захват); maxSegments — предел отрезков точного шага.
std::uint64_t after(World (*build)(), void (*control)(World&, double), StepMethod method, int maxSegments = 0) {
    World world = build();
    world.method = method;
    if (method == StepMethod::Realtime) world.settings.substeps = 32, world.settings.jointHertz = 480;
    world.maxSegments = maxSegments;
    for (int frame = 0; frame < kFrames; ++frame) {
        if (control) control(world, frame / 60.0);
        world.step(Real(1) / 60);
    }
    return hashOf(world);
}

// step выровнен пробелами заранее: %-8s считал бы байты, а у кириллицы их по два на букву.
std::string line(const char* key, const char* step, std::uint64_t value) {
    char text[64];
    std::snprintf(text, sizeof text, "%-9s %s%016llx\n", key, step, static_cast<unsigned long long>(value));
    std::fputs(text, stdout);
    return text;
}

std::string realtimeHashes() {
    std::string all;
    for (const StandardScene& scene : standardScenes())
        all += line(scene.key, "основной ", after(scene.build, scene.control, StepMethod::Realtime));
    return all;
}

std::string exactHashes() {
    std::string all;
    for (const StandardScene& scene : standardScenes()) {
        if (std::strcmp(scene.key, "wall") == 0) continue; // стена точным шагом считается минутами
        all += line(scene.key, "точный   ", after(scene.build, scene.control, StepMethod::Exact));
    }
    for (const ExactScene& scene : exactScenes()) {
        if (std::strcmp(scene.key, "chain100") == 0) continue; // цепь 100:1 точным шагом не досчитывается
        all += line(scene.key, "точный   ", after(scene.build, nullptr, StepMethod::Exact, 64));
    }
    return all;
}

} // namespace

int main(int argc, char** argv) {
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    const StepMethod method = stepMethodOf(argc > 1 ? argv[1] : "exact");
    const std::string hashes = method == StepMethod::Exact ? exactHashes() : realtimeHashes();
    if (argc < 3) return 0;
    std::ifstream file(argv[2], std::ios::binary);
    const std::string reference{std::istreambuf_iterator<char>(file), {}};
    const bool isSame = hashes == reference;
    std::puts(isSame ? "совпало с эталоном до бита" : "ОТКАЗ: состояние отличается от эталона");
    return isSame ? 0 : 1;
}
