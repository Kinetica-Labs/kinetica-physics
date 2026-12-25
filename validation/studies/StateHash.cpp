// Отпечаток состояния: хеш положений, ориентаций и импульсов всех тел после заданного числа
// кадров стандартных сцен и сцен с точным решением (сочленения), точным или
// основным шагом. Перестановка кода, которая не должна менять физику, обязана оставить
// каждый отпечаток прежним бит в бит.
//
//   study-state-hash [кадров на сцену, по умолчанию 60] [exact|realtime]
// Эталоны: exact (без слова он же) — state-hash.txt, realtime — state-hash-realtime.txt.

#include "../../examples/scenes/StepChoice.h"
#include <math/WorkerPool.h>
#include "../../examples/scenes/ExactScenes.h"
#include "../../examples/scenes/StandardScenes.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace kp;

namespace {

// FNV-1a по байтам чисел.
struct Hash {
    std::uint64_t value = 1469598103934665603ull;
    void add(Real x) {
        unsigned char bytes[sizeof(Real)];
        std::memcpy(bytes, &x, sizeof(Real));
        for (unsigned char byte : bytes) value = (value ^ byte) * 1099511628211ull;
    }
    void add(Vector3 v) { add(v.x), add(v.y), add(v.z); }
};

// control — управление сценой по времени (захват); maxSegments — предел отрезков точного шага.
std::uint64_t after(World (*build)(), void (*control)(World&, double), int frames, StepMethod method, int maxSegments = 0) {
    World world = build();
    world.method = method;
    if (method == StepMethod::Realtime) world.settings.substeps = 32, world.settings.jointHertz = 480;
    world.maxSegments = maxSegments;
    for (int frame = 0; frame < frames; ++frame) {
        if (control) control(world, frame / 60.0);
        world.step(Real(1) / 60);
    }
    Hash hash;
    for (const Body& body : world.bodies()) {
        hash.add(body.position), hash.add(body.linearMomentum), hash.add(body.angularMomentum);
        hash.add(body.orientation.w), hash.add(body.orientation.x), hash.add(body.orientation.y), hash.add(body.orientation.z);
    }
    return hash.value;
}

// step выровнен пробелами заранее: %-8s считал бы байты, а у кириллицы их по два на букву.
void print(const char* key, const char* step, std::uint64_t value) {
    std::printf("%-9s %s%016llx\n", key, step, static_cast<unsigned long long>(value));
    std::fflush(stdout);
}

} // namespace

int main(int argc, char** argv) {
    if (const char* threads = std::getenv("KP_THREADS")) kp::WorkerPool::shared().resize(std::atoi(threads)); // число потоков пула
    const int frames = argc > 1 ? std::atoi(argv[1]) : 60;
    const StepMethod only = argc > 2 ? stepMethodOf(argv[2]) : StepMethod::Exact;
    if (only == StepMethod::Realtime) {
        for (const StandardScene& scene : standardScenes())
            print(scene.key, "основной ", after(scene.build, scene.control, frames, StepMethod::Realtime));
        return 0;
    }
    for (const StandardScene& scene : standardScenes()) {
        if (std::strcmp(scene.key, "wall") == 0) continue; // стена точным шагом считается минутами
        print(scene.key, "точный   ", after(scene.build, scene.control, frames, StepMethod::Exact));
    }
    // Сочленения точного шага (подбор SHAKE) есть только в сценах с точным решением. Предел в 64
    // отрезка — как у прибора study-exact-scenes; цепь 100:1 точным шагом не досчитывается.
    for (const ExactScene& scene : exactScenes()) {
        if (std::strcmp(scene.key, "chain100") == 0) continue;
        print(scene.key, "точный   ", after(scene.build, nullptr, frames, StepMethod::Exact, 64));
    }
}
