// Вёдра «ведро в ведре в ведре» тянут мышью: вверх, вбок за край и вниз. Ведро, вошедшее в соседнее глубже половины стенки
// после того, как его отпустили, застряло. 54 движения: два ведра, три выноса за край, девять глубин.

#include "scenes/StandardScenes.hpp"
#include "world/StepObserver.hpp"
#include "world/WorldJoints.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace kp;

namespace {

constexpr Real kFrame = Real(1) / 60; // с
constexpr double kHalfWall = 0.005;   // половина толщины стенки ведра, м
constexpr double kMouseFrequency = 8; // собственная частота тела на привязи мыши, Гц, — как в окне
constexpr double kPi = 3.14159265358979323846;

struct Drag {
    int held;     // номер ведра
    double aside; // вынос за край, м
    double down;  // затем вниз, м

    // Смещение курсора к концу кадра, м: по полсекунды на подъём, вынос и спуск.
    Vector3 cursor(int frame) const {
        const double time = (frame + 1) / 30.0;
        const double lifted = 0.3 * std::min(1.0, time);
        const double moved = aside * std::clamp(time - 1, 0.0, 1.0);
        const double lowered = down * std::clamp(time - 2, 0.0, 1.0);
        return {Real(moved), Real(lifted - lowered), 0};
    }
};

// Наибольшая глубина входа соседних вёдер друг в друга, м.
double depthBetweenBuckets(const World& world) {
    double depth = 0;
    for (const ContactPair& pair : StepObserver::contactPairs(world)) {
        if (std::min(pair.a, pair.b) < 1 || std::abs(pair.a - pair.b) != 1) continue;
        for (int i = 0; i < pair.manifold.count; ++i)
            depth = std::max(depth, -double(pair.manifold.points[size_t(i)].separation));
    }
    return depth;
}

void run(World& world, int frames) {
    for (int frame = 0; frame < frames; ++frame) world.step(kFrame);
}

double depthAfter(const Drag& drag, World world) {
    world.method = StepMethod::Realtime;
    world.sleeping = false;
    world.settings.substeps = 8;
    world.settings.jointHertz = Real(120);
    run(world, 120);

    int hand = 0;
    while (!world.bodies()[size_t(hand)].hasInfiniteMass()) ++hand;
    const Body& bucket = world.bodies()[size_t(drag.held)];
    const Vector3 grip = bucket.position;
    const double mass = 1 / double(bucket.mass.inverseMass);
    const double omega = 2 * kPi * kMouseFrequency;
    TetherJoint& tether = addTether(world, BodyId(hand), grip, BodyId(drag.held), grip, Real(mass * omega * omega),
                                    Real(2 * mass * omega));
    for (int frame = 0; frame < 150; ++frame) {
        tether.anchorA = world.body(BodyId(hand)).pose().localPoint(grip + drag.cursor(frame));
        run(world, 1);
    }
    tether.stiffness = 0;
    tether.damping = 0;
    run(world, 120);
    return depthBetweenBuckets(world);
}

const StandardScene& buckets() {
    for (const StandardScene& scene : standardScenes())
        if (std::strcmp(scene.key, "buckets") == 0) return scene;
    std::abort();
}

} // namespace

int main() {
    int stuck = 0;
    for (const int held : {2, 3})
        for (const double aside : {0.10, 0.15, 0.20})
            for (int step = 0; step < 9; ++step) {
                const Drag drag{held, aside, 0.4 + 0.2 * step};
                const double depth = depthAfter(drag, buckets().build());
                if (depth <= kHalfWall) continue;
                ++stuck;
                std::printf("застряло ведро %d: вбок %.2f м, вниз %.1f м, вошло на %.1f мм\n", held, aside, drag.down,
                            1e3 * depth);
            }
    std::printf("застряли %d из 54\n", stuck);
    return stuck == 0 ? 0 : 1;
}
