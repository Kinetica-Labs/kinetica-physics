// Откуда энергия в шаге M: энергия раскачки (движение поперёк тяжести и вращение) и высоты подвижных тел (Дж) после каждой
// стадии каждого подшага, прибавки складываются по стадиям за окна. Стадия, у которой сумма прибавок растёт, — источник: в покое у толчка,
// расслабления и тёплого старта прибавка обязана быть ≤ 0 (импульсы касаний работу не совершают), «тяжесть» и «сдвиг»
// вместе — ошибка интегрирования, «конец кадра» — отскок, непрерывные столкновения и запись в тела.
//
//   study-stage-energy [ключ_сцены=chain] [секунды=6] [вариант=0] [окно_с=0.5]
//
// Подшаги идут общим проходом (SoftStep::islands = false): у островов стадии подшагов наблюдателю не видны.
// Ключи как у study-verdict-odds: KP_RELAX, KP_IMPACTS, KP_SUBSTEPS, KP_HERTZ, KP_PUSH, KP_RECYCLE (м), KP_ANCHOR (рад), KP_FRICTION (всем телам); KP_KICK=м/с — последнее тело толкнуто вбок.
#include "../../examples/scenes/StandardScenes.h"

#include <math/WorkerPool.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>

using namespace kp;

namespace {

// Стадии в порядке шага M; «конец кадра» — от последнего расслабления до записи в тела.
enum Part { Impacts, Gravity, Warm, Push, Motion, Relax, FrameEnd, Parts };
const char* const kPartNames[Parts] = {"удары", "тяжесть", "тёплый", "толчок", "сдвиг", "расслабл.", "конец"};

int partOf(StepStage stage) {
    switch (stage) {
    case StepStage::Contacts: return Impacts;
    case StepStage::Forces: return Gravity;
    case StepStage::WarmStart: return Warm;
    case StepStage::Normals: return Push;
    case StepStage::Motion: return Motion;
    case StepStage::Friction: return Relax;
    case StepStage::Memory: return FrameEnd;
    default: return -1;
    }
}

// Движение, высота и раскачка (движение поперёк тяжести и вращение — то, чего тяжесть сама не даёт), Дж.
struct Energy { double motion = 0, height = 0, swing = 0; };

// Энергия движения поперёк тяжести и вращения: m |v − (v·u) u|² / 2 + ωᵀ I ω / 2, u — вверх.
double swingOf(const World& world, double mass, Vector3 v, double rotation) {
    const Vector3 up = (-1 / world.gravity.length()) * world.gravity, across = v - up.dot(v) * up;
    return 0.5 * mass * double(across.dot(across)) + 0.5 * rotation;
}

// Энергия тела по состоянию решателя посреди кадра или по самому телу вне кадра.
Energy energyOf(const World& world, size_t i, const Body& body, const BoxStep& step) {
    const double mass = 1 / double(body.mass.inverseMass);
    BoxStep::LiveBody live;
    if (!step.live(i, live)) {
        const Vector3 v = body.mass.inverseMass * body.linearMomentum;
        const double motion = double(kineticEnergyOf(body)), rotation = 2 * motion - mass * double(v.dot(v));
        return {motion, -mass * double(world.gravity.dot(body.position)), swingOf(world, mass, v, rotation)};
    }
    const Quaternion orientation = live.turn * body.orientation;
    const Vector3 spin = orientation.rotateInverse(live.w), inverse = body.mass.inverseInertia;
    double rotation = 0;
    for (const auto& [omega, inv] : {std::pair{spin.x, inverse.x}, {spin.y, inverse.y}, {spin.z, inverse.z}})
        if (inv > 0) rotation += double(omega * omega / inv);
    return {0.5 * mass * double(live.v.dot(live.v)) + 0.5 * rotation, -mass * double(world.gravity.dot(body.position + live.shift)),
            swingOf(world, mass, live.v, rotation)};
}

struct StageEnergy : StepObserver {
    Energy last;
    bool started = false;
    std::array<double, Parts> swing{}, height{}; // прибавка раскачки и энергии высоты за окно, Дж

    void after(StepStage stage, const World& world) override {
        const int part = partOf(stage);
        if (part < 0) return;
        Energy total;
        for (size_t i = 0; i < world.bodies().size(); ++i)
            if (!world.bodies()[i].isStatic()) {
                const Energy body = energyOf(world, i, world.bodies()[i], boxStep(world));
                total.motion += body.motion, total.height += body.height, total.swing += body.swing;
            }
        if (started) swing[size_t(part)] += total.swing - last.swing, height[size_t(part)] += total.height - last.height;
        last = total, started = true;
    }
};

World nudged(World world, unsigned variant) {
    if (variant == 0) return world;
    std::mt19937 dice(variant);
    std::normal_distribution<double> kick(0, 1e-3 / std::sqrt(3.0));
    for (size_t i = 0; i < world.bodies().size(); ++i) {
        Body& body = world.body(BodyId(int(i)));
        if (!body.isStatic()) body.linearMomentum += (1 / body.mass.inverseMass) * Vector3{Real(kick(dice)), Real(kick(dice)), Real(kick(dice))};
    }
    return world;
}

void configure(World& world) {
    world.realtime = true, world.box3d = true, world.sleeping = false;
    world.soft.substeps = 8, world.soft.contactUpdates = 4, world.soft.islands = false;
    world.soft.contactHertz = Real(60), world.soft.jointHertz = Real(120);
    const auto knob = [](const char* name, auto& value) {
        if (const char* text = std::getenv(name)) value = decltype(value + 0)(std::atof(text));
    };
    knob("KP_SUBSTEPS", world.soft.substeps), knob("KP_HERTZ", world.soft.contactHertz), knob("KP_PUSH", world.soft.pushSpeed);
    knob("KP_RELAX", world.soft.relaxIterations), knob("KP_IMPACTS", world.soft.impactSweeps);
    knob("KP_RECYCLE", world.soft.recycleDistance), knob("KP_ANCHOR", world.soft.anchorTurn);
    if (const char* friction = std::getenv("KP_FRICTION"))
        for (size_t i = 0; i < world.bodies().size(); ++i) world.body(BodyId(int(i))).friction = Real(std::atof(friction));
}

} // namespace

int main(int argc, char** argv) {
    const char* key = argc > 1 ? argv[1] : "chain";
    const double seconds = argc > 2 ? std::atof(argv[2]) : 6, window = argc > 4 ? std::atof(argv[4]) : 0.5;
    const unsigned variant = argc > 3 ? unsigned(std::atoi(argv[3])) : 0;
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    for (const StandardScene& scene : standardScenes()) {
        if (std::strcmp(scene.key, key) != 0) continue;
        World world = nudged(scene.build(), variant);
        if (const char* kick = std::getenv("KP_KICK")) { // последнее тело толкнуто вбок, м/с
            Body& last = world.body(BodyId(int(world.bodies().size()) - 1));
            last.linearMomentum = (1 / last.mass.inverseMass) * Vector3{Real(std::atof(kick)), 0, 0};
        }
        configure(world);
        StageEnergy probe;
        world.observer = &probe;
        std::printf("%s, M, вариант %u: прибавка энергии по стадиям за окно, Дж: раскачки / высоты\n", key, variant);
        std::printf("%6s", "с");
        for (const char* name : kPartNames) std::printf(" %17s", name);
        std::printf(" %9s %9s %9s\n", "раскачка", "движение", "всего");
        const int frames = int(seconds * 60 + 0.5), perWindow = std::max(1, int(window * 60 + 0.5));
        for (int frame = 1; frame <= frames; ++frame) {
            world.step(Real(1) / 60);
            if (frame % perWindow) continue;
            std::printf("%6.2f", frame / 60.0);
            for (int part = 0; part < Parts; ++part) std::printf(" %+8.3f/%+8.3f", probe.swing[size_t(part)], probe.height[size_t(part)]);
            std::printf(" %9.4f %9.4f %9.3f\n", probe.last.swing, probe.last.motion, probe.last.motion + probe.last.height);
            probe.swing = {}, probe.height = {};
        }
        const World start = scene.build();
        for (size_t i = 0; i < world.bodies().size(); ++i) {
            if (world.bodies()[i].isStatic()) continue;
            const Vector3 d = world.bodies()[i].position - start.bodies()[i].position;
            std::printf("тело %zu: сдвиг (%+.1f, %+.1f, %+.1f) мм\n", i, 1000 * double(d.x), 1000 * double(d.y), 1000 * double(d.z));
        }
        return 0;
    }
    std::printf("нет сцены %s\n", key);
    return 1;
}
