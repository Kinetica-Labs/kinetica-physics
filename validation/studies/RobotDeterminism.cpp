// Детерминизм робота с обратной связью: тележка держит маятник по датчику угла, рука на двух шарнирах следует за целью и
// задевает кубики. Регулятор работает между вызовами шага, как в редакторе (RobotWorld::step: восемь вызовов step(h/8) с
// одним подшагом) или раз за кадр (step(1/60), восемь подшагов). Ответ — хэш поз и импульсов после 240 кадров для M, K и
// точного шага; ещё копия мира посреди прогона: идёт ли она дальше бит в бит как оригинал (всё ли состояние в мире, как у
// MuJoCo mj_getState). Каждый режим считается одним потоком и двенадцатью; код выхода 1 — ответ зависит от числа потоков
// или копия разошлась (ctest robot-determinism). KP_STEP_MEMORY=check и второй компилятор сверяются снаружи по печати.
//
//   study-robot-determinism [кадров, по умолчанию 240]

#include <math/WorkerPool.h>
#include <world/World.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace kp;

namespace {

constexpr Real kFrame = Real(1) / 60;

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

std::uint64_t hashOf(const World& world) {
    Hash hash;
    for (const Body& body : world.bodies()) {
        hash.add(body.position), hash.add(body.linearMomentum), hash.add(body.angularMomentum);
        hash.add(body.orientation.w), hash.add(body.orientation.x), hash.add(body.orientation.y), hash.add(body.orientation.z);
    }
    return hash.value;
}

// Сочленения по порядку: 0 — ползун тележки, 1 — шарнир маятника, 2 и 3 — шарниры руки.
World robots() {
    World world;
    world.addBody(Body::box({10, 0.5, 10}, 0, {0, -0.5, 0}));
    const BodyId rail = world.addBody(Body::box({0.05, 0.05, 0.05}, 0, {0, 1.5, -1}));
    const BodyId cart = world.addBody(Body::box({0.2, 0.05, 0.1}, 500, {0, 0.15, 0}));
    SliderJoint& slide = addSlider(world, rail, cart, {0, 0.15, 0}, {1, 0, 0});
    slide.holdSpeed = true, slide.driveStrength = 300;
    const Quaternion tilt = Quaternion::fromRotationVector({0, 0, Real(0.05)});
    Body pole = Body::box({0.02, 0.4, 0.02}, 500, Vector3{0, 0.2, 0} + tilt.rotate({0, 0.4, 0}));
    pole.orientation = tilt;
    const BodyId poleId = world.addBody(pole);
    addHinge(world, cart, poleId, {0, 0.2, 0}, {0, 0, 1});
    const BodyId base = world.addBody(Body::box({0.05, 0.05, 0.05}, 0, {1.5, 0.5, 0}));
    const BodyId upper = world.addBody(Body::box({0.25, 0.03, 0.03}, 500, {1.75, 0.5, 0}));
    const BodyId lower = world.addBody(Body::box({0.2, 0.025, 0.025}, 500, {2.2, 0.5, 0}));
    for (HingeJoint* joint : {&addHinge(world, base, upper, {1.5, 0.5, 0}, {0, 0, 1}), &addHinge(world, upper, lower, {2.0, 0.5, 0}, {0, 0, 1})})
        joint->holdSpeed = true, joint->driveStrength = 60;
    for (int i = 0; i < 6; ++i) world.addBody(Body::box({0.05, 0.05, 0.05}, 300, {Real(1.8 + 0.11 * i), 0.05, Real(i % 2 ? 0.02 : -0.02)}));
    return world;
}

// Регулятор: его память копируется вместе с миром. Скорость тележки — интеграл ускорения kp θ + kd ω (θ — наклон
// маятника, ω — его разность за такт); шарниры руки — скорость 8 (цель − угол), цель — синусы по часам симуляции.
struct Controller {
    Real cartSpeed = 0, lastTilt = 0, time = 0;
    void act(World& world, Real h) {
        const Real tilt = world.joint<HingeJoint>(1).coordinate(world.bodies()), turn = (tilt - lastTilt) / h;
        lastTilt = tilt;
        cartSpeed -= (30 * tilt + 8 * turn) * h;
        world.joint<SliderJoint>(0).driveSpeed = cartSpeed;
        const Real targets[2] = {Real(0.6) * sinCos(Real(1.3) * time).sin - Real(0.5), Real(0.8) * sinCos(Real(2.1) * time).sin};
        for (int i = 0; i < 2; ++i) {
            HingeJoint& joint = world.joint<HingeJoint>(size_t(2 + i));
            joint.driveSpeed = 8 * (targets[i] - joint.coordinate(world.bodies()));
        }
        time += h;
    }
};

// Кадр: perSubstep — регулятор перед каждым из восьми вызовов step(h/8), иначе раз перед step(1/60) с восемью подшагами.
void frame(World& world, Controller& control, bool perSubstep) {
    if (!perSubstep) return control.act(world, kFrame), world.step(kFrame);
    for (int i = 0; i < 8; ++i) control.act(world, kFrame / 8), world.step(kFrame / 8);
}

struct Mode {
    const char* name;
    bool realtime, box3d, perSubstep;
};

struct Answer {
    std::uint64_t hash;
    bool copyEqual;
    Real tilt, cart;
};

Answer run(const Mode& mode, int frames) {
    World world = robots();
    world.realtime = mode.realtime, world.box3d = mode.box3d;
    world.soft.substeps = mode.perSubstep ? 1 : 8;
    Controller control;
    for (int i = 0; i < frames / 2; ++i) frame(world, control, mode.perSubstep);
    World copy = world;
    Controller copyControl = control;
    for (int i = frames / 2; i < frames; ++i) frame(world, control, mode.perSubstep), frame(copy, copyControl, mode.perSubstep);
    return {hashOf(world), hashOf(world) == hashOf(copy), world.joint<HingeJoint>(1).coordinate(world.bodies()), world.bodies()[2].position.x};
}

} // namespace

int main(int argc, char** argv) {
    const int frames = argc > 1 ? std::atoi(argv[1]) : 240;
    const Mode modes[] = {{"M, регулятор по подшагам", true, true, true}, {"M, регулятор по кадрам", true, true, false},
                          {"K, регулятор по подшагам", true, false, true}, {"K, регулятор по кадрам", true, false, false},
                          {"точный, по подшагам", false, false, true}};
    bool same = true;
    for (const Mode& mode : modes) {
        WorkerPool::shared().resize(1);
        const Answer one = run(mode, frames);
        WorkerPool::shared().resize(12);
        const Answer many = run(mode, frames);
        const bool ok = one.hash == many.hash && one.copyEqual && many.copyEqual;
        same = same && ok;
        std::printf("%-26s %016llx  12 потоков %s, копия %s  наклон %+.4f рад, тележка %+.3f м\n", mode.name,
                    static_cast<unsigned long long>(one.hash), one.hash == many.hash ? "= 1 поток" : "РАСХОДИТСЯ",
                    one.copyEqual && many.copyEqual ? "= оригинал" : "РАСХОДИТСЯ", double(one.tilt), double(one.cart));
        std::fflush(stdout);
    }
    return same ? 0 : 1;
}
