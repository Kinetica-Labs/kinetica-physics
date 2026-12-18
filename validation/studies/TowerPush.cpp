// Толчок башни: 10 кубов со стороной 0,25 м стоят на полу, средний куб толкают вбок, как мышью. Настоящая стопка после
// толчка движется плавно: скорость куба меняется резко только в ударе. Скачок — кадр, в котором скорость какого-нибудь куба
// изменилась больше чем на jump м/с без внешней причины. Эталон — точный шаг; K и M — с настройками окна (сцена 48: 8 шагов
// мира за кадр, один подшаг).
//
//   study-tower-push [толчок_Н·с=1] [скачок_м/с=0.1]      KP_THREADS — потоков шага; KP_TRACE=1 — строка на каждый скачок
//
// Строка на шаг: кадров со скачком за 2 с после толчка, наибольшее изменение скорости куба за кадр, где верхний куб через 2 с
// и насколько он ушёл от точного шага. KP_CUBES — кубов в башне (толкают средний), KP_TRACE=1 — скорость толкнутого куба
// по шагам мира внутри первого кадра и по первым кадрам.
#include <math/WorkerPool.h>
#include <world/World.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace kp;

namespace {

enum class Mode { exact, K, M };
const char* name(Mode mode) { return mode == Mode::exact ? "точный" : mode == Mode::K ? "K" : "M"; }

// Кубов в башне (KP_CUBES, по умолчанию 10); толкают куб посередине — номер cubes / 2, у одного куба он сам.
int cubes() { return std::getenv("KP_CUBES") ? std::atoi(std::getenv("KP_CUBES")) : 10; }
BodyId pushed() { return BodyId(std::max(1, cubes() / 2)); }

World tower(Mode mode) {
    World world;
    world.addBody(Body::box({5, .25, 5}, 0, {0, -.25, 0}));
    for (int k = 0; k < cubes(); ++k) world.addBody(Body::box({.125, .125, .125}, 64, {0, Real(.125 + .25 * k), 0}));
    world.realtime = mode != Mode::exact, world.box3d = mode == Mode::M, world.sleeping = false;
    if (mode != Mode::exact) world.soft.substeps = world.soft.contactUpdates = 1;
    if (mode == Mode::M) world.soft.contactHertz = Real(60), world.soft.jointHertz = Real(120);
    return world;
}

void frame(World& world, Mode mode) {
    if (mode == Mode::exact) return world.step(Real(1) / 60);
    for (int update = 0; update < 8; ++update) world.step(Real(1) / 480);
}

struct Result { int jumps = 0; double largest = 0; Vector3 top; };

Result push(Mode mode, Real impulse, double jump) {
    World world = tower(mode);
    for (int f = 0; f < 120; ++f) frame(world, mode);
    Body& middle = world.body(pushed());
    middle.linearMomentum += Vector3{impulse, 0, 0};
    if (std::getenv("KP_TRACE"))
        for (int update = 0; update < 8; ++update) {
            world.step(Real(1) / 480);
            const Body& body = world.body(pushed());
            const Vector3 v = body.linearVelocity(), w = body.angularVelocity();
            std::printf("    %s %d/480 с: толкнутый куб v (%+.4f, %+.4f) м/с, ω z %+.2f рад/с\n", name(mode), update + 1, double(v.x), double(v.y), double(w.z));
        }
    std::vector<Vector3> speed;
    for (const Body& body : world.bodies()) speed.push_back(body.linearVelocity());
    Result result;
    for (int f = 0; f < 120; ++f) {
        frame(world, mode);
        if (std::getenv("KP_TRACE") && f < 5) {
            std::printf("    %s после кадра %d: толкнутый куб vx %+.4f м/с\n", name(mode), f, double(world.body(pushed()).linearVelocity().x));
        }
        double change = 0;
        size_t who = 0;
        Vector3 jolt;
        for (size_t i = 1; i < world.bodies().size(); ++i) {
            const Vector3 now = world.bodies()[i].linearVelocity();
            if ((now - speed[i]).length() > change) change = double((now - speed[i]).length()), who = i, jolt = now - speed[i];
            speed[i] = now;
        }
        if (std::getenv("KP_TRACE") && change > jump)
            std::printf("    %s кадр %d: куб %zu, Δv (%+.3f, %+.3f, %+.3f) м/с\n", name(mode), f, who, double(jolt.x), double(jolt.y), double(jolt.z));
        result.jumps += change > jump, result.largest = std::max(result.largest, change);
    }
    result.top = world.bodies().back().position;
    return result;
}

} // namespace

int main(int argc, char** argv) {
    if (const char* threads = std::getenv("KP_THREADS")) WorkerPool::shared().resize(std::atoi(threads));
    const Real impulse = argc > 1 ? Real(std::atof(argv[1])) : Real(1);
    const double jump = argc > 2 ? std::atof(argv[2]) : 0.1;
    const Result exact = push(Mode::exact, impulse, jump);
    for (const Mode mode : {Mode::exact, Mode::K, Mode::M}) {
        const Result r = mode == Mode::exact ? exact : push(mode, impulse, jump);
        std::printf("%-6s толчок %.1f Н·с: кадров со скачком > %.2f м/с — %3d из 120, наибольшее изменение скорости за кадр %.3f м/с; "
                    "верхний куб (%.3f, %.3f, %.3f) м, от точного %.0f мм\n",
                    name(mode), double(impulse), jump, r.jumps, r.largest, double(r.top.x), double(r.top.y), double(r.top.z),
                    1e3 * double((r.top - exact.top).length()));
        std::fflush(stdout);
    }
    return 0;
}
