// Вылет после вдавливания: правильное выталкивание разводит тела до касания и не оставляет им скорости.
// Опыт 1 — два куба 20 см на полу вдавлены друг в друга вбок на d и стоят; через 2 с — зазор между ними (вылет, мм) и
// наибольшая скорость куба (м/с). Без вылета зазор ноль: дальше касания тела разводит только набранная скорость.
// Опыт 2 — сцена «ведро в ведре в ведре»: после посадки ведро 3 сдвигается вбок на d в стенку ведра 2 и стоит;
// наибольшая скорость ведра 3 и его наибольший уход от места посадки (м) за 2 с.
// Опыт 3 — то же ведро за привязь, как мышью в окне (8 Гц, затухание критическое): точка захвата уходит вбок со скоростью
// u за 0,3 с, держится 0,5 с и отпускается; наибольшая скорость ведра 3 после отпускания и его путь после него (мм).
// Прогноз до прогона (2026-12-13): M — скорость около 1 м/с, вылет кубов 5–10 см (v²/2μg при μ = 0,5); K и точный — до
// 0,05 м/с и до 1 мм. Замер (стенд, 1 поток): прогноз для M неверен — кубы 10 см: 0,07 м/с, вылет 0 мм; ведро 3 см:
// 0,05 м/с (K 0,035, точный 0,35); после привязи скорость 0,2 м/с во всех трёх шагах одинаково. Точный шаг при рывке
// привязи 2 м/с не прошёл 2 с опыта за 20 минут.
#include "../../../examples/scenes/StandardScenes.h"
#include <math/WorkerPool.h>
#include <algorithm>
#include <cstdio>
#include <cstring>

using namespace kp;

namespace {
enum class Mode { M, K, exact };

void configure(World& world, Mode mode)
{
    world.realtime = mode != Mode::exact, world.box3d = mode == Mode::M, world.sleeping = false;
    world.soft.substeps = 8, world.soft.contactUpdates = 4;
    if (world.box3d) world.soft.contactHertz = Real(60), world.soft.jointHertz = Real(120);
}

constexpr Real kFrame = Real(1) / 60;
constexpr int kFrames = 120;

double speedOf(const Body& body) { return double(body.linearVelocity().length()); }

struct Outcome { double peak = 0, exit = 0; };

Outcome cubes(Mode mode, double depth)
{
    World world;
    world.addBody(Body::box({5, 0.1, 5}, 0, {0, -0.1, 0}));
    const Real half = Real(0.1), offset = half - Real(depth / 2);
    world.addBody(Body::box({half, half, half}, 1000, {-offset, half, 0}));
    world.addBody(Body::box({half, half, half}, 1000, {offset, half, 0}));
    configure(world, mode);
    Outcome result;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kFrame);
        result.peak = std::max({result.peak, speedOf(world.bodies()[1]), speedOf(world.bodies()[2])});
    }
    result.exit = double(world.bodies()[2].position.x - world.bodies()[1].position.x) - 2 * double(half);
    return result;
}

Outcome buckets(const StandardScene& scene, Mode mode, double depth)
{
    World world = scene.build();
    configure(world, mode);
    for (int frame = 0; frame < 120; ++frame) world.step(kFrame);
    Body& top = world.body(BodyId(3));
    top.position.x += Real(depth);
    top.linearMomentum = {}, top.angularMomentum = {};
    const Vector3 start = top.position;
    Outcome result;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kFrame);
        const Body& moved = world.bodies()[3];
        result.peak = std::max(result.peak, double((moved.linearVelocity() - world.bodies()[2].linearVelocity()).length()));
        const Vector3 shift = moved.position - start;
        result.exit = std::max(result.exit, double(Vector3{shift.x, 0, shift.z}.length()));
    }
    return result;
}
Outcome dragged(const StandardScene& scene, Mode mode, double pull)
{
    World world = scene.build();
    configure(world, mode);
    for (int frame = 0; frame < 120; ++frame) world.step(kFrame);
    int hand = 0;
    while (!world.bodies()[size_t(hand)].isStatic()) ++hand;
    const Body& held = world.bodies()[3];
    const double mass = 1 / double(held.mass.inverseMass), omega = 2 * 3.14159265358979323846 * 8;
    const Vector3 grip = held.position;
    TetherJoint& tether = addTether(world, BodyId(hand), grip, BodyId(3), grip, Real(mass * omega * omega), Real(2 * mass * omega));
    for (int frame = 0; frame < 48; ++frame) {
        const Vector3 target = grip + Vector3{Real(pull * std::min(frame + 1, 18) * double(kFrame)), 0, 0};
        tether.anchorA = world.body(BodyId(hand)).pose().localPoint(target);
        world.step(kFrame);
    }
    tether.stiffness = tether.damping = 0;
    const Vector3 start = world.bodies()[3].position;
    Outcome result;
    for (int frame = 0; frame < kFrames; ++frame) {
        world.step(kFrame);
        const Body& moved = world.bodies()[3];
        result.peak = std::max(result.peak, double((moved.linearVelocity() - world.bodies()[2].linearVelocity()).length()));
        result.exit = std::max(result.exit, double((moved.position - start).length()));
    }
    return result;
}
} // namespace

int main()
{
    WorkerPool::shared().resize(1);
    const std::pair<Mode, const char*> modes[] = {{Mode::M, "M"}, {Mode::K, "K"}, {Mode::exact, "точный"}};
    for (const auto& [mode, name] : modes)
        for (double depth : {0.01, 0.03, 0.1}) {
            const Outcome result = cubes(mode, depth);
            std::printf("кубы   %-7s вдавлены %3.0f мм  скорость %.3f м/с  вылет %7.2f мм\n", name, 1e3 * depth, result.peak, 1e3 * result.exit);
            std::fflush(stdout);
        }
    for (const auto& scene : standardScenes()) {
        if (std::strcmp(scene.key, "buckets") != 0) continue;
        for (const auto& [mode, name] : modes)
            for (double depth : {0.01, 0.03}) {
                const Outcome result = buckets(scene, mode, depth);
                std::printf("ведро  %-7s вдавлено %3.0f мм  скорость %.3f м/с  уход %7.2f мм\n", name, 1e3 * depth, result.peak, 1e3 * result.exit);
                std::fflush(stdout);
            }
        for (const auto& [mode, name] : modes)
            for (double pull : {0.5, 1.0, 2.0}) {
                const Outcome result = dragged(scene, mode, pull);
                std::printf("мышь   %-7s тянет %.1f м/с  после отпускания: скорость %.3f м/с  путь %7.2f мм\n", name, pull, result.peak, 1e3 * result.exit);
                std::fflush(stdout);
            }
    }
    return 0;
}
