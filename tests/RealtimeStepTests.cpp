// Шаг M целиком: точный полёт, независимость островов друг от друга и от пачек, один ответ при любом числе потоков,
// покой и пробуждение, непрерывное столкновение.
#include "Check.hpp"
#include "TestWorld.hpp"
#include "dynamics/realtime/ObserverFloatMode.hpp"
#include "dynamics/sequential_impulse/SchedulePass.hpp"

#include "body/CompoundBodyBuilder.hpp"
#include "dynamics/realtime/RealtimeStep.hpp"
#include "threads/WorkerPool.hpp"
#include "world/AreaImpulse.hpp"
#include "world/StepObserver.hpp"
#include "world/World.hpp"
#include "world/WorldJoints.hpp"

#include <cmath>
#include <cstring>
#include <functional>
#include <thread>

namespace {
using namespace kp;
using namespace kp::test;

// Кубы по 20 см летят на пол вбок и с вращением, друг друга не замечая.
World falling(int count, bool withFloor) {
    World world = worldOf(StepMethod::Realtime);
    world.settings.substeps = 32, world.settings.jointHertz = 480;
    if (withFloor) world.addBody(Body::box({2, 0.1, 2}, 0, {0, -0.1, 0}));
    Body cube = Body::box({0.1, 0.1, 0.1}, 1000, {0, 0.12, 0});
    cube.filter.group = 1;
    cube.linearMomentum = {3, -4, 1}, cube.angularMomentum = {0.003, 0.002, 0};
    for (int i = 0; i < count; ++i) world.addBody(cube);
    return world;
}

template<class T> bool sameBits(const T& a, const T& b) { return !std::memcmp(&a, &b, sizeof(T)); }

bool sameState(const Body& a, const Body& b) {
    return sameBits(a.position, b.position) && sameBits(a.orientation, b.orientation) &&
           sameBits(a.linearMomentum, b.linearMomentum) && sameBits(a.angularMomentum, b.angularMomentum);
}

bool sameState(const World& a, const World& b) {
    for (size_t i = 0; i < a.bodies().size(); ++i)
        if (!sameState(a.bodies()[i], b.bodies()[i])) return false;
    return a.bodies().size() == b.bodies().size();
}

// Те же позы и скорости и те же касания, как их видят приборы.
bool sameFrame(const World& a, const World& b) {
    const auto &left = StepObserver::contactPairs(a), &right = StepObserver::contactPairs(b);
    if (!sameState(a, b) || left.size() != right.size()) return false;
    for (size_t i = 0; i < left.size(); ++i) {
        const ContactPair &p = left[i], &q = right[i];
        if (p.a != q.a || p.b != q.b || p.partA != q.partA || p.partB != q.partB || p.distance != q.distance ||
            p.manifold.count != q.manifold.count)
            return false;
        for (int k = 0; k < p.manifold.count; ++k) {
            const ContactPoint &one = p.manifold.points[size_t(k)], &other = q.manifold.points[size_t(k)];
            if (one.id != other.id || !sameBits(one.separation, other.separation) || !sameBits(one.onA, other.onA) ||
                !sameBits(one.onB, other.onB))
                return false;
        }
    }
    return true;
}

void stepAlignment() {
    struct alignas(64) Line {
        std::array<unsigned char, 64> data;
    };
    const auto check = [] {
        StepArray<char> odd(19);
        StepArray<Line> lines(13);
        lines.front().data.fill(3), lines.back().data.fill(7);
        CHECK(reinterpret_cast<std::uintptr_t>(lines.data()) % 64 == 0 && lines.front().data[1] == 3 &&
                  lines.back().data[63] == 7 && odd.size() == 19,
              "память шага для записей по 64 байта");
    };
    check();
    const StepMemory step;
    check();
}

// Полёт без опоры — точная парабола: сдвиг за подшаг берётся по середине, а не по его концу.
void flight() {
    World world = falling(1, false);
    const Body before = world.body(BodyId(0));
    world.step(kFrame);
    const Body& after = world.body(BodyId(0));
    const Vector3 expected = before.position + kFrame * before.linearVelocity() + (kFrame * kFrame / 2) * world.gravity;
    CHECK((after.position - expected).length() < 1e-7, "свободный полёт, ошибка %.3g м",
          double((after.position - expected).length()));
    CHECK((after.linearVelocity() - before.linearVelocity() - kFrame * world.gravity).length() < 2e-6,
          "импульс тяжести");
}

// Сдвиг тел идёт восьмёрками: соседи по восьмёрке, неподвижное тело посреди и срезка скорости ответ тела не меняют.
void flightLanes(int count) {
    World group = falling(0, false);
    std::vector<World> separate;
    for (int i = 0; i < 2 * count + 1; ++i) {
        Body cube = Body::box({0.1, 0.1, 0.1}, i == count ? 0 : 1000, {Real(i) * 40, 0, 0});
        if (i != count)
            cube.linearMomentum = {i % 4 == 1 ? 3600.0 : 2.0 * i, -3, 1},
            cube.angularMomentum = {0.01 * i, i % 3 == 1 ? 5.0 : 0.0, -0.04};
        group.addBody(cube), separate.emplace_back(falling(0, false)).addBody(cube);
    }
    for (int frame = 0; frame < 3; ++frame) {
        group.step(kFrame);
        for (size_t i = 0; i < separate.size(); ++i) {
            separate[i].step(kFrame);
            CHECK(sameState(group.bodies()[i], separate[i].bodies()[0]), "сдвиг тел: восьмёрок %d, кадр %d, тело %d",
                  count, frame, int(i));
        }
    }
}

// Кубы, упавшие под разными углами, — вместе и порознь. Плечо качения rollingArm, м, оставляет острова проходам: там
// соседи — по пачке, и широкий решатель отличается от поштучного округлением; точный решатель берёт каждый остров сам,
// и ответ тот же до бита.
void separateCubes(Real rollingArm) {
    World group = falling(9, true);
    group.settings.rollingResistance = rollingArm;
    std::vector<World> separate;
    for (int i = 0; i < 9; ++i) {
        Body& cube = group.body(BodyId(i + 1));
        cube.position.y = 0.105 + 0.002 * i,
        cube.orientation = Quaternion::fromRotationVector({0.02 * i, -0.015 * i, 0.03 * i});
        separate.emplace_back(falling(1, true)).body(BodyId(1)) = cube;
        separate.back().settings.rollingResistance = rollingArm;
    }
    for (int frame = 0; frame < 45; ++frame) {
        group.step(kFrame);
        for (int i = 0; i < 9; ++i) {
            separate[size_t(i)].step(kFrame);
            const Body &one = separate[size_t(i)].body(BodyId(1)), &among = group.body(BodyId(i + 1));
            if (rollingArm == 0)
                CHECK(sameState(one, among), "кадр %d: куб %d среди других ведёт себя иначе", frame, i);
            else if (frame < 12)
                CHECK((one.position - among.position).length() < 1e-6, "кадр %d: куб %d ушёл на %.3g м", frame, i,
                      double((one.position - among.position).length()));
        }
    }
}

// Пары тел в одной пачке решателя: у части пар тело без массы — то a, то b, — у одной площадка из четырёх точек, а не
// из одной (longLane).
void mixedLanes(int count, bool wide, int longLane = -1) {
    World group = falling(0, false);
    group.settings.conePoints = 0;
    std::vector<World> singles;
    for (int i = 0; i < count; ++i) {
        World& one = singles.emplace_back(group);
        while (one.bodies().size()) one = falling(0, false), one.settings.conePoints = 0;
        Body lower = Body::box({0.12, 0.1, 0.12}, i % 3 == 0 ? 0 : 900, {Real(i), 0, 0}),
             upper = Body::box({0.1, 0.1, 0.1}, 1000, {Real(i), 0.199, 0});
        if (longLane >= 0 && i != longLane) upper = Body::sphere(0.1, 1000, {Real(i), 0.199, 0});
        upper.linearMomentum = {0.2 * i, -1 - i * 0.5, 0.03 * i},
        upper.angularMomentum = {0.003 * i, 0.002, -0.001 * i};
        if (i % 2) std::swap(lower, upper);
        for (World* world : {&group, &one}) world->addBody(lower), world->addBody(upper);
    }
    for (int frame = 0; frame < 4; ++frame) {
        group.step(kFrame);
        if (frame == 0) {
            const RealtimeStep& step = StepObserver::realtimeStep(group);
            if (longLane >= 0)
                CHECK(step.solvedPoints() == count + 3, "одна площадка из четырёх точек, полоса %d", longLane);
            // Поштучно остаётся только пачка короче четырёх касаний.
            CHECK(step.solvedContacts() == count &&
                      (wide ? count < 4 || step.wideContacts() >= count - 3 : step.wideContacts() == 0),
                  "пар %d, решено пачками %d", count, step.wideContacts());
        }
        for (int i = 0; i < count; ++i) {
            singles[size_t(i)].step(kFrame);
            for (int side = 0; side < 2; ++side) {
                const Body &a = group.body(BodyId(2 * i + side)), &b = singles[size_t(i)].body(BodyId(side));
                CHECK((a.linearMomentum - b.linearMomentum).lengthSquare() == 0 &&
                          (a.angularMomentum - b.angularMomentum).lengthSquare() == 0,
                      "разные импульсы: пар %d, кадр %d, пара %d, сторона %d", count, frame, i, side);
            }
        }
    }
}

void release() {
    World world = falling(1, true);
    run(world, 30);
    Body& cube = world.body(BodyId(1));
    cube.position.y += 1, cube.linearMomentum = {}, world.gravity = {};
    world.step(kFrame);
    CHECK(cube.linearMomentum.lengthSquare() == 0, "разомкнувшаяся пара получила импульс");
}

// Касание, которое появляется и пропадает в списке раньше другого, сдвигает его место, но не ответ.
void changingPlaces() {
    World pair = falling(2, true), single = falling(1, true);
    for (int frame = 0; frame < 48; ++frame) {
        if (frame == 12 || frame == 31) pair.body(BodyId(1)).position.x += 6;
        if (frame == 21 || frame == 40) pair.body(BodyId(1)).position.x -= 6;
        pair.step(kFrame), single.step(kFrame);
        CHECK(sameState(pair.body(BodyId(2)), single.body(BodyId(1))), "кадр %d: смена места касания изменила ответ",
              frame);
    }
}

// Столбик кубов по 20 см на полу.
World column(int count) {
    World world = worldOf(StepMethod::Realtime);
    world.addBody(Body::box({2, 0.1, 2}, 0, {0, -0.1, 0}));
    for (int i = 0; i < count; ++i) world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0, Real(0.1) + Real(0.2) * i, 0}));
    return world;
}

// Точный решатель держит столбик из 30 кубов (120 точек) без осадки с первого же кадра; проходы — он выключен или
// предел точек в острове меньше — сажают его на миллиметры: так видно, что он включился и что предел его выключает.
void exactColumn() {
    for (const int most : {4096, 0, 100}) {
        World world = column(30);
        world.settings.conePoints = most;
        run(world, 120);
        const Vector3 top = world.body(BodyId(30)).position;
        const double sink = double(Real(0.1) + Real(0.2) * 29 - top.y),
                     away = std::sqrt(double(top.x * top.x + top.z * top.z));
        if (most == 4096)
            CHECK(std::fabs(sink) < 1e-5 && away < 1e-6, "точный решатель: осадка %.3g мм, вбок %.3g мм", 1e3 * sink,
                  1e3 * away);
        else
            CHECK(sink > 1e-3, "проходы (предел %d точек) сажают столбик на миллиметры, а сел на %.3g мм", most,
                  1e3 * sink);
    }
}

// Ответ острова — только его: что тот же поток решал до него и что рядом решают проходы, он не помнит. Острова здесь —
// наклонённый столбик, катящиеся шар и цилиндр, скользящий и подпрыгнувший кубы, карточный шалаш.
void loneIslands() {
    const auto shifted = [](Body body, Vector3 by) { return body.position += by, body; };
    const auto pushed = [](Body body, Vector3 velocity, Vector3 spin = {}) {
        body.linearMomentum = (1 / body.mass.inverseMass) * velocity;
        body.angularMomentum = {spin.x / body.mass.inverseInertia.x, spin.y / body.mass.inverseInertia.y,
                                spin.z / body.mass.inverseInertia.z};
        return body;
    };
    const auto card = [](Real side) {
        Body body = Body::box({0.01, 0.2, 0.1}, 1000, {side * Real(0.075), 0.2, 0});
        body.orientation = Quaternion::fromRotationVector({0, 0, side * Real(0.35)});
        return body;
    };
    const Body cube = Body::box({0.1, 0.1, 0.1}, 1000, {0, 0.1, 0});
    const std::vector<std::vector<Body>> islands{
        {cube, shifted(cube, {0.09, 0.2, 0.02}), shifted(cube, {0.17, 0.4, 0})},
        {pushed(Body::sphere(0.1, 1000, {0, 0.1, 0}), {1, 0, 0.3})},
        {pushed(cube, {2, 0, 1})},
        {card(-1), card(1)},
        {pushed(shifted(cube, {0, 0.2, 0}), {0, 0, 0.5}, {3, 1, 2}), shifted(cube, {0.05, 0, 0})},
        {pushed(Body::cylinder(0.1, 0.1, 1000, {0, 0.1, 0}), {0.5, 0, 0}, {0, 2, 0})},
    };
    const auto place = [](size_t k) { return Vector3{Real(k) * 4, 0, 0}; };
    World together = worldOf(StepMethod::Realtime);
    const Body floor = Body::box({30, 0.1, 5}, 0, {8, -0.1, 0});
    together.addBody(floor);
    std::vector<World> alone;
    for (size_t k = 0; k < islands.size(); ++k) {
        alone.push_back(worldOf(StepMethod::Realtime)), alone.back().addBody(floor);
        for (const Body& body : islands[k])
            together.addBody(shifted(body, place(k))), alone.back().addBody(shifted(body, place(k)));
    }
    for (int frame = 0; frame < 90; ++frame) {
        together.step(kFrame);
        size_t next = 1;
        for (size_t k = 0; k < islands.size(); ++k) {
            alone[k].step(kFrame);
            for (size_t i = 0; i < islands[k].size(); ++i, ++next)
                CHECK(sameState(alone[k].bodies()[i + 1], together.bodies()[next]),
                      "кадр %d: остров %d, тело %d среди других — иначе", frame, int(k), int(i));
        }
    }
}

// Остров на полу решается одинаково, идёт ли рядом общий подшаг: куб, вдавленный в пол поодаль, столбика не меняет.
void deepNeighbour() {
    World alone = column(13), shared = column(13);
    shared.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {1.5, 0.1, 1.5}));
    for (int frame = 0; frame < 40; ++frame) {
        if (frame == 20) shared.body(BodyId(14)).position.y = -0.02;
        alone.step(kFrame), shared.step(kFrame);
        for (int i = 1; i <= 13; ++i)
            CHECK(sameState(alone.body(BodyId(i)), shared.body(BodyId(i))), "кадр %d, куб %d: сосед изменил ответ",
                  frame, i);
    }
}

double motionOf(const World& world) {
    double sum = 0;
    for (const Body& body : world.bodies()) sum += double(kineticEnergyOf(body));
    return sum;
}

// Наибольший прирост энергии движения за кадр, Дж: без тяжести работать некому, и касания вправе её только убавлять.
double worstGain(World& world, int frames) {
    double last = motionOf(world), gained = 0;
    for (int frame = 0; frame < frames; ++frame) {
        world.step(kFrame);
        const double now = motionOf(world);
        gained = std::max(gained, now - last), last = now;
    }
    return gained;
}

// Ряд из 12 кубов под ударом вдесятеро более тяжёлого: проходы не успевают передать удар по ряду, и ошибка их ответа
// прибавляла 17,7 Дж за кадр.
void energyOnlyFalls(int conePoints) {
    World world = worldOf(StepMethod::Realtime);
    world.gravity = {}, world.settings.conePoints = conePoints;
    for (int i = 0; i < 12; ++i) world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {Real(0.2) * i, 0, 0}));
    Body heavy = Body::box({0.1, 0.1, 0.1}, 10000, {-0.35, 0.03, 0.02});
    heavy.linearMomentum = {5 / heavy.mass.inverseMass, 0, 0};
    world.addBody(heavy);
    const double first = motionOf(world), gained = worstGain(world, 40);
    CHECK(motionOf(world) < 0.6 * first, "точек %d: удара не было, осталось %.3g от начальной энергии", conePoints,
          motionOf(world) / first);
    CHECK(gained < 1e-7 * first, "точек %d: энергия выросла за кадр на %.3g Дж из %.4g", conePoints, gained, first);
}

// Перекрытая на 5 мм решётка покоящихся кубов расходится сдвигом поз: скорости у неё не появляется.
void overlapGivesNoSpeed(int conePoints) {
    World world = worldOf(StepMethod::Realtime);
    world.gravity = {}, world.settings.conePoints = conePoints;
    for (int i = 0; i < 27; ++i)
        world.addBody(
            Body::box({0.1, 0.1, 0.1}, 1000, Real(0.195) * Vector3{Real(i % 3), Real(i / 3 % 3), Real(i / 9)}));
    const double gained = worstGain(world, 60),
                 apart = double(world.body(BodyId(2)).position.x - world.body(BodyId(0)).position.x);
    CHECK(gained < 1e-9, "точек %d: раздвигание дало энергию %.3g Дж", conePoints, gained);
    CHECK(apart > 0.4 - 1e-3, "точек %d: решётка не разошлась, между центрами %.4f м", conePoints, apart);
}

// Куб, утопленный в пол на 5 мм, выходит сдвигом поз, а не скоростью: он не подскакивает.
void sunkenCube(int conePoints) {
    World world = worldOf(StepMethod::Realtime);
    world.settings.conePoints = conePoints;
    world.addBody(Body::box({2, 0.1, 2}, 0, {0, -0.1, 0})),
        world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0, 0.095, 0}));
    const Body& cube = world.body(BodyId(1));
    double fastest = 0, highest = 0;
    for (int frame = 0; frame < 60; ++frame)
        world.step(kFrame), fastest = std::max(fastest, double(cube.linearVelocity().length())),
                            highest = std::max(highest, double(cube.position.y));
    CHECK(double(cube.position.y) > 0.1 - 2e-4 && highest < 0.1 + 1e-5,
          "точек %d: куб на высоте %.6f м, поднимался до %.6f", conePoints, double(cube.position.y), highest);
    CHECK(fastest < 9.81 / 60, "точек %d: куб вытолкнут со скоростью %.4f м/с", conePoints, fastest);
}

// Порядок обхода касаний остаётся, пока касания и массы тел прежние.
void scheduleReuse() {
    World world = falling(2, true);
    world.gravity = {}, world.settings.conePoints = 1;
    for (int i = 1; i <= 2; ++i) {
        Body& cube = world.body(BodyId(i));
        cube.position = {Real(i == 1 ? 0 : 5), 0.1, 0}, cube.linearMomentum = {}, cube.angularMomentum = {};
    }
    const auto check = [&](int count, bool reused) {
        world.step(kFrame);
        const RealtimeStep& step = StepObserver::realtimeStep(world);
        CHECK(step.solvedContacts() == count && step.reusedSchedule() == reused,
              "площадок %d из %d, порядок прежний %d", step.solvedContacts(), count, int(step.reusedSchedule()));
    };
    check(1, false), check(1, true);
    world.body(BodyId(0)).mass = Body::box({2, 0.1, 2}, 1000, {}).mass;
    check(1, false), check(1, true);
    world.body(BodyId(1)).position.x = 8, world.body(BodyId(2)).position.x = 0;
    check(1, false), check(1, true);
    world.body(BodyId(2)).position.x = 5;
    check(0, false), check(0, true);
}

// Уравновешенный остров не считается вовсе, пока ничего не изменилось: позы прежние до бита. Любое изменение его будит.
// cubes — стопка на полу, change — что сделано с миром; за 20 кадров верх обязан отойти на moved, м (от толчка стопка
// качается и встаёт на место).
void restAndWake() {
    const struct {
        const char* what;
        std::function<void(World&)> change;
        double moved;
        Vector3 gravity = {0, Real(-9.81), 0};
    } cases[] = {
        {"толчок", [](World& world) { world.body(BodyId(3)).linearMomentum = {4, 0, 0}; }, 1e-2},
        {"сила",
         [](World& world) {
             for (int i = 1; i <= 3; ++i) applyForce(world.body(BodyId(i)), {60, 0, 0}, world.body(BodyId(i)).position);
         },
         1e-3},
        {"опора убрана", [](World& world) { world.body(BodyId(1)).position.x += 3; }, 0.15},
        {"опора поехала", [](World& world) { world.body(BodyId(0)).drivenVelocity = {0.1, 0, 0}; }, 2e-2},
        {"опора опустилась", [](World& world) { world.body(BodyId(0)).position.y -= 0.1; }, 0.09},
        {"тяжесть вбок", [](World& world) { world.gravity = {6, -9.81, 0}; }, 1e-2},
        {"тяжести нет, толчок пола", [](World& world) { world.gravity = {0, 1, 0}; }, 5e-2},
        {"трение пропало", [](World& world) { world.body(BodyId(0)).friction = 0; }, 5e-2, {2, Real(-9.81), 0}},
        {"нижний куб меньше",
         [](World& world) { world.body(BodyId(1)).shape = Body::box({0.1, 0.05, 0.1}, 1000).shape; }, 4e-2},
    };
    for (const auto& each : cases) {
        World world = column(3);
        world.gravity = each.gravity;
        run(world, 60);
        const World rested = world;
        run(world, 30);
        CHECK(sameState(rested, world), "стопка не стоит до бита");
        const Vector3 top = world.body(BodyId(3)).position;
        each.change(world);
        double moved = 0;
        for (int frame = 0; frame < 20; ++frame)
            world.step(kFrame), moved = std::max(moved, double((world.body(BodyId(3)).position - top).length()));
        CHECK(moved > each.moved, "%s: верх стопки сдвинулся на %.3g мм, ждали больше %.3g", each.what, 1e3 * moved,
              1e3 * each.moved);
    }
}

// Новое тело сверху и новый сосед будят стопку, а она их держит; сочленение, поставленное на стоящую стопку, держит и
// её.
void restTakesNewBodies() {
    World world = column(3);
    run(world, 60);
    const BodyId fourth = world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, {0.02, 0.72, 0}));
    run(world, 90);
    CHECK_NEAR(double(world.body(fourth).position.y), 0.7, 2e-4);
    CHECK_NEAR(double(world.body(BodyId(3)).position.y), 0.5, 2e-4);
}

// Два слоя кубов на общей опоре с зазорами, упругие удары и быстрые тела у края. Вторая неподвижная форма заставляет
// проверку пути идти по дереву.
World twoLayers() {
    World world = falling(0, false);
    world.settings.substeps = 4;
    world.addBody(Body::box({4, 0.01, 4}, 0, {0, -0.01, 0})), world.addBody(Body::box({1, 1, 1}, 0, {0, -3, 0}));
    for (int i = 0; i < 323; ++i)
        for (int layer = 0; layer < 2; ++layer) {
            Body cube = Body::box({0.1, 0.1, 0.1}, 1000,
                                  {0.23 * (i % 19 - 9), 0.099 + 0.199 * layer, 0.23 * (i / 19 - 8)});
            cube.restitution = 0.4, cube.linearMomentum = {0.01 * i, -Real(i % 7), 0};
            if (i < 19) cube.position.y += 0.4, cube.linearMomentum.y = -80 / cube.mass.inverseMass;
            world.addBody(cube);
        }
    return world;
}

// Куча неупругих кубов: одни острова идут точному решателю, другие — проходам, и это меняется от кадра к кадру.
World heap(int count) {
    World world = worldOf(StepMethod::Realtime);
    world.addBody(slab(30));
    const int side = 6;
    for (int i = 0; i < count; ++i) {
        const int layer = i / (side * side), place = i % (side * side);
        world.addBody(
            Body::box({0.1, 0.1, 0.1}, 1000,
                      {0.25 * (place % side - side / 2.0), 0.13 + 0.23 * layer, 0.25 * (place / side - side / 2.0)}));
    }
    return world;
}

// Кубы на движимых платформах: их острова решаются рядом с общим подшагом, который эти платформы двигает.
World platforms(int count) {
    World world = worldOf(StepMethod::Realtime);
    for (int i = 0; i < count; ++i) {
        const Vector3 at{Real(i % 20), 0, Real(i / 20)};
        Body platform = Body::box({0.3, 0.05, 0.3}, 0, at);
        platform.drivenVelocity = {Real(0.2) * Real(i % 3), Real(0.5) + Real(0.1) * Real(i % 7), 0},
        platform.drivenSpin = {0, Real(i % 5), 0};
        world.addBody(platform),
            world.addBody(Body::box({0.1, 0.1, 0.1}, 1000, at + Vector3{Real(0.05), Real(0.15), 0}));
    }
    return world;
}

// Столбики по cubes кубов отданы проходам, и их касания решаются блоками внутри подшага.
World pillars(int count, int cubes, bool topFirst = false) {
    World world = worldOf(StepMethod::Realtime);
    world.settings.conePoints = 1; // острова касаний отданы проходам
    world.addBody(slab(30));
    for (int i = 0; i < count; ++i) {
        for (int k = 0; k < cubes; ++k)
            world.addBody(
                Body::box({0.1, 0.1, 0.1}, 1000,
                          {Real(i % 5), Real(0.1) + Real(0.2) * Real(topFirst ? cubes - 1 - k : k), Real(i / 5)}));
    }
    return world;
}

World rockingPillars(int count) {
    constexpr int kCubes = 10;
    World world = pillars(count, kCubes);
    for (int i = 0; i < count * kCubes; ++i)
        world.body(BodyId(i + 1)).linearMomentum.x = Real(0.1) * Real(i / kCubes % 4) * Real(i % kCubes);
    return world;
}

// Что сделали со столбиками. Доли складываются: единица — столбик переваливает через край подошвы.
struct Shove {
    double lean = 0, push = 0; // наклон отвеса и толчок
    double angle = 0;          // куда, рад от оси x
    int from = 0;              // толкнули кубы от этого и выше
    bool topFirst = false;     // кубы добавлены сверху вниз
};

// Блоками решаются только столбики, которые могут устоять. Сплошной столбик, поворачиваясь вокруг края подошвы,
// переваливает через него с ω² = 1,5 g (1 − cos α) / R (Housner 1963). Площадка едет: важна скорость относительно неё.
void shovedPillars(const Shove& shove) {
    constexpr int kPillars = 8, kCubes = 20;
    constexpr Real kSide = Real(0.2), kRide = 3;
    World world = pillars(kPillars, kCubes, shove.topFirst);
    world.body(BodyId(0)).drivenVelocity = {kRide, 0, 0};
    for (int i = 1; i <= kPillars * kCubes; ++i)
        world.body(BodyId(i)).linearMomentum.x = kRide / world.body(BodyId(i)).mass.inverseMass;
    run(world, 30);
    const Vector3 along{Real(std::cos(shove.angle)), 0, Real(std::sin(shove.angle))};
    const double edge = 0.1 / std::max(std::abs(double(along.x)), std::abs(double(along.z))),
                 height = 0.1 * (kCubes - shove.from), reach = std::hypot(edge, height);
    const Vector3 spin = Real(shove.push * std::sqrt(1.5 * 9.81 * (1 - height / reach) / reach)) *
                         Vector3{0, 1, 0}.cross(along);
    for (int i = 0; i < kPillars * kCubes; ++i) {
        Body& cube = world.body(BodyId(i + 1));
        const int pillar = i / kCubes;
        const Vector3 foot{world.bodies()[0].position.x + Real(pillar % 5), kSide * Real(shove.from), Real(pillar / 5)};
        if (cube.position.y < foot.y) continue;
        cube.linearMomentum += (1 / cube.mass.inverseMass) * spin.cross(cube.position - foot - Real(edge) * along),
            cube.angularMomentum += (1 / cube.mass.inverseInertia.z) * spin;
    }
    const double tilt = std::atan(shove.lean * edge / height);
    world.gravity = Real(9.81) * (Real(std::sin(tilt)) * along - Real(std::cos(tilt)) * Vector3{0, 1, 0});
    world.step(kFrame);
    const int passed = StepObserver::realtimeStep(world).wideContacts(),
              falling = std::abs(shove.lean + shove.push) < 1 ? 0 : kPillars * (kCubes - shove.from);
    CHECK(passed <= falling && passed >= falling - 3,
          "наклон %g, толчок %g под углом %g с куба %d: проходам отдано касаний %d из %d", shove.lean, shove.push,
          shove.angle, shove.from, passed, falling);
}

// Столбики едут вместе с вращающейся площадкой: относительно неё они стоят.
void pillarsOnTurntable() {
    const Vector3 spin{0, Real(0.2), 0};
    World world = pillars(8, 20);
    world.body(BodyId(0)).drivenSpin = spin;
    for (int i = 1; i <= 160; ++i) {
        Body& cube = world.body(BodyId(i));
        cube.linearMomentum = (1 / cube.mass.inverseMass) * spin.cross(cube.position),
        cube.angularMomentum = (1 / cube.mass.inverseInertia.y) * spin;
    }
    run(world, 30);
    CHECK(StepObserver::realtimeStep(world).wideContacts() == 0, "проходам отдано касаний %d",
          StepObserver::realtimeStep(world).wideContacts());
}

// Наблюдатель видит каждую стадию в вызывающем потоке, даже когда решатель работает потоками; подшагов в кадре — больше
// восьми.
void observedFrame() {
    struct Watch : StepObserver {
        std::thread::id caller = std::this_thread::get_id();
        int count = 0;
        void after(StepStage, const World&) override {
            CHECK(std::this_thread::get_id() == caller, "наблюдатель вызван из потока пула");
            ++count;
        }
    } watch;
    World one = twoLayers();
    one.settings.substeps = 17;
    World grouped = one, observed = one;
    observed.observer = &watch;
    WorkerPool::shared().resize(1), one.step(kFrame);
    WorkerPool::shared().resize(4), grouped.step(kFrame), observed.step(kFrame);
    CHECK(sameFrame(one, grouped) && sameFrame(one, observed), "разошлись проходы при 17 подшагах");
    CHECK(watch.count == 3 + 5 * 17, "стадий %d", watch.count);
}

// Без касаний сдвиг режется на порции отдельно. Тела без массы сдвигают границы восьмёрок, часть скоростей доходит до
// предела 400 м/с.
void parallelFlight() {
    World one = falling(0, false);
    one.settings.substeps = 2;
    for (int i = 0; i < 2051; ++i) {
        Body cube = Body::box({0.1, 0.1, 0.1}, i % 97 ? 1000 : 0, {Real(i) * 20, 0, 0});
        if (!cube.hasInfiniteMass())
            cube.linearMomentum = {i % 4 == 1 ? 3600.0 : 2.0 * i, -3, 1},
            cube.angularMomentum = {0.01 * i, i % 3 == 1 ? 5.0 : 0.0, -0.04};
        one.addBody(cube);
    }
    World many = one;
    WorkerPool::shared().resize(1), one.step(kFrame);
    WorkerPool::shared().resize(4), many.step(kFrame);
    CHECK(sameFrame(one, many), "разошёлся сдвиг тел без касаний");
}

void workerNumbers() {
    WorkerPool pool(4);
    const auto caller = std::this_thread::get_id();
    std::array<std::atomic<int>, 4> visits{};
    std::atomic<int> errors{0};
    for (int round = 0; round < 32; ++round)
        pool.runWorkers([&](int i, int n) {
            if (n != 4 || i < 0 || i >= 4 || ((i == 0) != (std::this_thread::get_id() == caller))) {
                ++errors;
                return;
            }
            ++visits[size_t(i)];
            pool.runWorkers([&](int j, int count) {
                if (j || count != 1) ++errors;
            });
            pool.run(3, [&](size_t) { ++visits[size_t(i)]; });
        });
    CHECK(!errors, "нарушены номера участников или вложенный вызов");
    for (auto& count : visits) CHECK(count == 128, "повтор или пропуск задания");
}

// Проход по областям: каждая пачка — один раз за проход, и уровень начинается, когда прошлый закончен весь. Рядом идут
// задания post, которых проход не ждёт.
void levelsInOrder() {
    ContactSchedule schedule;
    const size_t perLevel[] = {37, 9, 3, 1};
    std::vector<size_t> levelOf; // по пачкам
    for (size_t level = 0; level < 4; ++level) {
        for (size_t region = 0; region < perLevel[level]; ++region)
            levelOf.resize(levelOf.size() + 1 + region % 5, level), schedule.regionEnds.push_back(levelOf.size());
        schedule.levelEnds.push_back(schedule.regionEnds.size());
    }
    schedule.batches.resize(levelOf.size());
    size_t inLevel[4] = {};
    for (size_t level : levelOf) ++inLevel[level];
    std::vector<std::atomic<int>> hits(levelOf.size());
    std::array<std::atomic<size_t>, 4> done{};
    std::array<std::atomic<int>, 24> aside{};
    std::atomic<int> errors{0};
    runOnWorkers([&](StageRunner runner) {
        runner.runJobsWhile(
            FrameStage::Islands, aside.size(), [&](size_t k) { ++aside[k]; },
            [&] {
                for (int pass = 0; pass < 300; ++pass) {
                    for (auto& count : done) count = 0;
                    forEachLevel(runner, schedule, [&](size_t begin, size_t end) {
                        for (size_t i = begin; i < end; ++i) {
                            const size_t level = levelOf[i];
                            if (hits[i]++ != pass || (level && done[level - 1] != inLevel[level - 1])) ++errors;
                            ++done[level];
                        }
                    });
                    for (size_t level = 0; level < 4; ++level)
                        if (done[level] != inLevel[level]) ++errors;
                }
            });
    });
    for (const auto& count : aside) CHECK(count == 1, "задание рядом с проходами выполнено %d раз", count.load());
    CHECK(!errors, "потеря, дублирование или перестановка пачек: %d", errors.load());
}

void parallelFrame() {
    WorkerPool& pool = WorkerPool::shared();
    const int previous = pool.threads();
    World one = twoLayers(), many = one;
    std::array<World, 2> overlap{one, one};
    WorkerPool callers(2);
    for (int frame = 0; frame < 5; ++frame) {
        pool.resize(1), one.step(kFrame);
        pool.resize(4), many.step(kFrame);
        CHECK(sameFrame(one, many), "разошлись пары, позы или скорости при 1 и 4 потоках на кадре %d", frame);
        callers.run(overlap.size(), [&](size_t i) { overlap[i].step(kFrame); });
        for (const World& world : overlap)
            CHECK(sameFrame(one, world), "одновременные шаги двух миров, кадр %d", frame);
        if (frame == 0) CHECK(many.bodies()[2].position.y > 0, "быстрое тело прошло сквозь пол");
    }
    // Куча до взрыва частью успевает уснуть.
    World pile = heap(400);
    pile.sleeping = true, pile.sleepSpeed = 0.05, pile.sleepTime = 0.1;
    World threaded = pile;
    int slept = 0;
    for (int frame = 0; frame < 90; ++frame) {
        if (frame == 50)
            for (World* world : {&pile, &threaded}) applyExplosionForce(*world, {0, 0.5, 0}, 1.5, 1000);
        pool.resize(1), pile.step(kFrame);
        pool.resize(4), threaded.step(kFrame);
        slept = std::max(slept, pile.report().asleep);
        CHECK(sameFrame(pile, threaded) && pile.report().asleep == threaded.report().asleep,
              "куча: ответ зависит от числа потоков, кадр %d", frame);
    }
    CHECK(slept > 0, "в куче никто не уснул");
    const auto sameAlways = [&](const char* name, World still) {
        World carried = still;
        for (int frame = 0; frame < 30; ++frame) {
            pool.resize(1), still.step(kFrame);
            pool.resize(4), carried.step(kFrame);
            CHECK(sameFrame(still, carried), "%s: ответ зависит от числа потоков, кадр %d", name, frame);
        }
    };
    sameAlways("платформы", platforms(200)), sameAlways("столбики", rockingPillars(24));
    levelsInOrder();
    observedFrame();
    parallelFlight();
    pool.resize(previous);
}

void thinWall() {
    const auto throwBall = [](Real speed, bool filtered) {
        World world = worldOf(StepMethod::Realtime);
        world.gravity = {};
        Body wall = Body::box({2, 0.01, 2}, 0, {0, 0, 0}), ball = Body::sphere(0.05, 1000, {0, 1, 0});
        ball.linearMomentum.y = speed / ball.mass.inverseMass;
        if (filtered) wall.filter.group = ball.filter.group = 1;
        world.addBody(wall), world.addBody(ball);
        world.step(kFrame);
        return world.body(BodyId(1)).position.y;
    };
    const Real hit = throwBall(-120, false);
    CHECK(hit > 0.05 && hit < 0.065, "удар шара о плиту, y = %.6f м", double(hit));
    CHECK(throwBall(120, false) > 2.99, "шар, уходящий от плиты");
    CHECK(throwBall(-120, true) < -0.99, "фильтр непрерывного удара");
}

constexpr Real kSunk = Real(5.01e-3); // м: проверка пути останавливает круглое тело не глубже (B3_LINEAR_SLOP)

// Сила извне за один кадр подводит тело к стене, до которой по его скорости далеко: шар — толчком вбок, большой куб —
// моментом, углом. Поиск обязан увидеть касание заранее, иначе тело войдёт в стену на сантиметры.
void forceReachesWall() {
    constexpr Real kRadius = Real(0.1), kHalf = Real(0.5), kGap = Real(0.025), kPush = 288,
                   kTwist = 600; // м, м, м, м/с², рад/с²
    World world = worldOf(StepMethod::Realtime);
    world.gravity = {};
    world.addBody(Body::box({0.5, 2, 5}, 0, {-0.5, 0, 0}));
    const BodyId ball = world.addBody(Body::sphere(kRadius, 1000, {kRadius + kGap, 0, 2}));
    const BodyId cube = world.addBody(Body::box({kHalf, kHalf, kHalf}, 1000, {kHalf + kGap, 0, -2}));
    world.body(ball).force = {-kPush / world.body(ball).mass.inverseMass, 0, 0};
    world.body(cube).torque = {0, 0, kTwist / world.body(cube).mass.inverseInertia.z};
    world.step(kFrame);
    CHECK(world.body(ball).position.x > kRadius - kSunk, "шар под силой вошёл в стену на %.3g мм",
          1e3 * double(kRadius - world.body(ball).position.x));
    const Vector3 up = world.body(cube).orientation.rotate({0, 1, 0});
    const Real nearest = world.body(cube).position.x - kHalf * (kp::abs(up.x) + kp::abs(up.y));
    CHECK(kp::abs(up.x) > Real(0.04) && nearest > Real(-1e-3),
          "куб под моментом вошёл углом в стену на %.3g мм, наклон %.3g", -1e3 * double(nearest), double(up.x));
}

// Шар в начале кадра быстрый, а к концу — уже нет: сопротивление среды. Дальнего касания поиск быстрому не дал, поэтому
// путь обязан быть проверен, как бы мало шар ни прошёл.
void slowedBallStops() {
    constexpr Real kRadius = Real(0.1);
    for (const Real damping : {Real(0), Real(4), Real(8)}) {
        World world = worldOf(StepMethod::Realtime);
        world.gravity = {};
        world.addBody(Body::box({0.5, 2, 2}, 0, {-0.5, 0, 0}));
        Body ball = Body::sphere(kRadius, 1000, {kRadius + Real(0.025), 0, 0});
        ball.linearMomentum = {Real(-3.05) / ball.mass.inverseMass, 0, 0},
        ball.linearDamping = damping; // 50,8 мм за кадр при пороге 50
        const BodyId id = world.addBody(ball);
        world.step(kFrame);
        CHECK(world.body(id).position.x > kRadius - kSunk, "сопротивление %g: шар вошёл в стену на %.3g мм",
              double(damping), 1e3 * double(kRadius - world.body(id).position.x));
    }
}

// Тело, остановленное у опоры на доле кадра, — препятствие для соседей. Стопка из трёх кубов летит на пол 30 м/с (0,5 м
// за кадр) с высоты 0,2 м: останавливается вся. Куб, который касается её сбоку и летит мимо края пола, проходит весь
// путь.
void stoppedNeighbours() {
    constexpr Real speed = 30, half = 0.1;
    World world = worldOf(StepMethod::Realtime);
    world.gravity = {};
    world.addBody(Body::box({0.95, 0.1, 1}, 0, {0, -0.1, 0}));
    const auto drop = [&](Vector3 at) {
        Body cube = Body::box({half, half, half}, 1000, at);
        cube.linearMomentum.y = -speed / cube.mass.inverseMass;
        return world.addBody(cube);
    };
    const BodyId stack[] = {drop({0.9, 0.3, 0}), drop({0.9, 0.5, 0}), drop({0.9, 0.7, 0})},
                 beside = drop({1.1, 0.3, 0});
    world.step(kFrame);
    const auto height = [&](BodyId id) { return world.body(id).position.y; };
    CHECK(height(stack[0]) > half && height(stack[0]) < half + 0.007, "нижний куб у пола, y = %.6f м",
          double(height(stack[0])));
    for (int i = 1; i < 3; ++i) {
        const Real overlap = 2 * half - (height(stack[i]) - height(stack[i - 1]));
        CHECK(overlap < 0.0015, "куб %d вошёл в остановленный под ним на %.3f мм", i, 1e3 * double(overlap));
    }
    CHECK_NEAR(height(beside), 0.3 - speed / 60, 1e-5);
}

// Сочленённые тела останавливаются в один миг: один куб летит на пол, второй, на шаровом шарнире, — мимо края.
void stoppedJoint() {
    World world = worldOf(StepMethod::Realtime);
    world.gravity = {};
    world.addBody(Body::box({0.5, 0.1, 1}, 0, {0, -0.1, 0}));
    const auto drop = [&](Real x) {
        Body cube = Body::box({0.1, 0.1, 0.1}, 1000, {x, 0.3, 0});
        cube.linearMomentum.y = -30 / cube.mass.inverseMass;
        return world.addBody(cube);
    };
    const BodyId over = drop(0.3), past = drop(0.8);
    addBallJoint(world, over, past, {0.55, 0.3, 0});
    world.step(kFrame);
    CHECK_NEAR(world.body(over).position.y, world.body(past).position.y, 1e-5);
    CHECK(world.body(past).position.y > 0.1, "сочленённый куб прошёл кадр без соседа, y = %.6f м",
          double(world.body(past).position.y));
}

// Шаг считает с FTZ и DAZ; режим вызывающего возвращается и после исключения наблюдателя.
void floatControls() {
    const FloatControl caller = FloatControl::read();
    for (const FloatControl requested : {caller, caller.withFlushToZero()}) {
        const ScopedFloatControl outer(requested);
        World world = falling(1, false);
        const auto saved = FloatControl::read();
        const auto flushBits = FloatControl{}.withFlushToZero().control;
        bool visited = false;
        StageObserver probe = [&](StepStage) {
            visited = true;
            CHECK((FloatControl::read().control & flushBits) == (requested.control & flushBits),
                  "наблюдатель увидел чужой режим float");
            throw 7;
        };
        try {
            const ScopedFloatControl control(requested.withFlushToZero());
            inCallersFloatMode(control, probe)(StepStage::Contacts);
        } catch (int code) {
            CHECK(code == 7, "исключение наблюдателя");
        }
        CHECK(visited && FloatControl::read().control == saved.control, "восстановление после исключения");
        const auto before = FloatControl::read();
        world.step(kFrame);
        const auto after = FloatControl::read();
        CHECK((before.control & ~std::uint64_t(0x3f)) == (after.control & ~std::uint64_t(0x3f)),
              "режим float после шага");
    }
}

// Тело без оси симметрии стоит на полу без трения, момент τ крутит его вокруг вертикали: опора держит гироскопический
// момент, а вертикальная часть момента импульса обязана остаться τ t. Терялось 0,8 % за 10 с: тело отставало на 10,6°.
void spinningHullKeepsVerticalMomentum() {
    constexpr Real kTorque = Real(0.01); // Н·м
    constexpr int kFramesPerSecond = 100;
    constexpr int kSeconds = 10;
    World world;
    world.gravity = {0, 0, Real(-9.81)};
    world.method = StepMethod::Realtime;
    world.sleeping = false;
    Body floor = Body::box({5, 5, Real(0.5)}, 0, {0, 0, Real(-0.5)});
    // Верх сдвинут от основания, поэтому главные оси наклонены к вертикали.
    const std::vector<Vector3> points = {{Real(-0.10), Real(-0.05), 0},         {Real(0.10), Real(-0.05), 0},
                                         {Real(0.10), Real(0.05), 0},           {Real(-0.10), Real(0.05), 0},
                                         {Real(-0.02), Real(-0.03), Real(0.2)}, {Real(0.10), Real(-0.03), Real(0.2)},
                                         {Real(0.10), Real(0.03), Real(0.2)},   {Real(-0.02), Real(0.03), Real(0.2)}};
    Body hull = Body::hull(points, 1000);
    floor.friction = hull.friction = 0;
    world.addBody(floor);
    const BodyId id = world.addBody(hull);
    for (int frame = 0; frame < kSeconds * kFramesPerSecond; ++frame) {
        world.body(id).torque = {0, 0, kTorque};
        world.step(Real(1) / kFramesPerSecond);
    }
    const Real expected = kTorque * kSeconds;
    CHECK_NEAR(world.body(id).angularMomentum.z / expected, 1, Real(5e-4));
}

// Основной шаг делает ровно settings.substeps подшагов при любом их числе.
void countsSubsteps() {
    for (int substeps = 1; substeps <= 16; ++substeps) {
        World world = worldOf(StepMethod::Realtime);
        world.settings.substeps = substeps;
        world.addBody(slab());
        Body cube = Body::box({0.2, 0.2, 0.2}, 1000, {0, 1, 0});
        cube.linearMomentum = {0, -2 / cube.mass.inverseMass, 0};
        world.addBody(cube);
        world.step(kFrame);
        CHECK(world.report().segments == substeps, "просили %d подшагов, шаг сделал %d", substeps,
              world.report().segments);
    }
}

// Мир без единой формы: пустой, с телом без формы и после удаления последнего тела.
void emptyWorldSteps() {
    World world = worldOf(StepMethod::Realtime);
    run(world, 2);
    const BodyId ball = world.addBody(Body::sphere(Real(0.1), 1000));
    run(world, 2);
    world.removeBody(ball);
    run(world, 2);
    World shapeless = worldOf(StepMethod::Realtime);
    shapeless.addBody(Body{});
    run(shapeless, 2);
    CHECK(shapeless.bodies().size() == 1, "мир без форм потерял тело");
}

// Отпущенная привязь ничего не держит: шар с ней падает до бита так же, как без неё.
void releasedTetherLeavesFlight() {
    Vector3 end[2];
    for (const bool isTied : {false, true}) {
        World world = worldOf(StepMethod::Realtime);
        const BodyId a = world.addBody(Body::sphere(Real(0.1), 1000));
        const BodyId b = world.addBody(Body::sphere(Real(0.1), 1000, {5, 0, 0}));
        if (isTied) addTether(world, a, {}, b, {5, 0, 0}, 0, 0);
        run(world, 60);
        end[isTied] = world.body(b).position;
    }
    CHECK(end[0].x == end[1].x && end[0].y == end[1].y && end[0].z == end[1].z,
          "отпущенная привязь сдвинула падение на %g м", double((end[1] - end[0]).length()));
}

// Два шара летят на 300 м/с, один — в стену. Отпущенная привязь второго не остановит: за кадр он пройдёт 5 м.
void releasedTetherLeavesFastBody() {
    World world = weightless(StepMethod::Realtime);
    world.addBody(Body::box({Real(0.01), 1, 1}, 0));
    const BodyId blocked = world.addBody(Body::sphere(Real(0.1), 1000, {-1, 0, 0}));
    const BodyId free = world.addBody(Body::sphere(Real(0.1), 1000, {-1, 5, 0}));
    for (const BodyId id : {blocked, free})
        world.body(id).linearMomentum = {300 / world.body(id).mass.inverseMass, 0, 0};
    addTether(world, blocked, {-1, 0, 0}, free, {-1, 5, 0}, 0, 0);
    run(world, 1);
    CHECK(world.body(blocked).position.x < 0, "шар прошёл сквозь стену");
    CHECK_NEAR(world.body(free).position.x, 4, 1e-4);
}

} // namespace

void realtimeStepTests() {
    stepAlignment();
    flight();
    for (int count : {0, 7, 8, 9, 16}) flightLanes(count);
    separateCubes(0), separateCubes(0.003);
    World group = falling(8, true);
    group.settings.conePoints = 0, group.step(kFrame);
    const bool wide = StepObserver::realtimeStep(group).wideContacts() == 8;
    for (int count : {3, 4, 5, 6, 7, 8, 9, 12, 15, 16}) mixedLanes(count, wide);
    for (int lane = 0; lane < 4; ++lane) mixedLanes(4, wide, lane);
    release(), changingPlaces();
    if (wide) {
        for (double push : {0.95, 1.05})
            shovedPillars({0, push}), shovedPillars({0, push, 0.4}), shovedPillars({0, push, 0.4, 0, true}),
                shovedPillars({0, push, 0, 10});
        for (double push : {-0.55, 0.45, 0.55}) shovedPillars({0.5, push, 2.0});
        pillarsOnTurntable();
    }
    exactColumn(), loneIslands(), deepNeighbour(), scheduleReuse();
    for (int points : {0, 4096}) energyOnlyFalls(points), overlapGivesNoSpeed(points), sunkenCube(points);
    restAndWake(), restTakesNewBodies();
    thinWall(), forceReachesWall(), slowedBallStops(), stoppedNeighbours(), stoppedJoint();
    floatControls();
    spinningHullKeepsVerticalMomentum();
    countsSubsteps();
}

void realtimeStepParallelTests() {
    workerNumbers();
    parallelFrame();
    emptyWorldSteps();
    releasedTetherLeavesFlight();
    releasedTetherLeavesFastBody();
}
