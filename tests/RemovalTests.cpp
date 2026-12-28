// Тело и сочленение уходят из мира на ходу: соседи это замечают, чужие номера не съезжают, память не копится.
#include "Check.hpp"
#include "TestWorld.hpp"

#include <cmath>
#include <cstring>
#include <memory>

namespace {
using namespace kp;
using namespace kp::test;

constexpr Real kHalf = Real(0.1); // м: половина ребра куба

Body cubeAt(Vector3 position) { return Body::box({kHalf, kHalf, kHalf}, 1000, position); }

bool isSamePose(const Body& a, const Body& b) {
    return !std::memcmp(&a.position, &b.position, sizeof a.position) &&
           !std::memcmp(&a.orientation, &b.orientation, sizeof a.orientation);
}

// Пол и столбик на нём; тело 0 — пол, дальше кубы снизу вверх.
World tower(StepMethod method, int cubes, Real x = 0) {
    World world = worldOf(method);
    world.addBody(slab());
    for (int i = 0; i < cubes; ++i) world.addBody(cubeAt({x, kHalf * Real(2 * i + 1), 0}));
    return world;
}

// Из-под спящего столбика убрали тело. Без опоры верх за полсекунды падает: с нижним кубом — на ребро, 0,2 м, с полом —
// на g t² / 2 = 1,2 м.
void sleepersFall(StepMethod method) {
    const struct {
        const char* what;
        BodyId gone;
        double least; // м
    } cases[] = {{"нижний куб", BodyId(1), 0.19}, {"пол", BodyId(0), 1.1}};
    for (const auto& each : cases) {
        World world = tower(method, 3);
        world.sleeping = true;
        world.sleepSpeed = Real(0.05);
        run(world, 60);
        CHECK(world.report().asleep == 3, "%s, %s: до удаления спит %d из 3", nameOf(method), each.what,
              world.report().asleep);

        const Real top = world.body(BodyId(3)).position.y;
        CHECK(world.removeBody(each.gone), "%s, %s: тело не убрано", nameOf(method), each.what);
        run(world, 30);
        const double fallen = double(top - world.body(BodyId(3)).position.y);
        CHECK(fallen > each.least, "%s, %s: верх опустился на %.3f м, ждали больше %.2f", nameOf(method), each.what,
              fallen, each.least);
    }
}

// Новое тело занимает место старого, но старый номер на него не указывает, а номера остальных прежние.
void staleIdsAreSeen() {
    World world;
    const BodyId first = world.addBody(cubeAt({}));
    const BodyId second = world.addBody(cubeAt({1, 0, 0}));
    CHECK(world.removeBody(first), "тело не убрано");
    CHECK(!world.contains(first) && !world.contains(world.idAt(0)), "убранное тело числится живым");
    CHECK(!world.removeBody(first) && !world.removeBody(world.idAt(0)), "одно тело убрано дважды");

    const BodyId third = world.addBody(cubeAt({2, 0, 0}));
    CHECK(int(third) == 0 && world.bodies().size() == 2, "свободное место не занято");
    CHECK(third != first && world.contains(third) && !world.contains(first), "старый номер указывает на новое тело");
    CHECK(!world.removeBody(first) && world.contains(third), "по старому номеру убрано новое тело");
    CHECK(world.contains(second) && world.body(second).position.x == 1, "номер соседа съехал");
}

// Куб на месте убранной гири идёт до бита так же, как в мире, где гири никогда не было: ни сил её, ни касаний не
// осталось.
void newcomerInheritsNothing(StepMethod method) {
    const Body cube = cubeAt({0, kHalf, 0});
    Body weight = cube; // та же форма, но в 50 раз тяжелее
    weight.mass.inverseMass /= 50;
    weight.mass.inverseInertia = Real(1) / 50 * weight.mass.inverseInertia;

    World used = worldOf(method);
    used.addBody(slab());
    const BodyId old = used.addBody(weight);
    run(used, 30);
    used.removeBody(old);
    const BodyId id = used.addBody(cube);

    World fresh = tower(method, 1);
    for (int frame = 0; frame < 30; ++frame) {
        used.step(kFrame);
        fresh.step(kFrame);
        CHECK(isSamePose(used.body(id), fresh.body(BodyId(1))), "%s: кадр %d, новое тело помнит старое",
              nameOf(method), frame);
    }
    const std::vector<PointForce> forces = contactForces(used);
    Real support = 0;
    for (const PointForce& force : forces) support += force.normalForce;
    CHECK_NEAR(double(support), 8 * 9.81, 0.1); // 8 кг
    CHECK(!forces.empty() && forces[0].b == id, "сила названа не тем номером");
}

// Удаление в одном столбике не меняет другой, далёкий: в основном шаге — ни на бит. Точный режет кадр в миг каждого
// удара сразу для всего мира, и от обломков первого столбика отрезки у второго другие: остаётся округление.
void farTowerDoesNotNotice(StepMethod method) {
    World world = tower(method, 3);
    for (int i = 0; i < 3; ++i) world.addBody(cubeAt({3, kHalf * Real(2 * i + 1), 0}));
    run(world, 20);
    World untouched = world;
    world.removeBody(BodyId(2));
    run(world, 40);
    run(untouched, 40);
    const auto apart = [&](int i) {
        return double((world.body(BodyId(i)).position - untouched.body(BodyId(i)).position).length());
    };
    for (int i = 4; i <= 6; ++i)
        CHECK(isExact(method) ? apart(i) < 1e-12 : isSamePose(world.body(BodyId(i)), untouched.body(BodyId(i))),
              "%s: далёкий куб %d ушёл иначе на %.3g м", nameOf(method), i, apart(i));
}

// Груз на шарнире: без шарнира падает свободно, y = g t² / 2. Второй маятник рядом остаётся на своём.
void looseJointLetsGo(StepMethod method) {
    World world = worldOf(method);
    const BodyId support = world.addBody(anchor({0, 5, 0}));
    const BodyId loose = world.addBody(cubeAt({0, 4, 0}));
    const BodyId held = world.addBody(cubeAt({2, 4, 0}));
    const Joint& first = addBallJoint(world, support, loose, {0, 5, 0});
    addBallJoint(world, support, held, {2, 5, 0});
    run(world, 30);
    CHECK(world.removeJoint(first), "%s: сочленение не убрано", nameOf(method));
    CHECK(world.joints().size() == 1 && world.joints()[0].b == int(held), "%s: убрано не то сочленение",
          nameOf(method));

    const Real start = world.body(loose).position.y;
    run(world, 30); // 0,5 с
    CHECK_NEAR(double(start - world.body(loose).position.y), 9.81 * 0.25 / 2, 0.05);
    CHECK(jointGap(world) < 1e-3, "%s: соседний шарнир разошёлся на %.3g мм", nameOf(method), 1e3 * jointGap(world));

    world.removeBody(held);
    CHECK(world.joints().empty(), "%s: сочленение пережило своё тело", nameOf(method));
    run(world, 5);
}

// Спящее тело просыпается, когда рвётся его сочленение, и когда на месте убранного сочленения появляется новое.
void jointsWakeSleepers() {
    for (const StepMethod method : kStepMethods) {
        World world = worldOf(method);
        world.sleeping = true;
        world.sleepSpeed = Real(0.05);
        const BodyId support = world.addBody(anchor({0, 5, 0}));
        const BodyId hanging = world.addBody(cubeAt({0, 4, 0}));
        const BodyId other = world.addBody(cubeAt({3, 4, 0}));
        const Joint& rope = addBallJoint(world, support, hanging, {0, 5, 0});
        addBallJoint(world, support, other, {3, 5, 0});
        run(world, 60);
        CHECK(world.report().asleep == 2, "%s: висящих спит %d из 2", nameOf(method), world.report().asleep);
        world.removeJoint(rope);
        addTether(world, support, {3, 5, 0}, other, {3, 4, 0}, 4000, 10);
        run(world, 30);
        CHECK(world.body(hanging).position.y < 3, "%s: отцепленное тело спит в воздухе", nameOf(method));
        CHECK(!world.asleep(other), "%s: новая привязь не разбудила тело", nameOf(method));
    }
}

// Сто тысяч тел прошли через мир, а места в нём — на одно; форма убранного тела освобождена.
void memoryDoesNotGrow(StepMethod method) {
    World world = tower(method, 1);
    std::weak_ptr<const ConvexShape> shape;
    for (int i = 0; i < 50000; ++i) {
        const BodyId id = world.addBody(Body::sphere(Real(0.1), 1000, {2, 1, 0}));
        shape = world.body(id).shape;
        if (i % 100 == 0) world.step(kFrame);
        world.removeBody(id);
    }
    world.step(kFrame);
    CHECK(world.bodies().size() == 3, "%s: мест в мире %d вместо 3", nameOf(method), int(world.bodies().size()));
    CHECK(shape.expired(), "%s: форма убранного тела не освобождена", nameOf(method));
}

} // namespace

void removalTests() {
    staleIdsAreSeen();
    jointsWakeSleepers();
    for (const StepMethod method : kStepMethods) {
        sleepersFall(method);
        newcomerInheritsNothing(method);
        farTowerDoesNotNotice(method);
        looseJointLetsGo(method);
        memoryDoesNotGrow(method);
    }
}
