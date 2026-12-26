// Кто с кем сталкивается и что видит луч.
#include "Check.hpp"
#include "TestWorld.hpp"

#include "body/CompoundBodyBuilder.hpp"

#include <cmath>

namespace {
using namespace kp;
using namespace kp::test;

// Фильтр столкновений в обоих шагах: куб одной группы с полом проходит сквозь пол свободным падением — за 1 с с
// высоты 0,5 м до 0,5 − g/2 = −4,405 м; допуск — ошибка схемы первого порядка g h t = 0,164 м при h = 1/60 с. Тот же куб
// без фильтра лежит на полу: допуск 1 см.
void filterLetsBodiesThrough() {
    for (const StepMethod method : kStepMethods)
        for (const bool filtered : {false, true}) {
            World world = worldOf(method);
            Body floor = slab(), box = Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0});
            floor.filter.group = box.filter.group = filtered ? 1 : 0;
            world.addBody(floor);
            const BodyId cube = world.addBody(box);
            run(world, 60);
            const double y = double(world.body(cube).position.y), expected = filtered ? 0.5 - 9.81 / 2 : 0.5;
            CHECK(std::abs(y - expected) < (filtered ? 0.164 : 0.01), "%s шаг, %s: высота куба %.4f м, ждали %.4f",
                  nameOf(method), filtered ? "с фильтром" : "без фильтра", y, expected);
        }
}

// Кто с кем не сталкивается (Body::filter) — проверка из ветки редактора (7b2dc05). Два бруска, поставленные один в
// другой, без фильтра расталкиваются; из одной группы, или когда один пропускает метку другого, — стоят, как стояли,
// а с полом сталкиваются оба. Луч с исключённым телом не видит и тех, кого оно не касается.
void collisionFilter() {
    const auto overlapped = [](int groupA, int groupB, std::uint64_t marksB, std::uint64_t ignoresA) {
        World world = weightless();
        Body a = Body::box({0.5, 0.5, 0.5}, 1000, {0, 0.5, 0}), b = Body::box({0.5, 0.5, 0.5}, 1000, {0.6, 0.5, 0});
        a.filter.group = groupA, b.filter.group = groupB, b.filter.marks = marksB, a.filter.ignores = ignoresA;
        const BodyId first = world.addBody(a), second = world.addBody(b);
        run(world, 30);
        return double((world.body(second).position - world.body(first).position).length());
    };
    CHECK(overlapped(0, 0, 0, 0) > 0.9, "бруски без фильтра не растолкались: между центрами %.3f м",
          overlapped(0, 0, 0, 0));
    CHECK_NEAR(overlapped(1, 1, 0, 0), 0.6, 1e-9);
    CHECK_NEAR(overlapped(0, 0, 0b10, 0b10), 0.6, 1e-9);
    CHECK(overlapped(1, 2, 0b10, 0b01) > 0.9, "бруски разных групп с непересекающимися метками не растолкались");
    World world;
    world.addBody(slab());
    Body link = Body::box({0.2, 0.2, 0.2}, 1000, {0, 1, 0});
    link.filter.group = 3;
    const BodyId falling = world.addBody(link);
    run(world, 120);
    CHECK_NEAR(world.body(falling).position.y, 0.2, 2e-3); // своя группа не мешает падать на пол
    Body car = Body::box({0.2, 0.2, 0.2}, 1000, {3, 1, 0}), wall = Body::box({0.1, 1, 1}, 0, {4, 1, 0}),
         other = Body::box({0.2, 0.2, 0.2}, 0, {3.5, 1, 0});
    car.filter.ignores = 0b1, other.filter.marks = 0b1;
    const BodyId sensor = world.addBody(car), behind = world.addBody(wall);
    world.addBody(other);
    const RayHit seen = castRay(world.bodies(), {{3, 1, 0}, {1, 0, 0}}, &world.body(sensor));
    CHECK(seen.body == int(behind), "луч датчика упёрся в тело %d, которого его тело не касается, а не в стену",
          seen.body);
}

// Луч через сцену: то, чем тело выбирают мышью.
void rayFindsNearestBody() {
    World world = weightless();
    const BodyId ball = world.addBody(Body::sphere(0.5, 1000, {0, 1, 0}));
    const BodyId box = world.addBody(Body::box({0.5, 0.5, 0.5}, 1000, {2, 0.5, 0}));
    const BodyId ring = world.addBody(CompoundBodyBuilder::torus(0.5, 0.1, 1000, {0, 0, 4}));
    const RayHit onBall = castRay(world, {{0, 1, 5}, {0, 0, -3}, 100});
    CHECK(onBall.body == int(ball), "луч вдоль −z попал в тело %d, а не в шар", onBall.body);
    CHECK_NEAR(onBall.distance, 4.5, 1e-6); // тор лежит ниже луча
    const RayHit onBox = castRay(world, {{2, 5, 0}, {0, -1, 0}});
    CHECK(onBox.body == int(box), "луч сверху попал в тело %d, а не в куб", onBox.body);
    CHECK_NEAR(onBox.distance, 4, 1e-6);
    CHECK_NEAR(onBox.normal.y, 1, 1e-6);
    CHECK_NEAR(onBox.point.y, 1, 1e-6);
    const RayHit first = castRay(world, {{-5, 1, 0}, {1, 0, 0}});
    CHECK(first.body == int(ball), "из двух тел на пути луч выбрал не ближнее");
    CHECK_NEAR(first.distance, 4.5, 1e-6);
    CHECK_NEAR(first.normal.x, -1, 1e-6);
    CHECK(!castRay(world, {{-5, 1, 0}, {-1, 0, 0}}), "луч, идущий от тел, во что-то попал");
    CHECK(!castRay(world, {{-5, 1, 0}, {1, 0, 0}, 4}), "луч короче расстояния до тела в него попал");
    // Тор — составное тело: сквозь отверстие луч проходит, в трубку попадает.
    CHECK(!castRay(world, {{0, 5, 4}, {0, -1, 0}}), "луч прошёл не сквозь отверстие тора");
    const RayHit onRing = castRay(world, {{0.5, 5, 4}, {0, -1, 0}});
    CHECK(onRing.body == int(ring), "луч над трубкой тора в него не попал");
    CHECK_NEAR(onRing.distance, 4.9, 0.02);
}

} // namespace

void filterAndRayTests() {
    filterLetsBodiesThrough();
    collisionFilter();
    rayFindsNearestBody();
}
